#include "ble_manager.h"
#include "viron_ble.h"
#include "dolphin_ble.h"
#include "wifi_provisioning.h"
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "pool_state.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "mqtt_discovery.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_heap_caps.h"
#include "cJSON.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/ble_gap.h"
#include "host/ble_hs_adv.h"

#define MAX_DEVICES 24
#define SCAN_MS 10000
static const char *TAG = "POOL_BLE";

typedef struct {
    uint8_t addr[6];
    uint8_t type;
    int8_t rssi;
    char name[32];
} found_device_t;

static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static found_device_t s_devices[MAX_DEVICES];
static unsigned s_count;
static bool s_ready, s_scanning;
static int s_error;
static uint8_t s_own_addr_type;
static SemaphoreHandle_t s_op_mutex;

static void poll_task(void *arg)
{
    (void)arg;
    for (;;) {
        if (xSemaphoreTake(s_op_mutex, 0) == pdTRUE) {
            portENTER_CRITICAL(&s_lock);
            bool ready=s_ready&&!s_scanning;
            uint8_t own=s_own_addr_type;
            portEXIT_CRITICAL(&s_lock);
            if(ready&&!dolphin_busy()&&!wifi_is_provisioning_active()) {
                viron_poll(own);
                // Chlorinator always gets first opportunity to use the radio.
                if(!viron_busy()&&wifi_is_connected())dolphin_poll(own);
            }
            xSemaphoreGive(s_op_mutex);
        }
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

static void mqtt_task(void *arg)
{
    (void)arg;
    for (;;) {
        mqtt_publish_viron_ble();
        mqtt_publish_dolphin_ble();
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}

static int gap_event(struct ble_gap_event *event, void *arg)
{
    (void)arg;
    if (event->type == BLE_GAP_EVENT_DISC_COMPLETE) {
        portENTER_CRITICAL(&s_lock);
        s_scanning = false;
        s_error = event->disc_complete.reason;
        unsigned count = s_count;
        portEXIT_CRITICAL(&s_lock);
        ESP_LOGI(TAG, "BLE scan finished: %u devices retained", count);
        return 0;
    }
    if (event->type != BLE_GAP_EVENT_DISC) return 0;

    const struct ble_gap_disc_desc *d = &event->disc;
    struct ble_hs_adv_fields fields = {0};
    char name[32] = {0};
    if (ble_hs_adv_parse_fields(&fields, d->data, d->length_data) == 0 && fields.name) {
        size_t n = fields.name_len < sizeof(name)-1 ? fields.name_len : sizeof(name)-1;
        for (size_t i = 0; i < n; ++i) {
            uint8_t ch = fields.name[i];
            name[i] = ch >= 32 && ch < 127 ? (char)ch : '?';
        }
    }

    portENTER_CRITICAL(&s_lock);
    unsigned i;
    for (i = 0; i < s_count; ++i) {
        if (s_devices[i].type == d->addr.type &&
            memcmp(s_devices[i].addr, d->addr.val, 6) == 0) break;
    }
    if (i == s_count) {
        if (s_count < MAX_DEVICES) {
            ++s_count;
        } else {
            unsigned weakest = 0;
            for (unsigned j = 1; j < s_count; ++j)
                if (s_devices[j].rssi < s_devices[weakest].rssi) weakest = j;
            if (d->rssi <= s_devices[weakest].rssi) {
                portEXIT_CRITICAL(&s_lock);
                return 0;
            }
            i = weakest;
        }
        memset(&s_devices[i], 0, sizeof(s_devices[i]));
        memcpy(s_devices[i].addr, d->addr.val, 6);
        s_devices[i].type = d->addr.type;
    }
    s_devices[i].rssi = d->rssi;
    if (name[0]) memcpy(s_devices[i].name, name, sizeof(name));
    portEXIT_CRITICAL(&s_lock);
    return 0;
}

static void on_reset(int reason)
{
    portENTER_CRITICAL(&s_lock);
    s_ready = false;
    s_scanning = false;
    s_error = reason;
    portEXIT_CRITICAL(&s_lock);
    viron_reset(reason);
    dolphin_reset(reason);
    ESP_LOGW(TAG, "BLE host reset: %d", reason);
}

static void on_sync(void)
{
    uint8_t own_type = 0;
    int rc = ble_hs_id_infer_auto(0, &own_type);
    portENTER_CRITICAL(&s_lock);
    s_own_addr_type = own_type;
    s_ready = rc == 0;
    s_error = rc;
    portEXIT_CRITICAL(&s_lock);
    ESP_LOGI(TAG, "BLE host sync: %d", rc);
}

static void host_task(void *arg)
{
    (void)arg;
    nimble_port_run();
    nimble_port_freertos_deinit();
}

void ble_manager_init(void)
{
    s_op_mutex=xSemaphoreCreateMutex();
    if(!s_op_mutex){ESP_LOGW(TAG,"BLE operation mutex unavailable");return;}
    uint32_t before = esp_get_free_heap_size();
    esp_err_t err = nimble_port_init();
    if (err != ESP_OK) {
        portENTER_CRITICAL(&s_lock);
        s_error = err;
        portEXIT_CRITICAL(&s_lock);
        ESP_LOGW(TAG, "BLE unavailable: %s; bus stays running", esp_err_to_name(err));
        return;
    }
    dolphin_init();
    ble_hs_cfg.reset_cb = on_reset;
    ble_hs_cfg.sync_cb = on_sync;
    nimble_port_freertos_init(host_task);
    if(xTaskCreate(poll_task,"viron_poll",3072,NULL,2,NULL)!=pdPASS) ESP_LOGW(TAG,"Automatic BLE polling unavailable");
    if(xTaskCreate(mqtt_task,"viron_mqtt",6144,NULL,2,NULL)!=pdPASS) ESP_LOGW(TAG,"BLE MQTT task unavailable");
    ESP_LOGI(TAG, "BLE initialized; free heap before=%lu after=%lu",
             (unsigned long)before, (unsigned long)esp_get_free_heap_size());
}

static esp_err_t scan_post_inner(httpd_req_t *req)
{
    if (wifi_is_provisioning_active() || !wifi_is_connected()) {
        httpd_resp_set_status(req, "503 Service Unavailable");
        return httpd_resp_sendstr(req, "Connect to normal Wi-Fi before scanning");
    }
    portENTER_CRITICAL(&s_lock);
    bool available = s_ready && !s_scanning && !viron_busy() && !dolphin_busy();
    uint8_t own_type = s_own_addr_type;
    if (available) {
        s_count = 0;
        s_scanning = true;
        s_error = 0;
    }
    portEXIT_CRITICAL(&s_lock);
    if (!available) {
        httpd_resp_set_status(req, "503 Service Unavailable");
        return httpd_resp_sendstr(req, "BLE not ready or scan already running");
    }
    // Active scan to obtain names from scan responses; 30% duty cycle.
    struct ble_gap_disc_params params = {
        .itvl = 160, .window = 48, .passive = 0, .filter_duplicates = 1,
    };
    int rc = ble_gap_disc(own_type, SCAN_MS, &params, gap_event, NULL);
    if (rc != 0) {
        portENTER_CRITICAL(&s_lock);
        s_scanning = false;
        s_error = rc;
        portEXIT_CRITICAL(&s_lock);
        httpd_resp_set_status(req, "503 Service Unavailable");
        return httpd_resp_sendstr(req, "BLE scan could not start");
    }
    return httpd_resp_sendstr(req, "BLE scan started");
}

static esp_err_t status_get(httpd_req_t *req)
{
    found_device_t snapshot[MAX_DEVICES];
    portENTER_CRITICAL(&s_lock);
    unsigned count = s_count;
    bool ready = s_ready, scanning = s_scanning;
    int error = s_error;
    memcpy(snapshot, s_devices, count * sizeof(snapshot[0]));
    portEXIT_CRITICAL(&s_lock);

    cJSON *root = cJSON_CreateObject();
    if (!root) return ESP_ERR_NO_MEM;
    cJSON_AddBoolToObject(root, "ready", ready);
    cJSON_AddBoolToObject(root, "scanning", scanning);
    cJSON_AddNumberToObject(root, "last_error", error);
    cJSON_AddNumberToObject(root, "free_heap", esp_get_free_heap_size());
    cJSON_AddNumberToObject(root, "min_free_heap", esp_get_minimum_free_heap_size());
    cJSON_AddNumberToObject(root, "largest_free_block",
                           heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
    cJSON *devices = cJSON_AddArrayToObject(root, "devices");
    if (!devices) {
        cJSON_Delete(root);
        return ESP_ERR_NO_MEM;
    }
    for (unsigned i = 0; i < count; ++i) {
        found_device_t *d = &snapshot[i];
        char mac[18];
        snprintf(mac, sizeof(mac), "%02X:%02X:%02X:%02X:%02X:%02X",
                 d->addr[5], d->addr[4], d->addr[3], d->addr[2], d->addr[1], d->addr[0]);
        cJSON *obj = cJSON_CreateObject();
        if (!obj) break;
        cJSON_AddItemToArray(devices, obj);
        cJSON_AddStringToObject(obj, "address", mac);
        cJSON_AddNumberToObject(obj, "address_type", d->type);
        cJSON_AddStringToObject(obj, "name", d->name);
        cJSON_AddNumberToObject(obj, "rssi", d->rssi);
    }
    cJSON_AddStringToObject(root,"antenna",wifi_antenna_external()?"External":"Internal");
    cJSON_AddNumberToObject(root,"antenna_fallbacks",wifi_antenna_fallback_count());
    viron_status(root);
    dolphin_status(root);
    char *json = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (!json) return ESP_ERR_NO_MEM;
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    esp_err_t rc = httpd_resp_sendstr(req, json);
    cJSON_free(json);
    return rc;
}

static esp_err_t viron_handler_inner(httpd_req_t *req)
{
    portENTER_CRITICAL(&s_lock);
    bool ready = s_ready && !s_scanning;
    uint8_t own = s_own_addr_type;
    portEXIT_CRITICAL(&s_lock);
    if (!ready || dolphin_busy() || !wifi_is_connected() || wifi_is_provisioning_active()) {
        httpd_resp_set_status(req, "503 Service Unavailable");
        return httpd_resp_sendstr(req, "BLE busy or unavailable");
    }
    return viron_post(req, own);
}

bool ble_manager_setpoint_command(bool ph,const char *data,int len){
    char buf[24],*end;
    if(!data||len<=0||len>=(int)sizeof(buf)||memchr(data,0,len))return false;
    memcpy(buf,data,len);buf[len]=0;
    bool digit=false,dot=false;
    for(int i=0;i<len;i++){
        if(buf[i]>='0'&&buf[i]<='9')digit=true;
        else if(buf[i]=='.'&&!dot)dot=true;
        else return false;
    }
    if(!digit)return false;
    double val=strtod(buf,&end)*(ph?10.0:1.0);
    if(*end||!(val>=(ph?72:400)-0.000001&&val<=(ph?78:800)+0.000001))return false;
    unsigned n=(unsigned)(val+0.5);
    if(val-n>0.000001||n-val>0.000001||(!ph&&n%10))return false;
    bool safe=false;
    if(s_pool_state_mutex&&xSemaphoreTake(s_pool_state_mutex,0)==pdTRUE){
        safe=!s_pool_state.service_mode;
        xSemaphoreGive(s_pool_state_mutex);
    }
    if(!safe||!s_op_mutex||xSemaphoreTake(s_op_mutex,0)!=pdTRUE)return false;
    portENTER_CRITICAL(&s_lock);
    bool ready=s_ready&&!s_scanning;
    uint8_t own=s_own_addr_type;
    portEXIT_CRITICAL(&s_lock);
    esp_err_t rc=ESP_ERR_INVALID_STATE;
    if(ready&&!dolphin_busy()&&wifi_is_connected()&&!wifi_is_provisioning_active())rc=viron_request_setpoint(own,ph,n);
    xSemaphoreGive(s_op_mutex);
    if(rc==ESP_OK)ESP_LOGI(TAG,"MQTT Viron %s write requested: %u",ph?"pH":"ORP",n);
    return rc==ESP_OK;
}
static esp_err_t serialized(httpd_req_t *req, esp_err_t (*handler)(httpd_req_t *))
{
    if(!s_op_mutex||xSemaphoreTake(s_op_mutex,0)!=pdTRUE){
        httpd_resp_set_status(req,"503 Service Unavailable");
        return httpd_resp_sendstr(req,"BLE operation busy; retry");
    }
    esp_err_t rc=handler(req);
    xSemaphoreGive(s_op_mutex);
    return rc;
}
// Reuse the scan URI to avoid consuming another HTTP handler slot.
static esp_err_t scan_or_dolphin(httpd_req_t *req){
    char query[64],mac[18],type[4],header[4],action[24];
    if(httpd_req_get_url_query_str(req,query,sizeof(query))==ESP_OK&&
       httpd_query_key_value(query,"dolphin_action",action,sizeof(action))==ESP_OK){
        if(httpd_req_get_hdr_value_str(req,"X-Pool-Control",header,sizeof(header))!=ESP_OK||
           strcmp(header,"1")){
            httpd_resp_set_status(req,"400 Bad Request");return httpd_resp_sendstr(req,"Invalid Dolphin request");
        }
        portENTER_CRITICAL(&s_lock);
        bool ready=s_ready&&!s_scanning;uint8_t own=s_own_addr_type;
        portEXIT_CRITICAL(&s_lock);
        if(!ready||viron_busy()||dolphin_busy()||!wifi_is_connected()||wifi_is_provisioning_active()){
            httpd_resp_set_status(req,"503 Service Unavailable");return httpd_resp_sendstr(req,"BLE busy; retry");
        }
        int rc;
        if(!strcmp(action,"save"))rc=dolphin_save_last();
        else if(!strcmp(action,"poll_on"))rc=dolphin_set_poll(true);
        else if(!strcmp(action,"poll_off"))rc=dolphin_set_poll(false);
        else if(!strcmp(action,"read"))rc=dolphin_read_saved(own);
        else if(!strcmp(action,"start")||!strcmp(action,"stop")){
            bool safe=false;
            if(s_pool_state_mutex&&xSemaphoreTake(s_pool_state_mutex,0)==pdTRUE){
                safe=!s_pool_state.service_mode;xSemaphoreGive(s_pool_state_mutex);
            }
            rc=safe?dolphin_control(own,!strcmp(action,"start")):BLE_HS_EBUSY;
        }
        else {httpd_resp_set_status(req,"400 Bad Request");return httpd_resp_sendstr(req,"Unknown Dolphin action");}
        if(rc){httpd_resp_set_status(req,"503 Service Unavailable");return httpd_resp_sendstr(req,"Dolphin action failed; retry");}
        return httpd_resp_sendstr(req,"Dolphin action accepted");
    }
    if(httpd_req_get_url_query_str(req,query,sizeof(query))!=ESP_OK||
       httpd_query_key_value(query,"dolphin",mac,sizeof(mac))!=ESP_OK)
        return scan_post_inner(req);
    if(httpd_req_get_hdr_value_str(req,"X-Pool-Control",header,sizeof(header))!=ESP_OK||
       strcmp(header,"1")||httpd_query_key_value(query,"type",type,sizeof(type))!=ESP_OK||
       (strcmp(type,"0")&&strcmp(type,"1"))){
        httpd_resp_set_status(req,"400 Bad Request");return httpd_resp_sendstr(req,"Invalid probe request");
    }
    ble_addr_t peer={0};bool found=false;
    portENTER_CRITICAL(&s_lock);
    bool ready=s_ready&&!s_scanning;
    uint8_t own=s_own_addr_type;
    for(unsigned i=0;i<s_count;i++){
        found_device_t *d=&s_devices[i];char formatted[18];
        snprintf(formatted,sizeof(formatted),"%02X:%02X:%02X:%02X:%02X:%02X",
            d->addr[5],d->addr[4],d->addr[3],d->addr[2],d->addr[1],d->addr[0]);
        if(!strcmp(mac,formatted)&&d->type==(uint8_t)(type[0]-'0')){
            peer.type=d->type;memcpy(peer.val,d->addr,6);found=true;break;
        }
    }
    portEXIT_CRITICAL(&s_lock);
    if(!ready||!found||viron_busy()||dolphin_busy()||!wifi_is_connected()||wifi_is_provisioning_active()){
        httpd_resp_set_status(req,"503 Service Unavailable");return httpd_resp_sendstr(req,"BLE busy or device absent from latest scan");
    }
    int rc=dolphin_probe(own,&peer);
    if(rc){httpd_resp_set_status(req,"503 Service Unavailable");return httpd_resp_sendstr(req,"Dolphin probe could not start");}
    return httpd_resp_sendstr(req,"Dolphin status probe started");
}
static esp_err_t scan_post(httpd_req_t *req){return serialized(req,scan_or_dolphin);}
static esp_err_t viron_handler(httpd_req_t *req){return serialized(req,viron_handler_inner);}

void ble_manager_register(httpd_handle_t server)
{
    static const httpd_uri_t endpoints[] = {
        {.uri="/ble/viron", .method=HTTP_POST, .handler=viron_handler},
        {.uri="/ble/status", .method=HTTP_GET, .handler=status_get},
        {.uri="/ble/scan", .method=HTTP_POST, .handler=scan_post},
    };
    for (unsigned i = 0; i < sizeof(endpoints)/sizeof(endpoints[0]); ++i) {
        esp_err_t rc = httpd_register_uri_handler(server, &endpoints[i]);
        if (rc != ESP_OK) ESP_LOGW(TAG, "BLE endpoint %s: %s", endpoints[i].uri, esp_err_to_name(rc));
    }
}

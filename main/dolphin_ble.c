// Experimental, manually initiated read-only Dolphin Plus IoT probe.
// Protocol reference: randrcomputers/ha-maytronics-dolphin-plus, protocol.py
// and protocols/ble_iot_protocol.json (system_status: FFF8 / 07).
// Explicit start/stop only; no steering, cycle or schedule changes.
#include "dolphin_ble.h"
#include "pool_state.h"
#include "freertos/semphr.h"
#include <strings.h>
#include "host/ble_gap.h"
#include "host/ble_gatt.h"
#include "host/ble_att.h"
#include "host/ble_hs_mbuf.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_npl.h"
#include "os/os_mbuf.h"
#include "freertos/FreeRTOS.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs.h"
#include <stdio.h>
#include <string.h>

static const char *TAG = "DOLPHIN_BLE";
#define DUUID(v) BLE_UUID128_INIT(0x1b,0xc5,0xd5,0xa5,0x02,0x00,0xa6,0x85,0xe5,0x11,0x35,0x39,v,0xbb,0x5a,0xfd)
static const ble_uuid128_t svc = DUUID(0xa0), chr = DUUID(0xa1);
static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
static bool registered, busy, valid, local_sub, remote_sub, sent, closing;
static const char *stage = "Not tested";
static int error;
static uint16_t conn = BLE_HS_CONN_HANDLE_NONE, local_val, start, end, remote_val, cccd;
static struct ble_npl_callout timeout_co, send_co;
static uint8_t status_bytes[6];
typedef struct { uint8_t version,enabled,type,addr[6]; } dolphin_cfg_t;
static dolphin_cfg_t cfg;
static ble_addr_t active_peer, sample_peer;
static bool session_ok;
static int64_t sample_us, next_poll_us;
static unsigned failures;
static uint8_t command_kind; // 0=status, 1=start, 2=stop
static bool command_sent;
static const char *command_result="No command";
static int8_t sample_rssi;
static bool sample_rssi_valid;
static int begin(uint8_t own,const ble_addr_t *peer,uint8_t kind);
static bool same_peer(const ble_addr_t *a,const ble_addr_t *b){
    return a->type==b->type&&!memcmp(a->val,b->val,6);
}
static void format_mac(const uint8_t *a,char *buf){
    snprintf(buf,18,"%02X:%02X:%02X:%02X:%02X:%02X",a[5],a[4],a[3],a[2],a[1],a[0]);
}
static void load_config(void){
    nvs_handle_t n;
    if(nvs_open("dolphin_ble",NVS_READONLY,&n)==ESP_OK){
        size_t len=sizeof(cfg);
        if(nvs_get_blob(n,"cfg",&cfg,&len)!=ESP_OK||len!=sizeof(cfg)||cfg.version!=1||cfg.type>1||cfg.enabled>1)
            memset(&cfg,0,sizeof(cfg));
        nvs_close(n);
    }
    next_poll_us=esp_timer_get_time()+30000000;
}
static esp_err_t store_config(const dolphin_cfg_t *c){
    nvs_handle_t n;
    esp_err_t rc=nvs_open("dolphin_ble",NVS_READWRITE,&n);
    if(rc==ESP_OK){
        rc=nvs_set_blob(n,"cfg",c,sizeof(*c));
        if(rc==ESP_OK)rc=nvs_commit(n);
        nvs_close(n);
    }
    if(rc==ESP_OK){
        portENTER_CRITICAL(&lock);
        cfg=*c; failures=0; next_poll_us=esp_timer_get_time()+10000000;
        portEXIT_CRITICAL(&lock);
    }
    return rc;
}
esp_err_t dolphin_save_last(void){
    dolphin_cfg_t c={.version=1,.enabled=0};
    portENTER_CRITICAL(&lock);
    bool ok=!busy&&valid&&session_ok&&same_peer(&sample_peer,&active_peer);
    if(ok){c.type=sample_peer.type;memcpy(c.addr,sample_peer.val,6);}
    portEXIT_CRITICAL(&lock);
    return ok?store_config(&c):ESP_ERR_INVALID_STATE;
}
esp_err_t dolphin_set_poll(bool enable){
    portENTER_CRITICAL(&lock);
    dolphin_cfg_t c=cfg;
    bool ok=!busy&&c.version==1;
    portEXIT_CRITICAL(&lock);
    if(!ok)return ESP_ERR_INVALID_STATE;
    c.enabled=enable;
    return store_config(&c);
}
int dolphin_read_saved(uint8_t own){
    portENTER_CRITICAL(&lock);
    dolphin_cfg_t c=cfg;
    portEXIT_CRITICAL(&lock);
    if(c.version!=1)return BLE_HS_EINVAL;
    ble_addr_t peer={.type=c.type};
    memcpy(peer.val,c.addr,6);
    return dolphin_probe(own,&peer);
}
int dolphin_control(uint8_t own,bool on){
    portENTER_CRITICAL(&lock);
    dolphin_cfg_t c=cfg;
    bool match=c.version==1&&c.type==sample_peer.type&&!memcmp(c.addr,sample_peer.val,6);
    bool ready=match&&!busy&&valid&&session_ok&&esp_timer_get_time()-sample_us<=180000000;
    bool allowed=on?status_bytes[1]==0:(status_bytes[1]==1||status_bytes[1]==5);
    portEXIT_CRITICAL(&lock);
    if(!ready||!allowed)return BLE_HS_EINVAL;
    ble_addr_t peer={.type=c.type};memcpy(peer.val,c.addr,6);
    return begin(own,&peer,on?1:2);
}
// Only suppress automatic polling for an explicitly identified robot power channel.
// Unknown channel mapping leaves generic installations unchanged.
static bool dolphin_power_off(void){
    bool off=false;
    if(s_pool_state_mutex&&xSemaphoreTake(s_pool_state_mutex,0)==pdTRUE){
        for(unsigned i=0;i<MAX_CHANNELS;i++){
            const channel_state_t *ch=&s_pool_state.channels[i];
            if(ch->configured&&!strcasecmp(ch->name,"Wall-e")){
                off=!ch->active;break;
            }
        }
        xSemaphoreGive(s_pool_state_mutex);
    }
    return off;
}
void dolphin_poll(uint8_t own){
    static bool was_off;
    static int64_t ready_after;
    if(dolphin_power_off()){was_off=true;return;}
    if(was_off){was_off=false;ready_after=esp_timer_get_time()+10000000LL;}
    if(esp_timer_get_time()<ready_after)return;
    portENTER_CRITICAL(&lock);
    bool due=cfg.version==1&&cfg.enabled&&!busy&&esp_timer_get_time()>=next_poll_us;
    portEXIT_CRITICAL(&lock);
    if(due)(void)dolphin_read_saved(own);
}
static unsigned chunks;
static char raw[512];
static size_t raw_len;
static char rx[512];
static size_t rx_len;
static const char query[] = "03:ab03fff807000002ac";

static void set_stage(const char *s, int e) {
    portENTER_CRITICAL(&lock); stage=s; error=e; portEXIT_CRITICAL(&lock);
}
bool dolphin_busy(void) {
    portENTER_CRITICAL(&lock); bool b=busy; portEXIT_CRITICAL(&lock); return b;
}
static void finish(void) {
    ble_npl_callout_stop(&timeout_co);
    ble_npl_callout_stop(&send_co);
    conn=BLE_HS_CONN_HANDLE_NONE;
    portENTER_CRITICAL(&lock);
    if(command_kind&&!session_ok)command_result=command_sent?"Command sent; result unverified":"Command not sent";
    if(session_ok)failures=0;else if(failures<3)failures++;
    unsigned delay=session_ok?60:(60U<<failures);
    if(delay>300)delay=300;
    next_poll_us=esp_timer_get_time()+(int64_t)delay*1000000;
    busy=false;
    portEXIT_CRITICAL(&lock);
}
static void end_session(void) {
    if (closing) return;
    closing=true;
    ble_npl_callout_stop(&send_co);
    if (conn==BLE_HS_CONN_HANDLE_NONE) {
        // Cancellation completes via the connect callback. Do not allow a new
        // operation until the host reports the old connection attempt ended.
        int rc=ble_gap_conn_cancel();
        if (rc) ESP_LOGW(TAG,"Connect cancellation: %d",rc);
    } else {
        int rc=ble_gap_terminate(conn,BLE_ERR_REM_USER_CONN_TERM);
        if (rc==BLE_HS_ENOTCONN) finish();
        else if (rc) ESP_LOGW(TAG,"Disconnect request failed: %d",rc);
    }
}
static void fail(const char *s,int e) {
    set_stage(s,e); ESP_LOGW(TAG,"%s: %d",s,e); end_session();
}
static void send_cb(struct ble_npl_event *ev);
static void timeout_cb(struct ble_npl_event *ev) {
    (void)ev;
    if (!dolphin_busy()) return;
    if (closing) { ESP_LOGW(TAG,"Awaiting disconnect; BLE probe remains locked"); return; }
    fail(!sent?"Timed out preparing mirrored GATT":"Timed out waiting for status",BLE_HS_ETIMEOUT);
}
static int server_access(uint16_t ch,uint16_t attr,struct ble_gatt_access_ctxt *ctxt,void *arg) {
    (void)ch;(void)attr;(void)arg;
    // Readable placeholder only. Commands are targeted notifications.
    uint8_t zero=0;
    if (ctxt->op!=BLE_GATT_ACCESS_OP_READ_CHR) return BLE_ATT_ERR_UNLIKELY;
    return os_mbuf_append(ctxt->om,&zero,1)==0?0:BLE_ATT_ERR_INSUFFICIENT_RES;
}
static const struct ble_gatt_svc_def services[] = {
    {.type=BLE_GATT_SVC_TYPE_PRIMARY,.uuid=&svc.u,.characteristics=(struct ble_gatt_chr_def[]){
        {.uuid=&chr.u,.access_cb=server_access,.flags=BLE_GATT_CHR_F_READ|BLE_GATT_CHR_F_NOTIFY,.val_handle=&local_val},
        {0}
    }},
    {0}
};
void dolphin_init(void) {
    load_config();
    int rc=ble_gatts_count_cfg(services);
    if (!rc) rc=ble_gatts_add_svcs(services);
    if (rc) { set_stage("Mirrored GATT registration failed",rc); ESP_LOGW(TAG,"GATT registration: %d",rc); return; }
    ble_npl_callout_init(&timeout_co,nimble_port_get_dflt_eventq(),timeout_cb,NULL);
    ble_npl_callout_init(&send_co,nimble_port_get_dflt_eventq(),send_cb,NULL);
    registered=true;
    if(cfg.version==1)set_stage("Saved device; awaiting status",0);
}
static void send_cb(struct ble_npl_event *ev) {
    (void)ev;
    if (!dolphin_busy()||closing||sent||!local_sub||!remote_sub||conn==BLE_HS_CONN_HANDLE_NONE) return;
    // 0x06 startup and 0x05 shutdown, same FFF8 destination and
    // additive checksum as the verified status request. Send only once.
    const char *payload=query;
    bool motor=command_kind&&!command_sent;
    if(motor)payload=command_kind==1?"03:ab03fff806000002ab":"03:ab03fff805000002aa";
    if (ble_att_mtu(conn)<sizeof(query)+2) { fail("ATT MTU too small for status request",BLE_HS_EMSGSIZE); return; }
    struct os_mbuf *om=ble_hs_mbuf_from_flat(payload,strlen(payload));
    if (!om) { fail("Status request allocation",BLE_HS_ENOMEM); return; }
    if(!motor)sent=true;
    set_stage(motor?"Sending explicit motor command":"Waiting for status response",0);
    int rc=ble_gatts_notify_custom(conn,local_val,om);
    if (rc) { fail("Status notify",rc); return; }
    ESP_LOGI(TAG,"TX %s",payload);
    if(motor){
        command_sent=true;
        portENTER_CRITICAL(&lock);command_result="Sent; awaiting status readback";portEXIT_CRITICAL(&lock);
        // Never resend a motor command automatically. Query after settling.
        ble_npl_callout_reset(&send_co,ble_npl_time_ms_to_ticks32(2000));
    }
}
static void maybe_send(void) {
    if (local_sub&&remote_sub&&!sent&&!closing&&!command_sent) {
        set_stage("Both notification subscriptions ready",0);
        ble_npl_callout_reset(&send_co,ble_npl_time_ms_to_ticks32(250));
    }
}
static int hex(char c) {
    if(c>='0'&&c<='9')return c-'0';
    if(c>='a'&&c<='f')return c-'a'+10;
    if(c>='A'&&c<='F')return c-'A'+10;
    return -1;
}
static void receive(const uint8_t *buf,size_t n) {
    ESP_LOG_BUFFER_HEX_LEVEL(TAG,buf,n,ESP_LOG_INFO);
    portENTER_CRITICAL(&lock);
    chunks++;
    for(size_t i=0;i<n&&raw_len<sizeof(raw)-1;i++){
        unsigned char c=buf[i]; raw[raw_len++]=(c>=32&&c<127)?c:'.';
    }
    raw[raw_len]=0;
    portEXIT_CRITICAL(&lock);
    if(!sent||closing)return;
    // First probe accepts only a complete, checksum-verified ASCII frame.
    // Firmware variants with other length/checksum conventions remain raw logs.
    for(size_t i=0;i<n;i++){
        char c=(char)buf[i];
        if(c==':'){rx_len=1;rx[0]=':';continue;}
        if(!rx_len)continue;
        if(hex(c)<0||rx_len>=sizeof(rx)){rx_len=0;continue;}
        rx[rx_len++]=c;
        if(rx_len<15)continue;
        uint8_t frame[255];
        size_t count=(rx_len-1)/2;
        if(count>sizeof(frame)){rx_len=0;continue;}
        for(size_t k=0;k<count;k++)frame[k]=(hex(rx[1+2*k])<<4)|hex(rx[2+2*k]);
        if(frame[0]!=0xab){rx_len=0;continue;}
        size_t len=((unsigned)frame[5]<<8)|frame[6];
        if(len>sizeof(frame)-9){rx_len=0;continue;}
        if(count<len+9)continue;
        unsigned sum=0;
        for(size_t k=0;k<len+7;k++)sum+=frame[k];
        bool ok=frame[4]==0x07&&len>=7&&frame[7]==0&&
                (uint16_t)sum==(((unsigned)frame[len+7]<<8)|frame[len+8]);
        rx_len=0;
        if(!ok){ESP_LOGW(TAG,"Unverified status frame; retaining raw data");continue;}
        // Wire layout: ACK, motor state, power supply state, filter,
        // cleaning mode, configured cycle duration (big endian).
        int8_t rssi=127;
        bool have_rssi=ble_gap_conn_rssi(conn,&rssi)==0&&rssi!=127;
        portENTER_CRITICAL(&lock);
        memcpy(status_bytes,frame+8,sizeof(status_bytes));
        sample_rssi=rssi;sample_rssi_valid=have_rssi;
        if(command_kind){
            bool matched=command_kind==1?(status_bytes[1]==1||status_bytes[1]==5):status_bytes[1]==0;
            command_result=matched?"Requested power state confirmed":"Readback differs; check robot before retry";
        }
        valid=true; session_ok=true; sample_peer=active_peer; sample_us=esp_timer_get_time();
        stage="Checksum-verified status response"; error=0;
        portEXIT_CRITICAL(&lock);
        ESP_LOGI(TAG,"Verified status frame (ACK 0x%02x)",frame[7]);
        end_session(); return;
    }
}
static int sub_cb(uint16_t ch,const struct ble_gatt_error *e,struct ble_gatt_attr *a,void *arg){
    (void)a;(void)arg;if(ch!=conn||closing)return 0;
    if(e->status){fail("Remote CCCD write",e->status);return 0;}
    remote_sub=true;set_stage("Waiting for power supply to subscribe",0);maybe_send();return 0;
}
static int dsc_cb(uint16_t ch,const struct ble_gatt_error *e,uint16_t val,const struct ble_gatt_dsc *d,void *arg){
    (void)arg;(void)val;if(ch!=conn||closing)return 0;
    if(!e->status&&d){if(ble_uuid_u16(&d->uuid.u)==0x2902)cccd=d->handle;return 0;}
    if(e->status!=BLE_HS_EDONE||!cccd){fail("Remote CCCD discovery",e->status);return 0;}
    const uint8_t enable[]={1,0};
    int rc=ble_gattc_write_flat(conn,cccd,enable,sizeof(enable),sub_cb,NULL);
    if(rc)fail("Remote subscribe start",rc);
    return 0;
}
static int chr_cb(uint16_t ch,const struct ble_gatt_error *e,const struct ble_gatt_chr *c,void *arg){
    (void)arg;if(ch!=conn||closing)return 0;
    if(!e->status&&c){
        if(!ble_uuid_cmp(&c->uuid.u,&chr.u)&&(c->properties&BLE_GATT_CHR_PROP_NOTIFY))remote_val=c->val_handle;
        return 0;
    }
    if(e->status!=BLE_HS_EDONE||!remote_val||remote_val>=end){fail("Dolphin notify characteristic missing",e->status);return 0;}
    set_stage("Discovering notification descriptor",0);
    int rc=ble_gattc_disc_all_dscs(conn,remote_val,end,dsc_cb,NULL);
    if(rc)fail("Descriptor discovery start",rc);
    return 0;
}
static int svc_cb(uint16_t ch,const struct ble_gatt_error *e,const struct ble_gatt_svc *s,void *arg){
    (void)arg;if(ch!=conn||closing)return 0;
    if(!e->status&&s){start=s->start_handle;end=s->end_handle;return 0;}
    if(e->status!=BLE_HS_EDONE||!start){fail("Dolphin service missing",e->status);return 0;}
    set_stage("Discovering Dolphin characteristic",0);
    int rc=ble_gattc_disc_all_chrs(conn,start,end,chr_cb,NULL);
    if(rc)fail("Characteristic discovery start",rc);
    return 0;
}
static void discover(void){
    set_stage("Discovering Dolphin service",0);
    int rc=ble_gattc_disc_svc_by_uuid(conn,&svc.u,svc_cb,NULL);
    if(rc)fail("Service discovery start",rc);
}
static int mtu_cb(uint16_t ch,const struct ble_gatt_error *e,uint16_t mtu,void *arg){
    (void)e;(void)mtu;(void)arg;if(ch==conn&&!closing)discover();return 0;
}
static int gap(struct ble_gap_event *e,void *arg) {
    (void)arg;
    if(e->type==BLE_GAP_EVENT_CONNECT){
        if(e->connect.status){if(!closing)set_stage("Connection failed",e->connect.status);finish();return 0;}
        conn=e->connect.conn_handle;
        if(closing){int rc=ble_gap_terminate(conn,BLE_ERR_REM_USER_CONN_TERM);if(rc==BLE_HS_ENOTCONN)finish();return 0;}
        set_stage("Negotiating ATT MTU",0);
        int rc=ble_gattc_exchange_mtu(conn,mtu_cb,NULL);
        if(rc)discover();
    }else if(e->type==BLE_GAP_EVENT_DISCONNECT){
        if(!closing)set_stage("Disconnected before status verified",e->disconnect.reason);
        finish();
    }else if(e->type==BLE_GAP_EVENT_SUBSCRIBE){
        if(e->subscribe.conn_handle==conn&&e->subscribe.attr_handle==local_val){
            local_sub=e->subscribe.cur_notify;maybe_send();
        }
    }else if(e->type==BLE_GAP_EVENT_NOTIFY_RX){
        if(e->notify_rx.conn_handle==conn&&e->notify_rx.attr_handle==remote_val){
            uint8_t buf[256];size_t n=OS_MBUF_PKTLEN(e->notify_rx.om);
            if(n<=sizeof(buf)&&!os_mbuf_copydata(e->notify_rx.om,0,n,buf))receive(buf,n);
            else ESP_LOGW(TAG,"Oversized notification");
        }
    }
    return 0;
}
int dolphin_probe(uint8_t own,const ble_addr_t *peer){return begin(own,peer,0);}
static int begin(uint8_t own,const ble_addr_t *peer,uint8_t kind){
    if(!registered||!local_val||dolphin_busy())return BLE_HS_EBUSY;
    local_sub=remote_sub=sent=closing=false;start=end=remote_val=cccd=0;rx_len=0;
    portENTER_CRITICAL(&lock);
    active_peer=*peer;command_kind=kind;command_sent=false;
    if(kind)command_result="Command pending";
    if(!same_peer(&sample_peer,peer))valid=false;
    session_ok=false;
    busy=true;raw_len=0;raw[0]=0;chunks=0;stage="Connecting";error=0;
    portEXIT_CRITICAL(&lock);
    ble_npl_callout_reset(&timeout_co,ble_npl_time_ms_to_ticks32(20000));
    int rc=ble_gap_connect(own,peer,10000,NULL,gap,NULL);
    if(rc){set_stage("Connection start failed",rc);finish();}
    return rc;
}
void dolphin_reset(int reason){
    if(dolphin_busy()){set_stage("BLE host reset",reason);finish();}
}
void dolphin_status(cJSON *root){
    bool b,v,ok,have_rssi,cmd_in_flight;const char *s,*result;int err;unsigned n,failed;int64_t ts;int8_t rssi;
    dolphin_cfg_t c;ble_addr_t peer;char captured[512];uint8_t data[6];
    portENTER_CRITICAL(&lock);
    b=busy;v=valid;ok=session_ok;s=stage;err=error;n=chunks;failed=failures;ts=sample_us;c=cfg;peer=sample_peer;
    memcpy(captured,raw,sizeof(captured));memcpy(data,status_bytes,sizeof(data));
    result=command_result;rssi=sample_rssi;have_rssi=sample_rssi_valid;cmd_in_flight=command_kind!=0;
    portEXIT_CRITICAL(&lock);
    cJSON *d=cJSON_AddObjectToObject(root,"dolphin");if(!d)return;
    cJSON_AddBoolToObject(d,"available",registered&&local_val!=0);
    cJSON_AddBoolToObject(d,"busy",b);cJSON_AddBoolToObject(d,"valid",v);
    cJSON_AddBoolToObject(d,"configured",c.version==1);
    cJSON_AddBoolToObject(d,"poll_enabled",c.version==1&&c.enabled);
    cJSON_AddNumberToObject(d,"consecutive_failures",failed);
    if(c.version==1){char mac[18];format_mac(c.addr,mac);cJSON_AddStringToObject(d,"address",mac);}
    bool saved_match=c.version==1&&c.type==peer.type&&!memcmp(c.addr,peer.val,6);
    cJSON_AddBoolToObject(d,"can_save",v&&ok&&!b&&!saved_match);
    cJSON_AddBoolToObject(d,"saved_match",saved_match);
    cJSON_AddStringToObject(d,"command_result",result);
    if(v&&have_rssi)cJSON_AddNumberToObject(d,"rssi",rssi);
    if(v){
        char mac[18];format_mac(peer.val,mac);cJSON_AddStringToObject(d,"sample_address",mac);
        int64_t age=(esp_timer_get_time()-ts)/1000000;
        cJSON_AddNumberToObject(d,"age_seconds",age);
        cJSON_AddNumberToObject(d,"sample_id",ts);
        bool ready=saved_match&&ok&&!b&&age<=180&&!dolphin_power_off();
        cJSON_AddBoolToObject(d,"can_start",ready&&data[1]==0);
        cJSON_AddBoolToObject(d,"can_stop",ready&&(data[1]==1||data[1]==5));
        cJSON_AddBoolToObject(d,"fresh",!dolphin_power_off()&&age<=180&&(ok||(b&&!cmd_in_flight)));
    }
    cJSON_AddStringToObject(d,"stage",s);cJSON_AddNumberToObject(d,"error",err);
    cJSON_AddNumberToObject(d,"notifications",n);cJSON_AddStringToObject(d,"raw",captured);
    if(v){cJSON_AddNumberToObject(d,"motor_state",data[0]);cJSON_AddNumberToObject(d,"power_state",data[1]);
        cJSON_AddNumberToObject(d,"filter_raw",data[2]);cJSON_AddNumberToObject(d,"cleaning_mode",data[3]);
        cJSON_AddNumberToObject(d,"cycle_minutes",((unsigned)data[4]<<8)|data[5]);
        static const char *const motor[]={"Init","Mapping","Scanning","Recovery","Finished","Fault","Programming","Not connected"};
        static const char *const power[]={"Off","On","Weekly hold","Delay hold","Programming","Cleaning","Sleep"};
        static const char *const modes[]={NULL,"Regular","Fast","Cove","Floor","Waterline","Ultra","Spot","Wall","Tic-tac","Custom","Pick-up",NULL,NULL,NULL,"Stairs"};
        cJSON_AddStringToObject(d,"robot_text",data[0]<8?motor[data[0]]:"Unknown");
        cJSON_AddStringToObject(d,"power_text",data[1]<7?power[data[1]]:"Unknown");
        cJSON_AddStringToObject(d,"mode_text",data[3]<16&&modes[data[3]]?modes[data[3]]:"Unknown");
        if(data[2]<=100)cJSON_AddNumberToObject(d,"filter_percent",data[2]);
        else cJSON_AddNullToObject(d,"filter_percent");
        cJSON_AddStringToObject(d,"filter_text",data[2]<=100?"Reported":data[2]==101?"Sensor fault":data[2]==102?"Not available":"Unknown");
    }
}

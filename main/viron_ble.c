// Viron protocol adapted from pbutterworth/pychlorinator (MIT).
// See third_party/pychlorinator-LICENSE.txt. Explicit verified setup writes.
#include "viron_ble.h"
#include "config.h"
#include "viron_trace.h"
#include "freertos/FreeRTOS.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs.h"
#include "host/ble_hs.h"
#include "host/ble_gap.h"
#include "host/ble_gatt.h"
#include "mbedtls/aes.h"
#include "mbedtls/platform_util.h"
#include "os/os_mbuf.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

#define VUUID(lo,hi) BLE_UUID128_INIT(1,0x30,0x64,0x74,1,0x16,0x3f,0xa0,0x29,0x4e,0xb7,0x98,lo,hi,0,0x45)
static const ble_uuid128_t svc=VUUID(1,0);
enum {KEY,AUTH,STATE,SETUP,CAPS,TIMERS,STATS,SETTINGS,N};
static const ble_uuid128_t ids[N]={VUUID(2,0),VUUID(3,0),VUUID(0,2),VUUID(2,2),VUUID(1,2),VUUID(4,2),VUUID(5,2),VUUID(6,2)};
static const char *names[N]={"Session key","Authentication","State","Setup","Capabilities","Timers","Statistics","Settings"};
static const uint8_t secret[16]={0x2b,0x7e,0x15,0x16,0x28,0xae,0xd2,0xa6,0xab,0xf7,0x15,0x88,0x09,0xcf,0x4f,0x3c};
typedef struct {uint8_t version,type,addr[6];char code[17];} cfg_t;
static cfg_t cfg;
typedef struct {uint8_t data[N][20];int64_t timestamp;int8_t rssi;bool rssi_valid;} sample_t;
static sample_t sample,work;
static portMUX_TYPE lock=portMUX_INITIALIZER_UNLOCKED;
static bool busy,valid,success;
static bool poll_enabled=true;
static unsigned poll_seconds=30, failures;
static int64_t next_poll_us;
static const char *stage="Not configured";
static int error;
static uint16_t conn=BLE_HS_CONN_HANDLE_NONE,start,end,handle[N];
static uint8_t key[16],auth_props,setup_props,action_props;
static uint16_t action_handle;
static const ble_uuid128_t action_id=VUUID(3,2);
static uint16_t lighting[3];
static const ble_uuid128_t lighting_ids[3]={VUUID(0,3),VUUID(2,3),VUUID(4,3)};
static unsigned lighting_step;
static unsigned write_kind,write_value; // 1=pH, 2=ORP, 3=reset, 4=dismiss, 5=timed inhibit, 6=reversal
static bool action_readback;
static unsigned action_code(void){switch(write_kind){case 3:return 12;case 4:return 9;case 5:return 11;case 6:return 13;default:return 0;}}
static uint8_t expected_setup[5];
static const char *write_result="No command";
static unsigned step;
static const char *TAG="VIRON_BLE";
static void status(const char *s,int e){portENTER_CRITICAL(&lock);stage=s;error=e;portEXIT_CRITICAL(&lock);}
bool viron_busy(void){portENTER_CRITICAL(&lock);bool b=busy;portEXIT_CRITICAL(&lock);return b;}
static void finish(void){
    mbedtls_platform_zeroize(key,sizeof(key));mbedtls_platform_zeroize(&work,sizeof(work));
    conn=BLE_HS_CONN_HANDLE_NONE;
    portENTER_CRITICAL(&lock);
    if(success) failures=0; else if(failures<6) ++failures;
    unsigned delay=poll_seconds;
    if(failures){delay*=1U<<(failures>3?3:failures);if(delay>300)delay=300;}
    next_poll_us=esp_timer_get_time()+(int64_t)delay*1000000;
    if(write_kind){if(!success)write_result="Failed or unverified; read device before retry";write_kind=0;}
    busy=false;
    portEXIT_CRITICAL(&lock);
}
void viron_reset(int reason){if(viron_busy()){success=false;status("Host reset",reason);finish();}}
static void failed(const char *s,int e){
    success=false;status(s,e);ESP_LOGW(TAG,"%s failed: %d",s,e);
    if(conn==BLE_HS_CONN_HANDLE_NONE){finish();return;}
    if(ble_gap_terminate(conn,BLE_ERR_REM_USER_CONN_TERM)==BLE_HS_ENOTCONN)finish();
}
static bool configured(void){return cfg.version==1&&cfg.code[0];}
void viron_init(void){
    nvs_handle_t h;
    if(nvs_open("viron_ble",NVS_READONLY,&h)==ESP_OK){
        size_t n=sizeof(cfg);
        if(nvs_get_blob(h,"cfg",&cfg,&n)!=ESP_OK||n!=sizeof(cfg)||cfg.version!=1||cfg.type>1||cfg.code[16]!=0)memset(&cfg,0,sizeof(cfg));
        uint16_t saved;
        if(nvs_get_u16(h,"poll",&saved)==ESP_OK){
            unsigned interval=saved&0x7fff;
            if(interval>=10&&interval<=300){poll_seconds=interval;poll_enabled=!(saved&0x8000);}
        }
        nvs_close(h);
    }
    next_poll_us=esp_timer_get_time()+10000000;
    if(configured())status("Ready",0);
}
static int hex(char c){if(c>='0'&&c<='9')return c-'0';if(c>='A'&&c<='F')return c-'A'+10;if(c>='a'&&c<='f')return c-'a'+10;return -1;}
static esp_err_t save(const char *address,int type,const char *code){
    if(!address||strlen(address)!=17||type<0||type>1||!code||strlen(code)>16)return ESP_ERR_INVALID_ARG;
    cfg_t next={.version=1,.type=type};
    for(int i=0;i<6;i++){int a=hex(address[i*3]),b=hex(address[i*3+1]);if(a<0||b<0||(i<5&&address[i*3+2]!=':'))return ESP_ERR_INVALID_ARG;next.addr[5-i]=(a<<4)|b;}
    if(!code[0]){
        if(!configured()||cfg.type!=type||memcmp(cfg.addr,next.addr,6))return ESP_ERR_INVALID_ARG;
        memcpy(next.code,cfg.code,sizeof(next.code));
    }else memcpy(next.code,code,strlen(code));
    nvs_handle_t h;esp_err_t rc=nvs_open("viron_ble",NVS_READWRITE,&h);
    if(rc==ESP_OK){rc=nvs_set_blob(h,"cfg",&next,sizeof(next));if(rc==ESP_OK)rc=nvs_commit(h);nvs_close(h);}
    if(rc==ESP_OK){portENTER_CRITICAL(&lock);cfg=next;valid=false;failures=0;next_poll_us=esp_timer_get_time()+10000000;stage="Ready";error=0;portEXIT_CRITICAL(&lock);}
    mbedtls_platform_zeroize(&next,sizeof(next));return rc;
}
static int decrypt(uint8_t d[20]){
    uint8_t t[20];memcpy(t,d,4);
    mbedtls_aes_context a;mbedtls_aes_init(&a);
    int rc=mbedtls_aes_setkey_dec(&a,secret,128);
    if(!rc)rc=mbedtls_aes_crypt_ecb(&a,MBEDTLS_AES_DECRYPT,d+4,t+4);
    if(!rc)rc=mbedtls_aes_crypt_ecb(&a,MBEDTLS_AES_DECRYPT,t,d);
    if(!rc){for(int i=0;i<16;i++)d[i]^=key[i];memcpy(d+16,t+16,4);}
    mbedtls_aes_free(&a);mbedtls_platform_zeroize(t,sizeof(t));return rc;
}
static void next_read(void);
static int encrypt_setup(uint8_t d[20]){
    uint8_t t[20];memcpy(t,d,20);for(int i=0;i<16;i++)t[i]^=key[i];
    mbedtls_aes_context a;mbedtls_aes_init(&a);
    int rc=mbedtls_aes_setkey_enc(&a,secret,128);
    if(!rc)rc=mbedtls_aes_crypt_ecb(&a,MBEDTLS_AES_ENCRYPT,t,d);
    if(!rc){memcpy(d+16,t+16,4);memcpy(t,d,20);rc=mbedtls_aes_crypt_ecb(&a,MBEDTLS_AES_ENCRYPT,t+4,d+4);}
    mbedtls_aes_free(&a);mbedtls_platform_zeroize(t,sizeof(t));return rc;
}
static void setup_write(void);
static int maintenance_write_cb(uint16_t ch,const struct ble_gatt_error *e,struct ble_gatt_attr *a,void *arg){
    (void)a;(void)arg;if(ch!=conn)return 0;
    if(e->status){failed("Maintenance action write",e->status);return 0;}
    viron_trace_event(write_kind,2,write_value);
    action_readback=true;step=STATE;next_read();return 0;
}
static void maintenance_write(void){
    unsigned code=action_code();
    if(!code||!action_handle||!(action_props&BLE_GATT_CHR_PROP_WRITE)){failed("Maintenance action not supported",-6);return;}
    if(write_kind==5&&(work.data[CAPS][8]!=2||work.data[SETTINGS][2]!=0)){
        failed("Acid inhibit requires automatic pH and no existing inhibit",-7);return;
    }
    if(write_kind==6&&!(work.data[STATE][5]&32)){
        failed("Reversal requires running cell",-7);return;
    }
    unsigned period=write_kind==5?write_value:0;
    uint8_t d[20]={code,period&255,(period>>8)&255,0,0};
    int rc=encrypt_setup(d);
    if(!rc){
        viron_trace_ble(work.data[STATE],work.data[STATS],work.data[SETTINGS],work.data[SETUP],work.data[CAPS]);
        viron_trace_stats(work.data[STATS]);viron_trace_event(write_kind,1,write_value);
        status("Writing maintenance action",0);
        rc=ble_gattc_write_flat(conn,action_handle,d,20,maintenance_write_cb,NULL);
    }
    mbedtls_platform_zeroize(d,sizeof(d));if(rc)failed("Maintenance action start",rc);
}
static int verify_setup_cb(uint16_t ch,const struct ble_gatt_error *e,struct ble_gatt_attr *a,void *arg){
    (void)arg;if(ch!=conn)return 0;uint8_t d[20];
    if(e->status||!a||!a->om||OS_MBUF_PKTLEN(a->om)!=20||os_mbuf_copydata(a->om,0,20,d)||decrypt(d)||memcmp(d,expected_setup,5)){failed("Setup readback mismatch",e->status?e->status:-5);return 0;}
    memcpy(work.data[SETUP],d,20);work.timestamp=esp_timer_get_time();viron_trace_event(write_kind,3,write_value);
    portENTER_CRITICAL(&lock);sample=work;valid=true;write_result="Verified by BLE readback";stage="Setup write verified";error=0;portEXIT_CRITICAL(&lock);
    success=true;viron_trace_ble(work.data[STATE],work.data[STATS],work.data[SETTINGS],work.data[SETUP],work.data[CAPS]);
    if(ble_gap_terminate(conn,BLE_ERR_REM_USER_CONN_TERM)==BLE_HS_ENOTCONN){finish();}
    return 0;
}
static int setup_write_cb(uint16_t ch,const struct ble_gatt_error *e,struct ble_gatt_attr *a,void *arg){
    (void)a;(void)arg;if(ch!=conn)return 0;if(e->status){failed("Setup write",e->status);return 0;}
    viron_trace_event(write_kind,2,write_value);status("Verifying setup",0);int rc=ble_gattc_read(conn,handle[SETUP],verify_setup_cb,NULL);if(rc)failed("Setup readback",rc);return 0;
}
static int fresh_setup_cb(uint16_t ch,const struct ble_gatt_error *e,struct ble_gatt_attr *a,void *arg){
    (void)arg;if(ch!=conn)return 0;uint8_t d[20];
    if(e->status||!a||!a->om||OS_MBUF_PKTLEN(a->om)!=20||os_mbuf_copydata(a->om,0,20,d)||decrypt(d)){failed("Fresh setup read",e->status?e->status:-1);return 0;}
    memcpy(work.data[SETUP],d,20);if(write_kind>=3)maintenance_write();else setup_write();return 0;
}
static int lighting_cb(uint16_t ch,const struct ble_gatt_error *e,struct ble_gatt_attr *a,void *arg){
    (void)arg;if(ch!=conn)return 0;if(e->status||!a||!a->om){failed("Lighting authentication read",e->status?e->status:-1);return 0;}
    int rc;if(++lighting_step<3)rc=ble_gattc_read(conn,lighting[lighting_step],lighting_cb,NULL);else rc=ble_gattc_read(conn,handle[SETUP],fresh_setup_cb,NULL);
    if(rc){failed("Pre-write read",rc);}
    return 0;
}
static void setup_write(void){
    uint8_t *c=work.data[CAPS],*old=work.data[SETUP],d[20]={0};
    if(old[0]>3||!(setup_props&BLE_GATT_CHR_PROP_WRITE)){failed("Setup write not supported",-6);return;}
    if(write_kind==1){if(c[8]!=2||write_value<c[4]||write_value>c[5]||write_value<72||write_value>78){failed("pH outside allowed range",-7);return;}}
    else if(write_kind==2){if(c[9]!=2||write_value<(unsigned)c[6]*10||write_value>(unsigned)c[7]*10||write_value<400||write_value>800){failed("ORP outside allowed range",-7);return;}}
    else {failed("Invalid write kind",-7);return;}
    memcpy(d,old,5);if(write_kind==1)d[1]=write_value;else{d[2]=write_value&255;d[3]=write_value>>8;}
    memcpy(expected_setup,d,5);int rc=encrypt_setup(d);status("Writing setup",0);
    if(!rc)viron_trace_event(write_kind,1,write_value);
    if(!rc)rc=ble_gattc_write_flat(conn,handle[SETUP],d,20,setup_write_cb,NULL);
    mbedtls_platform_zeroize(d,sizeof(d));if(rc)failed("Setup write start",rc);
}
static int auth_cb(uint16_t ch,const struct ble_gatt_error *e,struct ble_gatt_attr *a,void *arg){
    (void)a;(void)arg;if(ch!=conn)return 0;
    if(e->status){failed("Authentication write",e->status);return 0;}
    step=STATE;next_read();return 0;
}
static int read_cb(uint16_t ch,const struct ble_gatt_error *e,struct ble_gatt_attr *a,void *arg){
    (void)arg;if(ch!=conn)return 0;
    unsigned n=step==KEY?16:20;
    uint8_t data[20];
    if(e->status||!a||!a->om||OS_MBUF_PKTLEN(a->om)!=n||os_mbuf_copydata(a->om,0,n,data)){
        failed(names[step],e->status?e->status:-1);return 0;
    }
    if(step==KEY){
        memcpy(key,data,16);for(unsigned i=0;i<strlen(cfg.code);i++)data[i]^=(uint8_t)cfg.code[i];
        uint8_t token[16];mbedtls_aes_context aes;mbedtls_aes_init(&aes);
        int rc=mbedtls_aes_setkey_enc(&aes,secret,128);
        if(!rc)rc=mbedtls_aes_crypt_ecb(&aes,MBEDTLS_AES_ENCRYPT,data,token);
        mbedtls_aes_free(&aes);mbedtls_platform_zeroize(data,sizeof(data));
        status("Authenticating",0);step=AUTH;
        if(!rc){
            if(auth_props&BLE_GATT_CHR_PROP_WRITE)rc=ble_gattc_write_flat(conn,handle[AUTH],token,16,auth_cb,NULL);
            else if(auth_props&BLE_GATT_CHR_PROP_WRITE_NO_RSP){
                rc=ble_gattc_write_no_rsp_flat(conn,handle[AUTH],token,16);
                if(!rc){step=STATE;next_read();}
            }else rc=-2;
        }
        mbedtls_platform_zeroize(token,sizeof(token));
        if(rc)failed("Authentication write",rc);
        return 0;
    }
    int rc=decrypt(data);
    if(rc){failed("Decrypt",rc);return 0;}
    viron_trace_raw_packet(step,data);memcpy(work.data[step],data,20);mbedtls_platform_zeroize(data,sizeof(data));
    if(++step<N){next_read();return 0;}
    // Plausibility checks; a successful ATT write alone does not prove authentication.
    uint8_t *s=work.data[STATE],*c=work.data[CAPS],*set=work.data[SETTINGS];
    if(s[0]>2||s[1]>3||s[7]>7||s[8]>23||s[9]>59||s[10]>59||c[8]>2||c[9]>2||set[2]>2){
        failed("Invalid decrypted data / check access code",-3);return 0;
    }
    // Sample the connected peer immediately before disconnecting. An RSSI
    // failure must not invalidate an otherwise successful chemistry read.
    int8_t rssi=127;
    work.rssi_valid=ble_gap_conn_rssi(conn,&rssi)==0&&rssi!=127;
    work.rssi=rssi;
    work.timestamp=esp_timer_get_time();
    if(write_kind&&!action_readback){lighting_step=0;status("Preparing setup write",0);int rc=ble_gattc_read(conn,lighting[0],lighting_cb,NULL);if(rc)failed("Pre-write read",rc);return 0;}
    const char *result=NULL;
    if(action_readback){
        viron_trace_event(write_kind,3,write_value);
        if(write_kind==5){
            unsigned remaining=(unsigned)set[0]|((unsigned)set[1]<<8);
            // Allow one minute of countdown rounding; do not report a
            // device-clamped duration as verified.
            if(set[2]==2 && remaining>0 && remaining<=write_value && remaining+1>=write_value)
                result="Timed acid inhibit verified";
            else if(set[2]==2 && remaining>0)
                result="Acid inhibited; duration differs from request. Check remaining time.";
            else result="Action acknowledged; inhibit not yet confirmed";
        }
        else if(write_kind==4)result=s[3]==0?"No information message on readback":"Action acknowledged; message still present";
        else result=write_kind==3?"Reset acknowledged; check statistics readback":"Reversal acknowledged; check cell and reversal count";
    }
    portENTER_CRITICAL(&lock);sample=work;valid=true;stage=action_readback?"Action readback complete":"Read successful";if(result)write_result=result;error=0;portEXIT_CRITICAL(&lock);
    viron_trace_ble(work.data[STATE],work.data[STATS],work.data[SETTINGS],work.data[SETUP],work.data[CAPS]);
    viron_trace_stats(work.data[STATS]);
    success=true;ESP_LOGI(TAG,"Read-only Viron telemetry received");
    if(ble_gap_terminate(conn,BLE_ERR_REM_USER_CONN_TERM)==BLE_HS_ENOTCONN)finish();
    return 0;
}
static void next_read(void){
    status(names[step],0);int rc=ble_gattc_read(conn,handle[step],read_cb,NULL);if(rc)failed(names[step],rc);
}
static int chr_cb(uint16_t ch,const struct ble_gatt_error *e,const struct ble_gatt_chr *c,void *arg){
    (void)arg;if(ch!=conn)return 0;
    if(e->status==0&&c){
        for(int i=0;i<N;i++)if(!ble_uuid_cmp(&c->uuid.u,&ids[i].u)){handle[i]=c->val_handle;if(i==AUTH)auth_props=c->properties;if(i==SETUP)setup_props=c->properties;}
        if(!ble_uuid_cmp(&c->uuid.u,&action_id.u)){action_handle=c->val_handle;action_props=c->properties;}
        for(int i=0;i<3;i++)if(!ble_uuid_cmp(&c->uuid.u,&lighting_ids[i].u))lighting[i]=c->val_handle;
        return 0;
    }
    if(e->status!=BLE_HS_EDONE){failed("Characteristic discovery",e->status);return 0;}
    for(int i=0;i<N;i++)if(!handle[i]){failed("Missing Viron characteristic",i+1);return 0;}
    if(write_kind>=3&&(!action_handle||!(action_props&BLE_GATT_CHR_PROP_WRITE))){failed("Statistics reset unavailable",-6);return 0;}
    if(write_kind)for(int i=0;i<3;i++)if(!lighting[i]){failed("Missing lighting authentication characteristic",i+1);return 0;}
    step=KEY;next_read();return 0;
}
static int svc_cb(uint16_t ch,const struct ble_gatt_error *e,const struct ble_gatt_svc *s,void *arg){
    (void)arg;if(ch!=conn)return 0;
    if(e->status==0&&s){start=s->start_handle;end=s->end_handle;return 0;}
    if(e->status!=BLE_HS_EDONE||!start){failed("Viron service discovery",e->status==BLE_HS_EDONE?-1:e->status);return 0;}
    status("Discovering characteristics",0);int rc=ble_gattc_disc_all_chrs(conn,start,end,chr_cb,NULL);
    if(rc)failed("Characteristic discovery",rc);
    return 0;
}
static int gap(struct ble_gap_event *e,void *arg){
    (void)arg;
    if(e->type==BLE_GAP_EVENT_CONNECT){
        if(e->connect.status){failed("Connection",e->connect.status);return 0;}
        conn=e->connect.conn_handle;status("Discovering Viron service",0);
        int rc=ble_gattc_disc_svc_by_uuid(conn,&svc.u,svc_cb,NULL);if(rc)failed("Service discovery",rc);
    }else if(e->type==BLE_GAP_EVENT_DISCONNECT){
        if(!success){portENTER_CRITICAL(&lock);if(error==0){stage="Disconnected before read completed";error=e->disconnect.reason;}portEXIT_CRITICAL(&lock);}
        finish();
    }
    return 0;
}
static esp_err_t begin(uint8_t own){
    if(!configured()||viron_busy())return ESP_ERR_INVALID_STATE;
    memset(handle,0,sizeof(handle));memset(&work,0,sizeof(work));start=end=0;auth_props=setup_props=action_props=0;action_handle=0;memset(lighting,0,sizeof(lighting));success=false;action_readback=false;
    ble_addr_t peer={.type=cfg.type};memcpy(peer.val,cfg.addr,6);
    portENTER_CRITICAL(&lock);busy=true;stage="Connecting";error=0;portEXIT_CRITICAL(&lock);
    int rc=ble_gap_connect(own,&peer,10000,NULL,gap,NULL);
    if(rc){failed("Connection start",rc);return ESP_FAIL;}
    return ESP_OK;
}
esp_err_t viron_request_setpoint(uint8_t own,bool ph,unsigned value){
    if((ph&&(value<72||value>78))||(!ph&&(value<400||value>800||value%10)))return ESP_ERR_INVALID_ARG;
    portENTER_CRITICAL(&lock);
    unsigned stale=poll_seconds*3>90?poll_seconds*3:90;
    const uint8_t *c=sample.data[CAPS];
    bool ready=configured()&&!busy&&valid&&(esp_timer_get_time()-sample.timestamp)<(int64_t)stale*1000000;
    bool allowed=ph?(c[8]==2&&value>=c[4]&&value<=c[5]):(c[9]==2&&value>=(unsigned)c[6]*10&&value<=(unsigned)c[7]*10);
    if(ready&&allowed){write_kind=ph?1:2;write_value=value;write_result="Pending verification";}
    portEXIT_CRITICAL(&lock);
    if(!ready)return ESP_ERR_INVALID_STATE;
    if(!allowed)return ESP_ERR_INVALID_ARG;
    esp_err_t rc=begin(own);
    if(rc!=ESP_OK){portENTER_CRITICAL(&lock);write_kind=0;write_result="Could not start";portEXIT_CRITICAL(&lock);}
    return rc;
}
static esp_err_t viron_request_maintenance(uint8_t own,unsigned kind,unsigned value){
    if(kind<3||kind>6||(kind==5&&(value<1||value>VIRON_ACID_INHIBIT_MAX_MINUTES)))return ESP_ERR_INVALID_ARG;
    portENTER_CRITICAL(&lock);
    unsigned stale=poll_seconds*3>90?poll_seconds*3:90;
    bool ready=configured()&&!busy&&valid&&(esp_timer_get_time()-sample.timestamp)<(int64_t)stale*1000000;
    if(ready){write_kind=kind;write_value=value;write_result="Action pending; no automatic retry";}
    portEXIT_CRITICAL(&lock);
    if(!ready)return ESP_ERR_INVALID_STATE;
    esp_err_t rc=begin(own);
    if(rc!=ESP_OK){portENTER_CRITICAL(&lock);write_kind=0;write_result="Could not start";portEXIT_CRITICAL(&lock);}
    return rc;
}
void viron_poll(uint8_t own){
    portENTER_CRITICAL(&lock);
    bool due=configured()&&poll_enabled&&!busy&&esp_timer_get_time()>=next_poll_us;
    portEXIT_CRITICAL(&lock);
    if(due) (void)begin(own);
}
static esp_err_t poll_config(bool enabled,unsigned seconds){
    if(seconds<10||seconds>300)return ESP_ERR_INVALID_ARG;
    nvs_handle_t h;esp_err_t rc=nvs_open("viron_ble",NVS_READWRITE,&h);
    if(rc==ESP_OK){rc=nvs_set_u16(h,"poll",(uint16_t)seconds|(enabled?0:0x8000));if(rc==ESP_OK)rc=nvs_commit(h);nvs_close(h);}
    if(rc==ESP_OK){
        portENTER_CRITICAL(&lock);
        poll_enabled=enabled;poll_seconds=seconds;failures=0;next_poll_us=esp_timer_get_time()+5000000;
        portEXIT_CRITICAL(&lock);
    }
    return rc;
}
static const char *info_text(uint8_t code){
    switch(code){
        case 0:return "No message";case 1:return "pH probe communication failure";
        case 2:return "pH probe error";case 3:return "Clean/calibrate pH probe";
        case 4:return "ORP probe communication failure";case 5:return "ORP probe error";
        case 6:return "Clean/calibrate ORP probe";case 7:return "G4 communication failure";
        case 8:return "No water flow";case 128:return "Clock fault";
        case 129:return "ORP probe fitted, pH probe missing";case 130:return "AI pump speed";
        case 131:return "Low salt";case 132:return "Unspecified warning";
        default:return "Unknown message";
    }
}
static const char *chlorine_text(uint8_t code){
    static const char *const values[]={"No measurement","Very very low","Very low","Low","OK","High","Very high","Very very high"};
    return code<sizeof(values)/sizeof(values[0])?values[code]:"Unknown";
}
static uint16_t u16(const uint8_t *p){return p[0]|((uint16_t)p[1]<<8);}
static uint32_t u32(const uint8_t *p){return p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24);}
void viron_status(cJSON *root){
    sample_t snap;bool v,b,conf,enabled;unsigned interval,fail;int err;const char *s;uint8_t addr[6],type;
    portENTER_CRITICAL(&lock);snap=sample;v=valid;b=busy;conf=configured();enabled=poll_enabled;interval=poll_seconds;fail=failures;err=error;s=stage;type=cfg.type;memcpy(addr,cfg.addr,6);portEXIT_CRITICAL(&lock);
    cJSON *j=cJSON_AddObjectToObject(root,"viron");if(!j)return;
    portENTER_CRITICAL(&lock);const char *wr=write_result;portEXIT_CRITICAL(&lock);cJSON_AddStringToObject(j,"write_result",wr);
    cJSON_AddBoolToObject(j,"trace_raw",viron_trace_raw_enabled());
    cJSON_AddBoolToObject(j,"configured",conf);cJSON_AddBoolToObject(j,"busy",b);cJSON_AddBoolToObject(j,"valid",v);
    cJSON_AddStringToObject(j,"stage",s);cJSON_AddNumberToObject(j,"error",err);
    cJSON_AddBoolToObject(j,"poll_enabled",enabled);cJSON_AddNumberToObject(j,"poll_seconds",interval);
    cJSON_AddNumberToObject(j,"consecutive_failures",fail);
    unsigned stale_after=interval*3>90?interval*3:90;
    cJSON_AddBoolToObject(j,"fresh",v&&(esp_timer_get_time()-snap.timestamp)<(int64_t)stale_after*1000000);
    cJSON_AddNumberToObject(j,"stale_after",stale_after);
    if(conf){char mac[18];snprintf(mac,sizeof(mac),"%02X:%02X:%02X:%02X:%02X:%02X",addr[5],addr[4],addr[3],addr[2],addr[1],addr[0]);cJSON_AddStringToObject(j,"address",mac);cJSON_AddNumberToObject(j,"address_type",type);}
    if(!v)return;
    const uint8_t *st=snap.data[STATE],*stats=snap.data[STATS],*settings=snap.data[SETTINGS],*setup=snap.data[SETUP];
    cJSON_AddNumberToObject(j,"age_seconds",(esp_timer_get_time()-snap.timestamp)/1000000);
    cJSON_AddNumberToObject(j,"sample_id",(double)snap.timestamp);
    if(snap.rssi_valid)cJSON_AddNumberToObject(j,"rssi",snap.rssi);
    else cJSON_AddNullToObject(j,"rssi");
    cJSON_AddNumberToObject(j,"ph",st[6]/10.0);cJSON_AddNumberToObject(j,"ph_target",setup[1]/10.0);
    const uint8_t *caps=snap.data[CAPS];
    cJSON_AddBoolToObject(j,"ph_auto",caps[8]==2);cJSON_AddBoolToObject(j,"orp_auto",caps[9]==2);
    cJSON_AddNumberToObject(j,"ph_min",caps[4]/10.0);cJSON_AddNumberToObject(j,"ph_max",caps[5]/10.0);
    cJSON_AddNumberToObject(j,"orp_min_target",caps[6]*10);cJSON_AddNumberToObject(j,"orp_max_target",caps[7]*10);
    cJSON_AddNumberToObject(j,"orp_target",u16(setup+2));
    cJSON_AddNumberToObject(j,"chlorine_status",st[7]);cJSON_AddNumberToObject(j,"info_message",st[3]);
    cJSON_AddStringToObject(j,"info_text",info_text(st[3]));
    cJSON_AddStringToObject(j,"chlorine_text",chlorine_text(st[7]));
    cJSON_AddStringToObject(j,"acid_inhibit_text",settings[2]==0?"Not inhibited":settings[2]==1?"Inhibited indefinitely":"Inhibited for a period");
    cJSON_AddBoolToObject(j,"low_salt",st[3]==131);cJSON_AddBoolToObject(j,"cell_running",st[5]&32);
    cJSON_AddBoolToObject(j,"chemistry_valid",st[5]&2);cJSON_AddBoolToObject(j,"chemistry_current",st[5]&1);
    cJSON_AddBoolToObject(j,"pump_running",st[5]&16);cJSON_AddNumberToObject(j,"cell_hours",u32(stats+8));
    cJSON_AddNumberToObject(j,"low_salt_hours",u32(stats+12));cJSON_AddNumberToObject(j,"reversals",u16(stats+6));
    cJSON_AddNumberToObject(j,"previous_day_cell_load",stats[16]);cJSON_AddNumberToObject(j,"orp_min",u16(stats+4));
    cJSON_AddNumberToObject(j,"orp_max",u16(stats+2));cJSON_AddNumberToObject(j,"acid_inhibit_status",settings[2]);
    cJSON_AddNumberToObject(j,"acid_inhibit_minutes",u16(settings));
}
esp_err_t viron_post(httpd_req_t *req,uint8_t own){
    if(viron_busy()){httpd_resp_set_status(req,"409 Conflict");return httpd_resp_sendstr(req,"Read already running");}
    char buf[256]={0};
    if(req->content_len==0||req->content_len>=sizeof(buf))return httpd_resp_send_err(req,HTTPD_400_BAD_REQUEST,"Invalid request size");
    size_t off=0;while(off<req->content_len){int n=httpd_req_recv(req,buf+off,req->content_len-off);if(n<=0){mbedtls_platform_zeroize(buf,sizeof(buf));return ESP_FAIL;}off+=n;}
    cJSON *j=cJSON_Parse(buf);mbedtls_platform_zeroize(buf,sizeof(buf));
    if(!j)return httpd_resp_send_err(req,HTTPD_400_BAD_REQUEST,"Invalid JSON");
    cJSON *action=cJSON_GetObjectItemCaseSensitive(j,"action");
    esp_err_t rc=ESP_ERR_INVALID_ARG;
    if(cJSON_IsString(action)&&!strcmp(action->valuestring,"save")){
        cJSON *a=cJSON_GetObjectItemCaseSensitive(j,"address"),*t=cJSON_GetObjectItemCaseSensitive(j,"type"),*c=cJSON_GetObjectItemCaseSensitive(j,"code");
        if(cJSON_IsString(a)&&cJSON_IsNumber(t)&&cJSON_IsString(c)){rc=save(a->valuestring,t->valueint,c->valuestring);mbedtls_platform_zeroize(c->valuestring,strlen(c->valuestring));}
    }else if(cJSON_IsString(action)&&!strcmp(action->valuestring,"poll")){
        cJSON *enabled=cJSON_GetObjectItemCaseSensitive(j,"enabled"),*seconds=cJSON_GetObjectItemCaseSensitive(j,"seconds");
        if(cJSON_IsBool(enabled)&&cJSON_IsNumber(seconds)&&seconds->valueint>=10&&seconds->valueint<=300)
            rc=poll_config(cJSON_IsTrue(enabled),(unsigned)seconds->valueint);
    }else if(cJSON_IsString(action)&&!strcmp(action->valuestring,"read"))rc=begin(own);
    else if(cJSON_IsString(action)&&!strcmp(action->valuestring,"reset_stats")){
        if(cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(j,"confirm")))rc=viron_request_maintenance(own,3,12);
    }else if(cJSON_IsString(action)&&!strcmp(action->valuestring,"dismiss_info")){
        if(cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(j,"confirm")))rc=viron_request_maintenance(own,4,9);
    }else if(cJSON_IsString(action)&&!strcmp(action->valuestring,"reverse_cell")){
        if(cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(j,"confirm")))rc=viron_request_maintenance(own,6,13);
    }else if(cJSON_IsString(action)&&!strcmp(action->valuestring,"inhibit_acid")){
        cJSON *v=cJSON_GetObjectItemCaseSensitive(j,"minutes");
        if(cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(j,"confirm"))&&cJSON_IsNumber(v)&&v->valuedouble==v->valueint&&v->valueint>=1&&v->valueint<=VIRON_ACID_INHIBIT_MAX_MINUTES)rc=viron_request_maintenance(own,5,(unsigned)v->valueint);
    }else if(cJSON_IsString(action)&&!strcmp(action->valuestring,"trace_raw")){
        cJSON *v=cJSON_GetObjectItemCaseSensitive(j,"enabled");if(cJSON_IsBool(v)){viron_trace_set_raw(cJSON_IsTrue(v));rc=ESP_OK;}
    }else if(cJSON_IsString(action)&&(!strcmp(action->valuestring,"set_ph")||!strcmp(action->valuestring,"set_orp"))){
        cJSON *v=cJSON_GetObjectItemCaseSensitive(j,"value");bool ph=!strcmp(action->valuestring,"set_ph");
        if(cJSON_IsNumber(v)&&v->valuedouble==v->valueint&&v->valueint>=0)
            rc=viron_request_setpoint(own,ph,(unsigned)v->valueint);
    }
    cJSON_Delete(j);
    if(rc!=ESP_OK){httpd_resp_set_status(req,"400 Bad Request");return httpd_resp_sendstr(req,"Could not save/read; check device and access code");}
    return httpd_resp_sendstr(req,"OK");
}

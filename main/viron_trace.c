#include "viron_trace.h"
#include "freertos/FreeRTOS.h"
#include "esp_timer.h"
#include "esp_log.h"
#include <inttypes.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

// Passive, bounded in RAM. No allocations, writes to equipment, extra BLE
// traffic, flash wear, or extra tasks. Lock held only for a single record.
#define TRACE_CAP 768
#define DATA_CAP 10
typedef struct {
    uint32_t sec;
    uint8_t kind, len, data[DATA_CAP];
} trace_row_t;
_Static_assert(sizeof(trace_row_t)==16,"trace row size");
static trace_row_t rows[TRACE_CAP];
static trace_row_t last[21];
static bool seen[21];
static uint32_t total;
static bool raw_mode;
static bool setup_seen;
static uint8_t setup_known[5];
static uint32_t setup_last;
static portMUX_TYPE trace_lock=portMUX_INITIALIZER_UNLOCKED;

static void record(unsigned key,uint8_t kind,const uint8_t *p,unsigned n,unsigned min_period,unsigned heartbeat)
{
    if(key>=21||n>DATA_CAP||!n)return;
    trace_row_t r={.sec=(uint32_t)(esp_timer_get_time()/1000000),.kind=kind,.len=n};
    memcpy(r.data,p,n);
    portENTER_CRITICAL(&trace_lock);
    bool changed=!seen[key]||last[key].len!=n||memcmp(last[key].data,p,n)!=0;
    uint32_t age=r.sec-last[key].sec;
    if(!seen[key]||(changed&&age>=min_period)||age>=heartbeat){
        rows[total%TRACE_CAP]=r;
        ++total;
        last[key]=r;
        seen[key]=true;
    }
    portEXIT_CRITICAL(&trace_lock);
}
bool viron_trace_raw_enabled(void)
{
    portENTER_CRITICAL(&trace_lock);bool enabled=raw_mode;portEXIT_CRITICAL(&trace_lock);return enabled;
}
void viron_trace_set_raw(bool enabled)
{
    portENTER_CRITICAL(&trace_lock);raw_mode=enabled;setup_seen=false;portEXIT_CRITICAL(&trace_lock);
    ESP_LOGI("VIRON_TRACE","Raw BLE packet logging %s",enabled?"enabled":"disabled");
}
void viron_trace_raw_packet(unsigned characteristic,const uint8_t *data)
{
    if(!viron_trace_raw_enabled())return;
    char hex[41];for(unsigned i=0;i<20;++i)snprintf(hex+i*2,3,"%02X",data[i]);
    ESP_LOGI("VIRON_TRACE","uptime_s=%" PRIu32 " characteristic=%u data=%s",(uint32_t)(esp_timer_get_time()/1000000),characteristic,hex);
}
void viron_trace_event(unsigned action,unsigned phase,unsigned value)
{
    uint8_t b[]={action,phase,value&255,(value>>8)&255};
    record(18,0xf5,b,sizeof(b),0,0);
    ESP_LOGI("VIRON_TRACE","action=%u phase=%u value=%u uptime_s=%" PRIu32,action,phase,value,(uint32_t)(esp_timer_get_time()/1000000));
}
void viron_trace_stats(const uint8_t *stats)
{
    record(19,0xf6,stats,10,0,300);
    record(20,0xf7,stats+10,10,0,300);
}
void viron_trace_bus(uint8_t cmd,const uint8_t *p,int len)
{
    if(cmd==0x38 && len>=3 && len<=DATA_CAP && p[1]==0x0b){
        static const uint8_t regs[]={0xe7,0xe8,0xe9,0xea,0xeb,0xd9,0xc3,0xc4};
        for(unsigned i=0;i<sizeof(regs);++i)if(p[0]==regs[i]){
            record(i,cmd,p,len,i==1?15:0,300);
            return;
        }
    }
    if(cmd==0x12&&len==1)record(8,cmd,p,len,0,300);
    if((cmd==0x1d||cmd==0x1f)&&len==3&&(p[0]==1||p[0]==2)){
        unsigned key=(cmd==0x1d?9:11)+p[0]-1;
        record(key,cmd,p,len,cmd==0x1f?60:0,300);
    }
}
void viron_trace_ble(const uint8_t *state,const uint8_t *stats,const uint8_t *settings,const uint8_t *setup,const uint8_t *caps)
{
    // Raw bytes, not speculative names. 0xf0 = state mode, speed, flags,
    // message, chlorine status, reversal LE16, inhibit status, inhibit LE16.
    uint8_t b[]={state[0],state[1],state[5],state[3],state[7],
                 stats[6],stats[7],settings[2],settings[0],settings[1]};
    record(13,0xf0,b,sizeof(b),0,120);
    // Raw setup and capabilities, split into 10-byte blocks; no auth/key data.
    // Preserve complete paired samples, not just understood bytes.
    // Unknown tail variation alone does not trigger routine recording.
    uint32_t now=(uint32_t)(esp_timer_get_time()/1000000);
    portENTER_CRITICAL(&trace_lock);
    bool save=raw_mode||!setup_seen||memcmp(setup_known,setup,5)!=0||now-setup_last>=300;
    if(save){memcpy(setup_known,setup,5);setup_seen=true;setup_last=now;}
    portEXIT_CRITICAL(&trace_lock);
    if(save){record(14,0xf1,setup,10,0,0);record(15,0xf2,setup+10,10,0,0);}
    record(16,0xf3,caps,10,0,1800);
    record(17,0xf4,caps+10,10,0,1800);
}
esp_err_t viron_trace_download(httpd_req_t *req)
{
    uint32_t end;
    portENTER_CRITICAL(&trace_lock);
    end=total;
    portEXIT_CRITICAL(&trace_lock);
    uint32_t start=end>TRACE_CAP?end-TRACE_CAP:0;
    char line[192];
    httpd_resp_set_type(req,"text/csv; charset=utf-8");
    httpd_resp_set_hdr(req,"Content-Disposition","attachment; filename=viron-trace.csv");
    httpd_resp_set_hdr(req,"Cache-Control","no-store");
    snprintf(line,sizeof(line),"# export_epoch=%" PRIu32 ",export_uptime_s=%" PRIu32 ",first_seq=%" PRIu32 ",end_seq=%" PRIu32 ",overwritten_before_export=%" PRIu32 "\n",(uint32_t)time(NULL),(uint32_t)(esp_timer_get_time()/1000000),start,end,start);
    if(httpd_resp_sendstr_chunk(req,line)!=ESP_OK)return ESP_FAIL;
    if(httpd_resp_sendstr_chunk(req,"# bus CMD38=reg slot value, CMD12=status, CMD1D=setpoint, CMD1F=reading\n# BLE F0=mode speed flags info chlorine reversal_lo reversal_hi inhibit_status inhibit_lo inhibit_hi; F1/F2=setup, F3/F4=capabilities (first/second 10 bytes); F5=action (1=pH tenths,2=ORP mV,3=reset stats,4=dismiss info,5=timed acid inhibit minutes,6=cell reversal), phase (1=send,2=ATT ack,3=readback), value LE16; F6/F7=raw statistics\nsequence,uptime_s,source,kind_hex,payload_hex\n")!=ESP_OK)return ESP_FAIL;
    for(uint32_t seq=start;seq<end;++seq){
        trace_row_t r;
        portENTER_CRITICAL(&trace_lock);
        bool present=total-seq<=TRACE_CAP;
        if(present)r=rows[seq%TRACE_CAP];
        portEXIT_CRITICAL(&trace_lock);
        if(!present){
            snprintf(line,sizeof(line),"%" PRIu32 ",,overwritten,,\n",seq);
        }else{
            int pos=snprintf(line,sizeof(line),"%" PRIu32 ",%" PRIu32 ",%s,%02X,",seq,r.sec,r.kind>=0xf0?"BLE":"BUS",r.kind);
            for(unsigned j=0;j<r.len;++j)pos+=snprintf(line+pos,sizeof(line)-pos,"%s%02X",j?" ":"",r.data[j]);
            snprintf(line+pos,sizeof(line)-pos,"\n");
        }
        if(httpd_resp_sendstr_chunk(req,line)!=ESP_OK)return ESP_FAIL;
    }
    return httpd_resp_send_chunk(req,NULL,0);
}

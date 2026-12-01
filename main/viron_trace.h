#pragma once
#include <stdint.h>
#include <stdbool.h>
#ifdef ESP_PLATFORM
bool viron_trace_raw_enabled(void);
void viron_trace_set_raw(bool enabled);
void viron_trace_raw_packet(unsigned characteristic,const uint8_t *data);
void viron_trace_event(unsigned action,unsigned phase,unsigned value);
void viron_trace_stats(const uint8_t *stats);
void viron_trace_bus(uint8_t cmd,const uint8_t *p,int len);
void viron_trace_ble(const uint8_t *state,const uint8_t *stats,const uint8_t *settings,const uint8_t *setup,const uint8_t *caps);
#include "esp_http_server.h"
esp_err_t viron_trace_download(httpd_req_t *req);
#else
// Host decoder tests do not link the ESP-only diagnostics.
static inline void viron_trace_bus(uint8_t cmd,const uint8_t *p,int len)
{ (void)cmd; (void)p; (void)len; }
#endif

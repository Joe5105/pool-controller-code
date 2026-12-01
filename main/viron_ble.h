#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_http_server.h"
#include "viron_telemetry.h"
void viron_init(void);
bool viron_busy(void);
void viron_reset(int reason);
esp_err_t viron_post(httpd_req_t *req, uint8_t own_type);

void viron_poll(uint8_t own_type);
// Caller holds manager operation mutex; tenths of pH or mV.
esp_err_t viron_request_setpoint(uint8_t own,bool ph,unsigned value);

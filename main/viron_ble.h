#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_http_server.h"
#include "cJSON.h"
void viron_init(void);
bool viron_busy(void);
void viron_reset(int reason);
esp_err_t viron_post(httpd_req_t *req, uint8_t own_type);
void viron_status(cJSON *root);

void viron_poll(uint8_t own_type);

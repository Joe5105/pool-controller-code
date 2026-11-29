#pragma once
#include "esp_http_server.h"

void ble_manager_init(void);
void ble_manager_register(httpd_handle_t server);

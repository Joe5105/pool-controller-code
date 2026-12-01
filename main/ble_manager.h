#pragma once
#include "esp_http_server.h"
#include <stdbool.h>

void ble_manager_init(void);
void ble_manager_register(httpd_handle_t server);
bool ble_manager_setpoint_command(bool ph,const char *data,int len);

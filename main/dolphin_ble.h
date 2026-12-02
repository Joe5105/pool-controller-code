#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "host/ble_hs.h"
#include "cJSON.h"
#include "esp_err.h"

void dolphin_init(void);
bool dolphin_busy(void);
void dolphin_reset(int reason);
int dolphin_probe(uint8_t own, const ble_addr_t *peer);
void dolphin_status(cJSON *root);

// Manager serializes operations against Viron and scanning.
esp_err_t dolphin_save_last(void);
esp_err_t dolphin_set_poll(bool enable);
int dolphin_read_saved(uint8_t own);
void dolphin_poll(uint8_t own);

int dolphin_control(uint8_t own,bool on);

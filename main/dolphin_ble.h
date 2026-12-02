#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "host/ble_hs.h"
#include "cJSON.h"

void dolphin_init(void);
bool dolphin_busy(void);
void dolphin_reset(int reason);
int dolphin_probe(uint8_t own, const ble_addr_t *peer);
void dolphin_status(cJSON *root);

#pragma once
#include "cJSON.h"
// Cached status only; no NimBLE dependency for MQTT and host tests.
void dolphin_status(cJSON *root);

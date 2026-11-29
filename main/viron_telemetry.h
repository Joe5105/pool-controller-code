#pragma once
#include "cJSON.h"
// Cached telemetry only; no HTTP or NimBLE dependencies for consumers.
void viron_status(cJSON *root);

#pragma once
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
static inline void diag_stack_sample(const char *name, TickType_t *last)
{
    TickType_t now=xTaskGetTickCount();
    TickType_t interval=pdMS_TO_TICKS(now<pdMS_TO_TICKS(120000)?15000:300000);
    if(now-*last<interval)return;
    *last=now;
    ESP_LOGI("STACK_MON","%s minimum free stack=%u B",name,(unsigned)uxTaskGetStackHighWaterMark(NULL));
}

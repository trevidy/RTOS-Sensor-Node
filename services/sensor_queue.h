#pragma once

#include "sensor.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

#define SENSOR_QUEUE_DEPTH 5

// wraps sensor_reading_t rather than editing directly
typedef struct{
    bool valid;
    sensor_reading_t reading;
} sensor_queue_msg_t;

extern QueueHandle_t sensor_queue;

void sensor_queue_init();
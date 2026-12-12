#pragma once
#include <stdbool.h>

typedef struct {
    float reconstruction_error;
    bool is_anomaly;
} anomaly_result_t;

bool anomaly_detector_init();
anomaly_result_t anomaly_detector_run(float temp, float humidity, float pressure);
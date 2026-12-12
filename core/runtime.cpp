#include "runtime.h"
#include <stdio.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "event_queue.h"
#include "state_machine.h"
#include "logger.h"
#include "config_store.h"
#include "watchdog.h"
#include "nvs_flash.h"
#include "boot.h"
#include "sensor.h"
#include "crash_log.h"
#include "wifi_manager.h"
#include "mqtt_client_service.h"
#include "anomaly_detector.h"
#include "button.h"
#include "sensor_queue.h"
#include "sensor_task.h"

#include "esp_heap_caps.h" // head monitoring
#include "esp_timer.h" // uptime tracking

void log_memory_usage(){
    size_t free = heap_caps_get_free_size(MALLOC_CAP_8BIT);
    printf("Free heap: %d bytes\n", free);
}

void runtime_start()
{
    printf("Runtime starting...\n");

    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        nvs_flash_erase();
        nvs_flash_init();
    }

    logger_init();
    crash_log_init();
    config_init();
    watchdog_init();
    event_queue_init();
    state_machine_init();

    sensor_init();
    sensor_queue_init();

    anomaly_detector_init();

    button_init();
    wifi_manager_init("TELUS0605", "FK6xnrG7hkVh26nX");
    //wifi_manager_init("TELUS4602", "5vbp2qmtv8");
    //wifi_manager_init("MontgoH12", "ctcsti#123");
    mqtt_service_init("mqtt://broker.hivemq.com"); // public broker for testing

    state_machine_handle_event({EVT_BOOT,0});
    state_machine_handle_event({EVT_INIT_DONE,0});

    vTaskDelay(pdMS_TO_TICKS(500));

    sensor_task_start();

    event_t event;

    printf("main task stack free (min ever): %u bytes\n", (unsigned)uxTaskGetStackHighWaterMark(NULL));
    while (true)
    {
        sensor_queue_msg_t msg;

        // 10ms timeout: how long we wait for a sensor reading. either it shows
        // up and we handle it immediately, or 10ms passes and we fall through to service 
        // events/watchdog just like before.

        if (xQueueReceive(sensor_queue, &msg, pdMS_TO_TICKS(10)) == pdTRUE){  
            printf("runtime_task running on core %d\n", xPortGetCoreID());

            if (msg.valid){
                printf("Temp: %.1fC Humidity: %.1f %% Pressure: %.1f hPa\n", msg.reading.temperature, msg.reading.humidity, msg.reading.pressure);
                event_post({EVT_SENSOR_READY,0});

                anomaly_result_t anomaly = anomaly_detector_run(msg.reading.temperature,
                                                                msg.reading.humidity,
                                                                msg.reading.pressure);
                printf("Reconstruction error: %.6f%s\n", anomaly.reconstruction_error,
                       anomaly.is_anomaly ? " (ANOMALY)" : "");
                if (anomaly.is_anomaly)
                {
                    event_post({EVT_ANOMALY_DETECTED, 0});
                }

                const char *state_name = state_machine_get_state_name();
                mqtt_publish_telemetry(&msg.reading, state_name, state_machine_get_fault_count());
                printf("main task stack free (min ever): %u bytes\n", (unsigned)uxTaskGetStackHighWaterMark(NULL));
            }
            else{
                printf("Did not get sensor reading..\n.");
                event_post({EVT_SENSOR_TIMEOUT,0});
                mqtt_publish_fault("sensor_timeout");
            }

            log_memory_usage();
            int64_t uptime_sec = esp_timer_get_time()/1000000;
            printf("Uptime: %lld s\n", uptime_sec);
            boot_count();
        }
        
        if (event_get(&event))
        {
            state_machine_handle_event(event);
        }

        if (state_machine_should_kick_wdt())
        {
            watchdog_kick(); //twdt for IDLE, INIT, ACTIVE, & BOOT. Not for FAULT & SAFE_MODE
        }
    }
}
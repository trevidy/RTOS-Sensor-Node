#include "sensor_task.h"
#include "sensor_queue.h"
#include "sensor.h"
#include "logger.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_task_wdt.h"

#define SENSOR_TASK_INTERVAL_MS 1000

static void sensor_task(void *arg){
    esp_task_wdt_add(NULL);
    while (true){
        sensor_queue_msg_t msg;

        msg.valid = sensor_read(&msg.reading); // keep the i2c call

        // short timeout rather than blocking indefinitely
        // if the queue is full, this task doesn't stall waiting for room.
        // it drops this reading and tries again next cycle
        if (xQueueSend(sensor_queue, &msg, pdMS_TO_TICKS(100)) != pdTRUE){
            log_message(LOG_WARN, "sensor_task: queue full, dropped a reading");
        }

        vTaskDelay(pdMS_TO_TICKS(SENSOR_TASK_INTERVAL_MS));
    }

}

void sensor_task_start(){
    xTaskCreate(sensor_task, "sensor_task", 4096, NULL, 2, NULL);
}
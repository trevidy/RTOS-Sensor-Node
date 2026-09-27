#include "sensor_queue.h"
#include "logger.h"
 
QueueHandle_t sensor_queue = NULL;
 
void sensor_queue_init()
{
    sensor_queue = xQueueCreate(SENSOR_QUEUE_DEPTH, sizeof(sensor_queue_msg_t));
 
    if (sensor_queue == NULL)
    {
        log_message(LOG_ERROR, "sensor_queue: failed to create queue");
        return;
    }
 
    log_message(LOG_INFO, "sensor_queue: initialized");
}
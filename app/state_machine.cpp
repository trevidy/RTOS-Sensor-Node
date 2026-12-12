#include "state_machine.h"
#include "freertos/FreeRTOS.h"  // Added for pdMS_TO_TICKS
#include "freertos/task.h"      // Added for vTaskDelay
#include "watchdog.h"
#include "logger.h"
#include "esp_system.h"
#include "crash_log.h"
#include <stdio.h>

static system_state_t current_state;
static int fault_count = 0;

#define MAX_FAULTS 3

static void on_enter(system_state_t state);
static void on_exit(system_state_t state);

void state_machine_init()
{
    current_state = STATE_BOOT; //type enum 'system_state_t' can hold one value at a time.
    fault_count = 0;
    log_message(LOG_INFO, "state machine initialized\n");
    on_enter(STATE_BOOT); //manually enter since we bypass transition_to()
}

system_state_t state_machine_get_state()
{
    return current_state;
}

// Call this from runtime loop - true means kick the watchdog, false means don't
bool state_machine_should_kick_wdt()
{
    return (current_state == STATE_IDLE   || 
            current_state == STATE_INIT   ||
            current_state == STATE_ACTIVE ||
            current_state == STATE_BOOT);
}


static void transition_to(system_state_t new_state)
{
    if(new_state == current_state)
    {
        return;
    }    
    on_exit(current_state);

    current_state = new_state;

    on_enter(new_state);
}

void state_machine_handle_event(event_t event)
{
    switch (current_state)
    {
        case STATE_BOOT:

            if(event.type == EVT_BOOT)
            {
                transition_to(STATE_INIT);
            }
            
            break;
        
        case STATE_INIT:

            if(event.type == EVT_INIT_DONE)
            {
                transition_to(STATE_IDLE);
            }

            break;

        case STATE_IDLE:

            if (event.type == EVT_SENSOR_READY)
            {
                transition_to(STATE_ACTIVE);
            }

            else if(event.type == EVT_SENSOR_TIMEOUT)
            {
                transition_to(STATE_FAULT);
            }

            else if (event.type == EVT_ANOMALY_DETECTED)
            {
                log_message(LOG_WARN, "Anomaly detected - elevated reconstruction error- current state: IDLE");
            }
            
            else if(event.type == EVT_BUTTON_LONG_PRESS)
            {
                transition_to(STATE_SAFE_MODE);
            }

            break;

        case STATE_ACTIVE:

            if(event.type == EVT_PROCESS_DONE)
            {
                transition_to(STATE_IDLE);
            }
            
            else if (event.type == EVT_SENSOR_TIMEOUT)
            {
                transition_to(STATE_FAULT);
            }

            else if (event.type == EVT_ANOMALY_DETECTED)
            {
                log_message(LOG_WARN, "Anomaly detected - elevated reconstruction error - current state: ACTIVE");
            }
            
            else if(event.type == EVT_BUTTON_LONG_PRESS)
            {
                transition_to(STATE_SAFE_MODE);
            }

            break;
            
        case STATE_FAULT:

            if(event.type == EVT_SENSOR_READY)
            {
                fault_count = 0;
                printf("Sensor data received. fault count back to zero: (%d) ===", fault_count);
                transition_to(STATE_IDLE);
            }
            
            else if (event.type == EVT_SENSOR_TIMEOUT)
            {
                fault_count++;
                printf("Sensor timeout. fault count: (%d/%d) ===\n", fault_count, MAX_FAULTS);
                if (fault_count >= MAX_FAULTS)
                    transition_to(STATE_SAFE_MODE);
            }
            else if(event.type == EVT_BUTTON_LONG_PRESS)
            {
                transition_to(STATE_SAFE_MODE);
            }

            break;

        case STATE_SAFE_MODE:
            if(event.type == EVT_BUTTON_SHORT_PRESS)
            {
                fault_count = 0;
                log_message(LOG_INFO, "Fault manually acknoledged via button - fault count reset");
                transition_to(STATE_IDLE);
            }
            break;
        
        default:
            break;
    }
}

static void on_enter(system_state_t state)
{
    switch (state)
    {
        case STATE_BOOT:
            log_message(LOG_INFO, "=== BOOT ===");
            break;
        
        case STATE_INIT:
            log_message(LOG_INFO, "=== INIT ===");
            break;

        case STATE_IDLE:
            log_message(LOG_INFO, "=== IDLE ===");
            printf("\n");
            break;

        case STATE_ACTIVE:
            log_message(LOG_INFO, "=== ACTIVE ===");
            event_post({EVT_PROCESS_DONE,0});
            break;

        case STATE_FAULT:
            fault_count++;
            printf("=== FAULT === recoverable error detected (%d/%d) ===", fault_count, MAX_FAULTS);
            break;

        case STATE_SAFE_MODE:
            log_message(LOG_FATAL, "=== SAFE MODE === \n Press button shortly to return to IDLE mode");
            // crash_log_write("SAFE_MODE", fault_count); // persists to NVS before reboot
            // // don't kick the WDT, but give the logger a moment to flush
            // vTaskDelay(pdMS_TO_TICKS(2000)); //only pauses this task. other tasks continues to run. 
            // esp_restart();
            break;
    }
}

static void on_exit(system_state_t state)
{
    switch (state)
    {
        case STATE_ACTIVE:
            log_message(LOG_INFO, "Leaving ACTIVE state...");
            break;
        
        default:
            break;
    }
}

const char* state_machine_get_state_name()
{
    switch (current_state)
    {
        case STATE_BOOT: return "BOOT";
        case STATE_INIT: return "INIT";
        case STATE_IDLE: return "IDLE";
        case STATE_ACTIVE: return "ACTIVE";
        case STATE_FAULT: return "FAULT";
        case STATE_SAFE_MODE: return "SAFE_MODE";
        default: return "UNKNOWN";

    }
}

int state_machine_get_fault_count()
{
    return fault_count;
}
#include <stdbool.h>
#include <stdio.h>

#include "app_config.h"
#include "trip_button.h"

#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static bool s_trip_active = false;
static portMUX_TYPE s_trip_mux = portMUX_INITIALIZER_UNLOCKED;

bool TripButton_IsActive(void)
{
    bool active;
    portENTER_CRITICAL(&s_trip_mux);
    active = s_trip_active;
    portEXIT_CRITICAL(&s_trip_mux);
    return active;
}

void TripButton_SetActive(bool active, const char *source)
{
    bool changed = false;

    portENTER_CRITICAL(&s_trip_mux);
    if (s_trip_active != active)
    {
        s_trip_active = active;
        changed = true;
    }
    portEXIT_CRITICAL(&s_trip_mux);

    if (changed)
    {
        printf("TRIP_BUTTON,%s,%s\n", active ? "START" : "STOP",
               (source != NULL) ? source : "UNKNOWN");
    }
    else
    {
        printf("TRIP_BUTTON,STATE,%s\n", active ? "ACTIVE" : "IDLE");
    }
}

void TripButton_Toggle(void)
{
    bool active;

    portENTER_CRITICAL(&s_trip_mux);
    s_trip_active = !s_trip_active;
    active = s_trip_active;
    portEXIT_CRITICAL(&s_trip_mux);

    printf("TRIP_BUTTON,%s,BUTTON\n", active ? "START" : "STOP");
}

static void TripButton_Task(void *pvParameters)
{
    (void)pvParameters;

    /* Entrada estable en reposo: HIGH por pull-up interno. */
    int stable_level = 1;
    int last_read_level = 1;
    TickType_t last_transition = xTaskGetTickCount();
    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(TRIP_BUTTON_POLL_MS);
    const TickType_t debounce = pdMS_TO_TICKS(TRIP_BUTTON_DEBOUNCE_MS);

    while (1)
    {
        int level = gpio_get_level(TRIP_BUTTON_GPIO);
        TickType_t now = xTaskGetTickCount();

        if (level != last_read_level)
        {
            last_read_level = level;
            last_transition = now;
        }

        /* Acepta el nuevo nivel solo si se mantuvo estable el tiempo de debounce. */
        if ((level != stable_level) && ((now - last_transition) >= debounce))
        {
            stable_level = level;

            /* El pulsador es normalmente abierto y conecta GPIO27 a GND al presionar. */
            if (stable_level == 0)
            {
                TripButton_Toggle();
            }
        }

        /* La tarea cede CPU en cada periodo: no hay busy-wait ni delay bloqueante. */
        vTaskDelayUntil(&last_wake, period);
    }
}

esp_err_t TripButton_ServiceStart(void)
{
    const gpio_config_t config = {
        .pin_bit_mask = (1ULL << TRIP_BUTTON_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };

    esp_err_t error = gpio_config(&config);
    if (error != ESP_OK)
    {
        return error;
    }

    BaseType_t result = xTaskCreate(
        TripButton_Task,
        "TripButton_Task",
        TRIP_BUTTON_TASK_STACK_SIZE,
        NULL,
        TRIP_BUTTON_TASK_PRIORITY,
        NULL
    );

    if (result != pdPASS)
    {
        return ESP_ERR_NO_MEM;
    }

    printf("TRIP_BUTTON,READY,GPIO%d,ACTIVE_LOW\n", TRIP_BUTTON_GPIO);
    return ESP_OK;
}

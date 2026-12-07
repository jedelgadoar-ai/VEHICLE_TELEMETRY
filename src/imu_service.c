#include <stdio.h>
#include <stdint.h>

#include "app_config.h"
#include "imu_service.h"
#include "bma180.h"
#include "itg3205.h"

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

#if (configTICK_RATE_HZ != FREERTOS_TICK_HZ)
#error "Configurar CONFIG_FREERTOS_HZ=1000 para un tick de 1 ms."
#endif

typedef struct
{
    i2c_master_dev_handle_t bma180_handle;
    i2c_master_dev_handle_t itg3205_handle;
} IMU_Devices_t;

/* Elemento que viaja desde la tarea de adquisición hacia la tarea UART TX. */
typedef struct
{
    uint32_t sample_number;
    int64_t timestamp_us;

    int16_t ax_raw;
    int16_t ay_raw;
    int16_t az_raw;

    int32_t ax_millig;
    int32_t ay_millig;
    int32_t az_millig;

    int16_t gx_raw;
    int16_t gy_raw;
    int16_t gz_raw;

    int32_t gx_mdeg_s;
    int32_t gy_mdeg_s;
    int32_t gz_mdeg_s;
} IMU_Telemetry_t;

static IMU_Devices_t s_imu_devices;
static IMU_Status_t s_imu_status;
static QueueHandle_t s_telemetry_queue;

/* Protege la lectura/escritura de estado compartido entre tareas. */
static portMUX_TYPE s_status_mux = portMUX_INITIALIZER_UNLOCKED;

static int32_t BMA180_CalibrateMilliG(
    int16_t raw,
    int32_t offset,
    int32_t sensitivity
)
{
    int32_t corrected = (int32_t)raw - offset;
    int32_t scaled = corrected * 1000;

    if (scaled >= 0)
    {
        scaled += sensitivity / 2;
    }
    else
    {
        scaled -= sensitivity / 2;
    }

    return scaled / sensitivity;
}

static int32_t ITG3205_CalibrateMilliDps(
    int16_t raw,
    float offset
)
{
    float corrected = (float)raw - offset;
    float velocity = (corrected * 1000.0f) / ITG3205_SENSITIVITY;

    if (velocity >= 0.0f)
    {
        velocity += 0.5f;
    }
    else
    {
        velocity -= 0.5f;
    }

    return (int32_t)velocity;
}

void IMU_ServiceGetStatus(IMU_Status_t *status)
{
    if (status == NULL)
    {
        return;
    }

    portENTER_CRITICAL(&s_status_mux);
    *status = s_imu_status;
    portEXIT_CRITICAL(&s_status_mux);
}

/*
 * Tarea de transmision:
 * espera por elementos de la cola; la espera bloquea solo esta tarea.
 * La adquisicion IMU puede seguir ejecutandose en paralelo.
 */
static void Telemetry_TX_Task(void *pvParameters)
{
    (void)pvParameters;
    IMU_Telemetry_t sample;

    while (1)
    {
        if (xQueueReceive(s_telemetry_queue, &sample, portMAX_DELAY) == pdTRUE)
        {
            /*
             * Formato IMU_DATA conservado exactamente para que los loggers
             * y analizadores existentes continúen funcionando.
             */
            printf(
                "IMU_DATA,%lu,%lld,"
                "%d,%d,%d,"
                "%ld,%ld,%ld,"
                "%d,%d,%d,"
                "%ld,%ld,%ld\n",

                (unsigned long)sample.sample_number,
                (long long)sample.timestamp_us,

                sample.ax_raw,
                sample.ay_raw,
                sample.az_raw,

                (long)sample.ax_millig,
                (long)sample.ay_millig,
                (long)sample.az_millig,

                sample.gx_raw,
                sample.gy_raw,
                sample.gz_raw,

                (long)sample.gx_mdeg_s,
                (long)sample.gy_mdeg_s,
                (long)sample.gz_mdeg_s
            );
        }
    }
}

static void IMU_Task(void *pvParameters)
{
    IMU_Devices_t *devices = (IMU_Devices_t *)pvParameters;

    BMA180_Data_t acceleration_raw;
    ITG3205_Data_t gyro_raw;

    /*
     * FreeRTOS tick: 1000 Hz -> 1 tick = 1 ms.
     * Periodo: 10 ms -> 10 ticks -> 100 Hz.
     *
     * vTaskDelayUntil() suspende esta tarea de forma periodica y deja
     * que el planificador ejecute las demas tareas.
     */
    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t period_ticks = pdMS_TO_TICKS(SAMPLE_PERIOD_MS);
    const TickType_t startup_settle_ticks =
        pdMS_TO_TICKS(SAMPLE_STARTUP_SETTLE_MS);

    const TickType_t startup_tick = last_wake;
    uint32_t sample_number = 0;

    while (1)
    {
        TickType_t now = xTaskGetTickCount();

        /*
         * Estabilizacion no bloqueante:
         * el tiempo transcurre mientras esta tarea sigue su calendario RTOS.
         */
        if ((TickType_t)(now - startup_tick) >= startup_settle_ticks)
        {
            IMU_Telemetry_t output;
            int64_t timestamp_us = esp_timer_get_time();

            esp_err_t acc_error = BMA180_ReadRaw(
                devices->bma180_handle,
                &acceleration_raw
            );

            esp_err_t gyro_error = ITG3205_ReadRaw(
                devices->itg3205_handle,
                &gyro_raw
            );

            portENTER_CRITICAL(&s_status_mux);
            s_imu_status.samples_attempted++;
            s_imu_status.last_timestamp_us = timestamp_us;
            if (acc_error != ESP_OK)
            {
                s_imu_status.bma180_errors++;
            }
            if (gyro_error != ESP_OK)
            {
                s_imu_status.itg3205_errors++;
            }
            portEXIT_CRITICAL(&s_status_mux);

            if (acc_error == ESP_OK && gyro_error == ESP_OK)
            {
                output.sample_number = sample_number;
                output.timestamp_us = timestamp_us;

                output.ax_raw = acceleration_raw.x;
                output.ay_raw = acceleration_raw.y;
                output.az_raw = acceleration_raw.z;

                output.ax_millig = BMA180_CalibrateMilliG(
                    acceleration_raw.x,
                    BMA180_OFFSET_X,
                    BMA180_SENSITIVITY_X
                );

                output.ay_millig = BMA180_CalibrateMilliG(
                    acceleration_raw.y,
                    BMA180_OFFSET_Y,
                    BMA180_SENSITIVITY_Y
                );

                output.az_millig = BMA180_CalibrateMilliG(
                    acceleration_raw.z,
                    BMA180_OFFSET_Z,
                    BMA180_SENSITIVITY_Z
                );

                output.gx_raw = gyro_raw.x;
                output.gy_raw = gyro_raw.y;
                output.gz_raw = gyro_raw.z;

                output.gx_mdeg_s = ITG3205_CalibrateMilliDps(
                    gyro_raw.x,
                    ITG3205_OFFSET_X
                );

                output.gy_mdeg_s = ITG3205_CalibrateMilliDps(
                    gyro_raw.y,
                    ITG3205_OFFSET_Y
                );

                output.gz_mdeg_s = ITG3205_CalibrateMilliDps(
                    gyro_raw.z,
                    ITG3205_OFFSET_Z
                );

                portENTER_CRITICAL(&s_status_mux);
                s_imu_status.samples_ok++;
                s_imu_status.ax_millig = output.ax_millig;
                s_imu_status.ay_millig = output.ay_millig;
                s_imu_status.az_millig = output.az_millig;
                s_imu_status.gx_mdeg_s = output.gx_mdeg_s;
                s_imu_status.gy_mdeg_s = output.gy_mdeg_s;
                s_imu_status.gz_mdeg_s = output.gz_mdeg_s;
                portEXIT_CRITICAL(&s_status_mux);

                /*
                 * Envio no bloqueante a la cola: timeout = 0.
                 * Si TX se retrasa, la tarea de adquisicion no espera;
                 * se incrementa un contador de muestras no transmitidas.
                 */
                if (xQueueSend(s_telemetry_queue, &output, 0) != pdTRUE)
                {
                    portENTER_CRITICAL(&s_status_mux);
                    s_imu_status.telemetry_dropped++;
                    portEXIT_CRITICAL(&s_status_mux);
                }
            }

            sample_number++;
        }

        vTaskDelayUntil(&last_wake, period_ticks);
    }
}

esp_err_t IMU_ServiceStart(
    i2c_master_dev_handle_t bma180_handle,
    i2c_master_dev_handle_t itg3205_handle
)
{
    if (bma180_handle == NULL || itg3205_handle == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }

    s_imu_devices.bma180_handle = bma180_handle;
    s_imu_devices.itg3205_handle = itg3205_handle;

    s_telemetry_queue = xQueueCreate(
        IMU_TELEMETRY_QUEUE_LENGTH,
        sizeof(IMU_Telemetry_t)
    );

    if (s_telemetry_queue == NULL)
    {
        return ESP_ERR_NO_MEM;
    }

    TaskHandle_t tx_task_handle = NULL;
    BaseType_t tx_result = xTaskCreate(
        Telemetry_TX_Task,
        "Telemetry_TX",
        TELEMETRY_TX_TASK_STACK_SIZE,
        NULL,
        TELEMETRY_TX_TASK_PRIORITY,
        &tx_task_handle
    );

    if (tx_result != pdPASS)
    {
        vQueueDelete(s_telemetry_queue);
        s_telemetry_queue = NULL;
        return ESP_ERR_NO_MEM;
    }

    BaseType_t imu_result = xTaskCreate(
        IMU_Task,
        "IMU_Task",
        IMU_TASK_STACK_SIZE,
        (void *)&s_imu_devices,
        IMU_TASK_PRIORITY,
        NULL
    );

    if (imu_result != pdPASS)
    {
        vTaskDelete(tx_task_handle);
        vQueueDelete(s_telemetry_queue);
        s_telemetry_queue = NULL;
        return ESP_ERR_NO_MEM;
    }

    return ESP_OK;
}

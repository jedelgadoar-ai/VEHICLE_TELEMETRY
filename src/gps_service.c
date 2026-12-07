#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <stdio.h>

#include "app_config.h"
#include "gps_service.h"

#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

#define GPS_NMEA_LINE_SIZE  128
#define GPS_RX_CHUNK_SIZE    96
#define GPS_TX_QUEUE_LENGTH   4

static GPS_Status_t s_gps_status;
static portMUX_TYPE s_gps_status_mux = portMUX_INITIALIZER_UNLOCKED;
static char s_nmea_line[GPS_NMEA_LINE_SIZE];
static size_t s_nmea_length;
static QueueHandle_t s_gps_tx_queue;

static void GPS_StatusUpdate(const GPS_Status_t *status)
{
    portENTER_CRITICAL(&s_gps_status_mux);
    s_gps_status = *status;
    portEXIT_CRITICAL(&s_gps_status_mux);
}

void GPS_ServiceGetStatus(GPS_Status_t *status)
{
    if (status == NULL)
    {
        return;
    }

    portENTER_CRITICAL(&s_gps_status_mux);
    *status = s_gps_status;
    portEXIT_CRITICAL(&s_gps_status_mux);
}

static bool GPS_ChecksumValid(const char *line)
{
    if (line == NULL || line[0] != '$')
    {
        return false;
    }

    const char *star = strchr(line, '*');
    if (star == NULL || strlen(star + 1) < 2)
    {
        return false;
    }

    unsigned int expected = 0;
    if (sscanf(star + 1, "%2x", &expected) != 1)
    {
        return false;
    }

    uint8_t checksum = 0;
    for (const char *cursor = line + 1; cursor < star; ++cursor)
    {
        checksum ^= (uint8_t)(*cursor);
    }

    return checksum == (uint8_t)expected;
}

/* Convierte ddmm.mmmm / dddmm.mmmm a grados decimales con signo. */
static bool GPS_ParseCoordinate(const char *value, const char *hemisphere,
                                bool is_latitude, double *degrees_out)
{
    if (value == NULL || hemisphere == NULL || degrees_out == NULL ||
        value[0] == '\0' || hemisphere[0] == '\0')
    {
        return false;
    }

    char *end = NULL;
    double raw = strtod(value, &end);
    if (end == value || *end != '\0' || !isfinite(raw) || raw < 0.0)
    {
        return false;
    }

    int degrees = (int)(raw / 100.0);
    double minutes = raw - ((double)degrees * 100.0);
    double limit = is_latitude ? 90.0 : 180.0;

    if (minutes < 0.0 || minutes >= 60.0 || (double)degrees > limit)
    {
        return false;
    }

    double result = (double)degrees + minutes / 60.0;
    if (result > limit)
    {
        return false;
    }

    char hemi = hemisphere[0];
    if ((is_latitude && hemi == 'S') || (!is_latitude && hemi == 'W'))
    {
        result = -result;
    }
    else if (!((is_latitude && hemi == 'N') || (!is_latitude && hemi == 'E')))
    {
        return false;
    }

    *degrees_out = result;
    return true;
}

/* Divide una sentencia sin colapsar campos vacios, como exige NMEA. */
static size_t GPS_SplitFields(char *sentence, char **fields, size_t capacity)
{
    if (sentence == NULL || fields == NULL || capacity == 0)
    {
        return 0;
    }

    size_t count = 0;
    fields[count++] = sentence;

    for (char *cursor = sentence; *cursor != '\0'; ++cursor)
    {
        if (*cursor == ',')
        {
            *cursor = '\0';
            if (count >= capacity)
            {
                return count;
            }
            fields[count++] = cursor + 1;
        }
    }

    return count;
}

static void GPS_RecordChecksumError(void)
{
    portENTER_CRITICAL(&s_gps_status_mux);
    s_gps_status.checksum_errors++;
    portEXIT_CRITICAL(&s_gps_status_mux);
}

static void GPS_RecordMalformed(void)
{
    portENTER_CRITICAL(&s_gps_status_mux);
    s_gps_status.malformed_sentences++;
    portEXIT_CRITICAL(&s_gps_status_mux);
}

static void GPS_ProcessSentence(char *line)
{
    if (!GPS_ChecksumValid(line))
    {
        GPS_RecordChecksumError();
        return;
    }

    char *star = strchr(line, '*');
    if (star == NULL)
    {
        GPS_RecordMalformed();
        return;
    }
    *star = '\0';

    char *fields[20] = {0};
    size_t count = GPS_SplitFields(line, fields, 20);
    if (count < 2)
    {
        GPS_RecordMalformed();
        return;
    }

    /* GGA entrega calidad de fix, satelites y HDOP. */
    if (strcmp(fields[0], "$GPGGA") == 0 || strcmp(fields[0], "$GNGGA") == 0)
    {
        if (count < 9)
        {
            GPS_RecordMalformed();
            return;
        }

        char *end_fix = NULL;
        char *end_sat = NULL;
        char *end_hdop = NULL;
        long fix_quality = strtol(fields[6], &end_fix, 10);
        long satellites = strtol(fields[7], &end_sat, 10);
        double hdop = strtod(fields[8], &end_hdop);

        if (end_fix == fields[6] || end_sat == fields[7] || end_hdop == fields[8])
        {
            GPS_RecordMalformed();
            return;
        }

        portENTER_CRITICAL(&s_gps_status_mux);
        s_gps_status.gga_sentences++;
        s_gps_status.satellites = (uint8_t)((satellites < 0) ? 0 :
                                             (satellites > 255) ? 255 : satellites);
        s_gps_status.hdop_centi = (int32_t)lround(hdop * 100.0);
        /* GGA quality 0 significa sin fix; RMC sigue siendo la fuente primaria. */
        if (fix_quality == 0)
        {
            s_gps_status.has_fix = false;
        }
        portEXIT_CRITICAL(&s_gps_status_mux);
        return;
    }

    /* RMC contiene validez, posicion, velocidad sobre el suelo y rumbo. */
    if (strcmp(fields[0], "$GPRMC") != 0 && strcmp(fields[0], "$GNRMC") != 0)
    {
        return;
    }

    if (count < 10)
    {
        GPS_RecordMalformed();
        return;
    }

    bool fix = (fields[2][0] == 'A');
    double latitude = 0.0;
    double longitude = 0.0;
    double speed_knots = 0.0;
    double course = 0.0;

    if (fix)
    {
        if (!GPS_ParseCoordinate(fields[3], fields[4], true, &latitude) ||
            !GPS_ParseCoordinate(fields[5], fields[6], false, &longitude))
        {
            GPS_RecordMalformed();
            return;
        }
    }

    if (fields[7][0] != '\0')
    {
        speed_knots = strtod(fields[7], NULL);
    }
    if (fields[8][0] != '\0')
    {
        course = strtod(fields[8], NULL);
    }

    GPS_Status_t next;
    GPS_ServiceGetStatus(&next);
    next.rmc_sentences++;
    next.has_fix = fix;
    next.latitude_e7 = fix ? (int32_t)lround(latitude * 10000000.0) : 0;
    next.longitude_e7 = fix ? (int32_t)lround(longitude * 10000000.0) : 0;
    next.speed_centi_kmh = fix ? (int32_t)lround(speed_knots * 1.852 * 100.0) : 0;
    next.course_centi_deg = fix ? (int32_t)lround(course * 100.0) : 0;
    next.last_timestamp_us = esp_timer_get_time();
    snprintf(next.utc_time, sizeof(next.utc_time), "%s", fields[1]);
    snprintf(next.utc_date, sizeof(next.utc_date), "%s", fields[9]);
    GPS_StatusUpdate(&next);

    /*
     * La tarea que parsea UART2 solo deposita en una cola con timeout cero.
     * La impresion por UART0 se ejecuta en otra tarea para no retrasar el parser.
     */
    if (s_gps_tx_queue != NULL && xQueueSend(s_gps_tx_queue, &next, 0) != pdTRUE)
    {
        portENTER_CRITICAL(&s_gps_status_mux);
        s_gps_status.telemetry_dropped++;
        portEXIT_CRITICAL(&s_gps_status_mux);
    }
}

static void GPS_ConsumeByte(uint8_t byte)
{
    if (byte == '\n')
    {
        if (s_nmea_length > 0)
        {
            s_nmea_line[s_nmea_length] = '\0';
            while (s_nmea_length > 0 &&
                   (s_nmea_line[s_nmea_length - 1] == '\r' ||
                    s_nmea_line[s_nmea_length - 1] == '\n'))
            {
                s_nmea_line[--s_nmea_length] = '\0';
            }
            GPS_ProcessSentence(s_nmea_line);
        }
        s_nmea_length = 0;
        return;
    }

    if (byte == '\r')
    {
        return;
    }

    if (s_nmea_length == 0 && byte != '$')
    {
        return;
    }

    if (s_nmea_length >= (GPS_NMEA_LINE_SIZE - 1))
    {
        s_nmea_length = 0;
        GPS_RecordMalformed();
        return;
    }

    s_nmea_line[s_nmea_length++] = (char)byte;
}

static void GPS_TX_Task(void *pvParameters)
{
    (void)pvParameters;
    GPS_Status_t output;

    while (1)
    {
        if (xQueueReceive(s_gps_tx_queue, &output, portMAX_DELAY) == pdTRUE)
        {
            /* Formato versionado: GPS_DATA + 10 campos. IMU_DATA no cambia. */
            printf("GPS_DATA,%lld,%u,%ld,%ld,%ld,%ld,%u,%ld,%s,%s\n",
                   (long long)output.last_timestamp_us,
                   output.has_fix ? 1U : 0U,
                   (long)output.latitude_e7,
                   (long)output.longitude_e7,
                   (long)output.speed_centi_kmh,
                   (long)output.course_centi_deg,
                   (unsigned int)output.satellites,
                   (long)output.hdop_centi,
                   output.utc_time[0] ? output.utc_time : "-",
                   output.utc_date[0] ? output.utc_date : "-");
        }
    }
}

static void GPS_Task(void *pvParameters)
{
    (void)pvParameters;

    uint8_t rx_buffer[GPS_RX_CHUNK_SIZE];
    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(GPS_READ_PERIOD_MS);

    while (1)
    {
        /* Timeout cero: la tarea nunca espera datos dentro de uart_read_bytes. */
        int length = uart_read_bytes(GPS_UART_NUM, rx_buffer, sizeof(rx_buffer), 0);
        for (int i = 0; i < length; ++i)
        {
            GPS_ConsumeByte(rx_buffer[i]);
        }

        vTaskDelayUntil(&last_wake, period);
    }
}

esp_err_t GPS_ServiceStart(void)
{
    const uart_config_t config = {
        .baud_rate = GPS_UART_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT
    };

    esp_err_t error = uart_driver_install(
        GPS_UART_NUM,
        GPS_RX_BUFFER_SIZE,
        0,
        0,
        NULL,
        0
    );
    if (error != ESP_OK)
    {
        return error;
    }

    error = uart_param_config(GPS_UART_NUM, &config);
    if (error != ESP_OK)
    {
        uart_driver_delete(GPS_UART_NUM);
        return error;
    }

    error = uart_set_pin(
        GPS_UART_NUM,
        GPS_TX_GPIO,
        GPS_RX_GPIO,
        UART_PIN_NO_CHANGE,
        UART_PIN_NO_CHANGE
    );
    if (error != ESP_OK)
    {
        uart_driver_delete(GPS_UART_NUM);
        return error;
    }

    s_gps_tx_queue = xQueueCreate(GPS_TX_QUEUE_LENGTH, sizeof(GPS_Status_t));
    if (s_gps_tx_queue == NULL)
    {
        uart_driver_delete(GPS_UART_NUM);
        return ESP_ERR_NO_MEM;
    }

    TaskHandle_t tx_task_handle = NULL;
    BaseType_t tx_result = xTaskCreate(
        GPS_TX_Task,
        "GPS_TX_Task",
        GPS_TASK_STACK_SIZE,
        NULL,
        GPS_TASK_PRIORITY,
        &tx_task_handle
    );
    if (tx_result != pdPASS)
    {
        vQueueDelete(s_gps_tx_queue);
        s_gps_tx_queue = NULL;
        uart_driver_delete(GPS_UART_NUM);
        return ESP_ERR_NO_MEM;
    }

    BaseType_t rx_result = xTaskCreate(
        GPS_Task,
        "GPS_Task",
        GPS_TASK_STACK_SIZE,
        NULL,
        GPS_TASK_PRIORITY,
        NULL
    );
    if (rx_result != pdPASS)
    {
        vTaskDelete(tx_task_handle);
        vQueueDelete(s_gps_tx_queue);
        s_gps_tx_queue = NULL;
        uart_driver_delete(GPS_UART_NUM);
        return ESP_ERR_NO_MEM;
    }

    return ESP_OK;
}

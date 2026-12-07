#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <ctype.h>
#include <stdlib.h>
#include <string.h>

#include "app_config.h"
#include "uart_cli.h"
#include "imu_service.h"
#include "bma180.h"
#include "itg3205.h"
#include "gps_service.h"
#include "trip_button.h"

#include "driver/uart.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

typedef struct
{
    i2c_master_dev_handle_t bma180_handle;
    i2c_master_dev_handle_t itg3205_handle;
} CLI_Devices_t;

static CLI_Devices_t s_cli_devices;
static char s_command_line[CLI_LINE_BUFFER_SIZE];
static size_t s_command_length;
static bool s_line_overflow;

static void CLI_PrintHelp(void)
{
    printf("CLI,HELP,HELP | STATUS | GPS_STATUS | TRIP_START | TRIP_STOP | TRIP_STATUS | CONFIG | BMA_REG 0x20 | ITG_REG 0x16\n");
    printf("CLI,INFO,Escriba un comando y presione ENTER.\n");
}

static bool CLI_ParseRegister(const char *argument, uint8_t *register_address)
{
    if (argument == NULL || register_address == NULL)
    {
        return false;
    }

    char *end = NULL;
    unsigned long value = strtoul(argument, &end, 0);

    if (end == argument || *end != '\0' || value > 0xFF)
    {
        return false;
    }

    *register_address = (uint8_t)value;
    return true;
}

static void CLI_PrintStatus(void)
{
    IMU_Status_t status;
    IMU_ServiceGetStatus(&status);

    printf(
        "CLI,STATUS,attempted=%lu,ok=%lu,bma_errors=%lu,itg_errors=%lu,dropped=%lu,"
        "ax_mg=%ld,ay_mg=%ld,az_mg=%ld,gx_mdps=%ld,gy_mdps=%ld,gz_mdps=%ld\n",
        (unsigned long)status.samples_attempted,
        (unsigned long)status.samples_ok,
        (unsigned long)status.bma180_errors,
        (unsigned long)status.itg3205_errors,
        (unsigned long)status.telemetry_dropped,
        (long)status.ax_millig,
        (long)status.ay_millig,
        (long)status.az_millig,
        (long)status.gx_mdeg_s,
        (long)status.gy_mdeg_s,
        (long)status.gz_mdeg_s
    );
}

static void CLI_PrintGPSStatus(void)
{
    GPS_Status_t status;
    GPS_ServiceGetStatus(&status);

    printf("CLI,GPS_STATUS,fix=%u,lat_e7=%ld,lon_e7=%ld,speed_centi_kmh=%ld,"
           "course_centi_deg=%ld,satellites=%u,hdop_centi=%ld,rmc=%lu,gga=%lu,"
           "checksum_errors=%lu,malformed=%lu,tx_dropped=%lu\n",
           status.has_fix ? 1U : 0U,
           (long)status.latitude_e7,
           (long)status.longitude_e7,
           (long)status.speed_centi_kmh,
           (long)status.course_centi_deg,
           (unsigned int)status.satellites,
           (long)status.hdop_centi,
           (unsigned long)status.rmc_sentences,
           (unsigned long)status.gga_sentences,
           (unsigned long)status.checksum_errors,
           (unsigned long)status.malformed_sentences,
           (unsigned long)status.telemetry_dropped);
}

static void CLI_PrintConfig(void)
{
    printf(
        "CLI,CONFIG,CPU_clock_reported_in_boot=see_startup,"
        "tick_hz=%d,sample_hz=%d,period_ms=%d\n",
        configTICK_RATE_HZ,
        1000 / SAMPLE_PERIOD_MS,
        SAMPLE_PERIOD_MS
    );
    printf(
        "CLI,CONFIG,I2C=sda:%d_scl:%d_speed:%d,address_BMA:0x%02X,address_ITG:0x%02X\n",
        I2C_SDA_GPIO,
        I2C_SCL_GPIO,
        I2C_BUS_FREQUENCY_HZ,
        BMA180_I2C_ADDRESS,
        ITG3205_I2C_ADDRESS
    );
    printf(
        "CLI,CONFIG,BMA180=bandwidth:%dHz_range:+/-%dg,ITG3205=filter:%dHz_range:+/-%d_dps\n",
        BMA180_BANDWIDTH_HZ,
        BMA180_RANGE_G,
        ITG3205_FILTER_HZ,
        ITG3205_RANGE_DPS
    );
    printf(
        "CLI,CONFIG,UART0=baud:%d,IMU_DATA_unchanged\n",
        TELEMETRY_BAUD_RATE
    );
    printf(
        "CLI,CONFIG,UART2_GNSS=baud:%d,RX_GPIO:%d,TX_GPIO:%d,read_period_ms:%d\n",
        GPS_UART_BAUD_RATE, GPS_RX_GPIO, GPS_TX_GPIO, GPS_READ_PERIOD_MS
    );
    printf(
        "CLI,CONFIG,TRIP_BUTTON=GPIO:%d,active_low:1,pullup:internal,poll_ms:%d,debounce_ms:%d\n",
        TRIP_BUTTON_GPIO, TRIP_BUTTON_POLL_MS, TRIP_BUTTON_DEBOUNCE_MS
    );
    printf(
        "CLI,AXES,X_left_positive,Y_rear_positive,Z_up_positive,components_up\n"
    );
}

static void CLI_Execute(char *line)
{
    char command_copy[CLI_LINE_BUFFER_SIZE];

    strncpy(command_copy, line, sizeof(command_copy) - 1);
    command_copy[sizeof(command_copy) - 1] = '\0';

    for (char *p = command_copy; *p != '\0'; ++p)
    {
        *p = (char)toupper((unsigned char)*p);
    }

    char *command = strtok(command_copy, " \t");
    char *argument = strtok(NULL, " \t");

    if (command == NULL)
    {
        return;
    }

    if (strcmp(command, "HELP") == 0)
    {
        CLI_PrintHelp();
        return;
    }

    if (strcmp(command, "PING") == 0)
    {
        printf("CLI,PONG\n");
        return;
    }

    if (strcmp(command, "STATUS") == 0)
    {
        CLI_PrintStatus();
        return;
    }

    if (strcmp(command, "CONFIG") == 0)
    {
        CLI_PrintConfig();
        return;
    }

    if (strcmp(command, "GPS_STATUS") == 0)
    {
        CLI_PrintGPSStatus();
        return;
    }

    if (strcmp(command, "TRIP_START") == 0)
    {
        TripButton_SetActive(true, "APP");
        return;
    }

    if (strcmp(command, "TRIP_STOP") == 0)
    {
        TripButton_SetActive(false, "APP");
        return;
    }

    if (strcmp(command, "TRIP_STATUS") == 0)
    {
        printf("TRIP_BUTTON,STATE,%s\n", TripButton_IsActive() ? "ACTIVE" : "IDLE");
        return;
    }

    if (strcmp(command, "BMA_REG") == 0)
    {
        uint8_t register_address = 0;
        uint8_t value = 0;

        if (!CLI_ParseRegister(argument, &register_address))
        {
            printf("CLI,ERROR,BMA_REG requiere una direccion, ejemplo BMA_REG 0x20\n");
            return;
        }

        esp_err_t error = BMA180_ReadRegister(
            s_cli_devices.bma180_handle,
            register_address,
            &value
        );

        if (error == ESP_OK)
        {
            printf("CLI,BMA_REG,0x%02X,0x%02X\n", register_address, value);
        }
        else
        {
            printf("CLI,ERROR,BMA_REG,%s\n", esp_err_to_name(error));
        }
        return;
    }

    if (strcmp(command, "ITG_REG") == 0)
    {
        uint8_t register_address = 0;
        uint8_t value = 0;

        if (!CLI_ParseRegister(argument, &register_address))
        {
            printf("CLI,ERROR,ITG_REG requiere una direccion, ejemplo ITG_REG 0x16\n");
            return;
        }

        esp_err_t error = ITG3205_ReadRegister(
            s_cli_devices.itg3205_handle,
            register_address,
            &value
        );

        if (error == ESP_OK)
        {
            printf("CLI,ITG_REG,0x%02X,0x%02X\n", register_address, value);
        }
        else
        {
            printf("CLI,ERROR,ITG_REG,%s\n", esp_err_to_name(error));
        }
        return;
    }

    printf("CLI,ERROR,Comando desconocido. Escriba HELP.\n");
}

static void CLI_HandleByte(uint8_t byte)
{
    if (byte == '\r' || byte == '\n')
    {
        if (s_line_overflow)
        {
            printf("CLI,ERROR,Comando demasiado largo. Maximo %d caracteres.\n",
                   CLI_LINE_BUFFER_SIZE - 1);
        }
        else if (s_command_length > 0)
        {
            s_command_line[s_command_length] = '\0';
            CLI_Execute(s_command_line);
        }

        s_command_length = 0;
        s_line_overflow = false;
        return;
    }

    if (byte == 0x08 || byte == 0x7F)
    {
        if (s_command_length > 0 && !s_line_overflow)
        {
            s_command_length--;
        }
        return;
    }

    if (byte < 0x20 || byte > 0x7E)
    {
        return;
    }

    if (s_command_length < (CLI_LINE_BUFFER_SIZE - 1) && !s_line_overflow)
    {
        s_command_line[s_command_length++] = (char)byte;
    }
    else
    {
        s_line_overflow = true;
    }
}

static void CLI_Task(void *pvParameters)
{
    (void)pvParameters;

    uint8_t rx_buffer[32];
    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t period_ticks = pdMS_TO_TICKS(CLI_TASK_PERIOD_MS);

    CLI_PrintHelp();

    while (1)
    {
        /*
         * Lectura UART no bloqueante: timeout = 0 ticks.
         * La tarea consulta RX y, si no hay bytes, vuelve al planificador.
         */
        int length = uart_read_bytes(
            TELEMETRY_UART_NUM,
            rx_buffer,
            sizeof(rx_buffer),
            0
        );

        for (int i = 0; i < length; ++i)
        {
            CLI_HandleByte(rx_buffer[i]);
        }

        vTaskDelayUntil(&last_wake, period_ticks);
    }
}

esp_err_t UART_CLI_Init(
    i2c_master_dev_handle_t bma180_handle,
    i2c_master_dev_handle_t itg3205_handle
)
{
    if (bma180_handle == NULL || itg3205_handle == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }

    s_cli_devices.bma180_handle = bma180_handle;
    s_cli_devices.itg3205_handle = itg3205_handle;

    const uart_config_t uart_config = {
        .baud_rate = TELEMETRY_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT
    };

    esp_err_t error = uart_driver_install(
        TELEMETRY_UART_NUM,
        CLI_RX_BUFFER_SIZE,
        1024,
        0,
        NULL,
        0
    );

    /*
     * ESP-IDF puede tener UART0 instalado previamente para la consola.
     * ESP_ERR_INVALID_STATE indica que ya existe un driver; se reutiliza.
     */
    if (error != ESP_OK && error != ESP_ERR_INVALID_STATE)
    {
        return error;
    }

    error = uart_param_config(TELEMETRY_UART_NUM, &uart_config);
    if (error != ESP_OK)
    {
        return error;
    }

    BaseType_t result = xTaskCreate(
        CLI_Task,
        "CLI_Task",
        CLI_TASK_STACK_SIZE,
        NULL,
        CLI_TASK_PRIORITY,
        NULL
    );

    return (result == pdPASS) ? ESP_OK : ESP_ERR_NO_MEM;
}

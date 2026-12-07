#include <stdio.h>
#include <stdint.h>

#include "app_config.h"
#include "i2c_bus.h"
#include "bma180.h"
#include "itg3205.h"
#include "imu_service.h"
#include "uart_cli.h"
#include "gps_service.h"
#include "trip_button.h"

#include "esp_err.h"
#include "esp_private/esp_clk.h"
#include "freertos/FreeRTOS.h"

static i2c_master_bus_handle_t s_i2c_bus;
static i2c_master_dev_handle_t s_bma180_handle;
static i2c_master_dev_handle_t s_itg3205_handle;

static void Print_System_Configuration(void)
{
    printf("\n========== VEHICLE TELEMETRY =========\n");
    printf("CPU clock real: %lu Hz (%lu MHz)\n",
           (unsigned long)esp_clk_cpu_freq(),
           (unsigned long)(esp_clk_cpu_freq() / 1000000UL));
    printf("FreeRTOS tick: %d Hz (1 tick = %d ms)\n",
           configTICK_RATE_HZ,
           1000 / configTICK_RATE_HZ);

    printf("I2C0: SDA=GPIO%d, SCL=GPIO%d, bus=100 kHz\n",
           I2C_SDA_GPIO, I2C_SCL_GPIO);
    printf("BMA180: address=0x%02X, BW=%d Hz, range=+/- %d g\n",
           BMA180_I2C_ADDRESS, BMA180_BANDWIDTH_HZ, BMA180_RANGE_G);
    printf("ITG3205: address=0x%02X, output=%d Hz, filter=%d Hz, range=+/- %d dps\n",
           ITG3205_I2C_ADDRESS, ITG3205_OUTPUT_RATE_HZ,
           ITG3205_FILTER_HZ, ITG3205_RANGE_DPS);

    printf("UART%d: %d baud, CLI + telemetria IMU_DATA\n",
           (int)TELEMETRY_UART_NUM, TELEMETRY_BAUD_RATE);
    printf("UART%d: NEO-6M, %d baud, RX=GPIO%d, TX=GPIO%d\n",
           (int)GPS_UART_NUM, GPS_UART_BAUD_RATE, GPS_RX_GPIO, GPS_TX_GPIO);
    printf("Muestreo IMU: %d Hz, periodo=%d ms\n",
           1000 / SAMPLE_PERIOD_MS, SAMPLE_PERIOD_MS);
    printf("Pulsador recorrido: GPIO%d, activo LOW, pull-up interno, debounce=%d ms\n",
           TRIP_BUTTON_GPIO, TRIP_BUTTON_DEBOUNCE_MS);

    printf("Ejes: X izquierda, Y atras, Z arriba; componentes hacia arriba\n");
    printf("Calibraciones y formato IMU_DATA: conservados\n");
    printf("=======================================\n\n");
}

static esp_err_t Initialize_I2C(void)
{
    return I2C_Init(&s_i2c_bus);
}

static esp_err_t Initialize_BMA180(void)
{
    esp_err_t error = BMA180_Init(s_i2c_bus, &s_bma180_handle);
    if (error != ESP_OK)
    {
        return error;
    }

    error = BMA180_SetBandwidth(
        s_bma180_handle,
        BMA180_BANDWIDTH_CODE
    );
    if (error != ESP_OK)
    {
        return error;
    }

    uint8_t bw_tcs = 0;
    uint8_t offset_lsb1 = 0;

    error = BMA180_ReadRegister(s_bma180_handle, 0x20, &bw_tcs);
    if (error != ESP_OK)
    {
        return error;
    }

    error = BMA180_ReadRegister(s_bma180_handle, 0x35, &offset_lsb1);
    if (error != ESP_OK)
    {
        return error;
    }

    uint8_t bandwidth_code = (bw_tcs >> 4) & 0x0F;
    uint8_t range_code = (offset_lsb1 >> 1) & 0x07;

    printf("BMA180 verify: BW_TCS=0x%02X, BW code=%u; OFFSET_LSB1=0x%02X, range code=%u\n",
           bw_tcs, bandwidth_code, offset_lsb1, range_code);

    if (bandwidth_code != BMA180_BANDWIDTH_CODE ||
        range_code != BMA180_RANGE_CODE)
    {
        return ESP_ERR_INVALID_RESPONSE;
    }

    return ESP_OK;
}

static esp_err_t Initialize_ITG3205(void)
{
    return ITG3205_Init(s_i2c_bus, &s_itg3205_handle);
}

static esp_err_t Initialize_UART_CLI(void)
{
    return UART_CLI_Init(s_bma180_handle, s_itg3205_handle);
}

static esp_err_t Initialize_GPS(void)
{
    return GPS_ServiceStart();
}

static esp_err_t Initialize_TripButton(void)
{
    return TripButton_ServiceStart();
}

void app_main(void)
{
    printf("\nVEHICLE TELEMETRY - inicializacion\n");

    esp_err_t error = Initialize_I2C();
    if (error != ESP_OK)
    {
        printf("INIT_ERROR,I2C,%s\n", esp_err_to_name(error));
        return;
    }
    printf("INIT_OK,I2C\n");

    error = Initialize_BMA180();
    if (error != ESP_OK)
    {
        printf("INIT_ERROR,BMA180,%s\n", esp_err_to_name(error));
        return;
    }
    printf("INIT_OK,BMA180\n");

    error = Initialize_ITG3205();
    if (error != ESP_OK)
    {
        printf("INIT_ERROR,ITG3205,%s\n", esp_err_to_name(error));
        return;
    }
    printf("INIT_OK,ITG3205\n");

    Print_System_Configuration();

    /*
     * Se conserva el encabezado serial exacto para compatibilidad
     * con los scripts/loggers existentes.
     */
    printf(
        "IMU_DATA,muestra,timestamp_us,"
        "ax_raw,ay_raw,az_raw,"
        "ax_millig,ay_millig,az_millig,"
        "gx_raw,gy_raw,gz_raw,"
        "gx_mdeg_s,gy_mdeg_s,gz_mdeg_s\n"
    );

    error = Initialize_TripButton();
    if (error == ESP_OK)
    {
        printf("INIT_OK,TRIP_BUTTON_GPIO%d\n", TRIP_BUTTON_GPIO);
    }
    else
    {
        /* La app aun puede controlar el recorrido desde la interfaz si falla el pulsador. */
        printf("INIT_WARN,TRIP_BUTTON,%s\n", esp_err_to_name(error));
    }

    error = Initialize_UART_CLI();
    if (error != ESP_OK)
    {
        printf("INIT_ERROR,UART_CLI,%s\n", esp_err_to_name(error));
        return;
    }
    printf("INIT_OK,UART_CLI\n");

    error = Initialize_GPS();
    if (error == ESP_OK)
    {
        printf("INIT_OK,GPS_UART2\n");
    }
    else
    {
        /* El GPS es complementario: una falla GNSS no debe detener la IMU. */
        printf("INIT_WARN,GPS_UART2,%s\n", esp_err_to_name(error));
    }

    error = IMU_ServiceStart(s_bma180_handle, s_itg3205_handle);
    if (error != ESP_OK)
    {
        printf("INIT_ERROR,IMU_SERVICE,%s\n", esp_err_to_name(error));
        return;
    }
    printf("INIT_OK,IMU_SERVICE\n");
}

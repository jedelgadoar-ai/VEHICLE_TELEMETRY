
#include <stdint.h>

#include "itg3205.h"
#include "app_config.h"


// =============================================
// REGISTROS DEL ITG-3205
// =============================================


#define ITG3205_WHO_AM_I         0x00
#define ITG3205_SMPLRT_DIV       0x15
#define ITG3205_DLPF_FS          0x16
#define ITG3205_GYRO_XOUT_H      0x1D
#define ITG3205_PWR_MGM          0x3E

// =============================================
// CONFIGURACION DEL SENSOR
// =============================================

#define ITG3205_SAMPLE_DIVIDER   9

#define ITG3205_FILTER_CONFIG    0x1C
#define ITG3205_CLOCK_CONFIG     0x01

// =============================================
// LECTURA DE REGISTROS
// =============================================

esp_err_t ITG3205_ReadRegister(
    i2c_master_dev_handle_t device_handle,
    uint8_t register_address,
    uint8_t *value
)
{
    if (device_handle == NULL || value == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }

    return i2c_master_transmit_receive(
        device_handle,
        &register_address,
        1,
        value,
        1,
        100
    );
}

// =============================================
// ESCRITURA DE REGISTROS
// =============================================

esp_err_t ITG3205_WriteRegister(
    i2c_master_dev_handle_t device_handle,
    uint8_t register_address,
    uint8_t value
)
{
    if (device_handle == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t buffer[2] =
    {
        register_address,
        value
    };

    return i2c_master_transmit(
        device_handle,
        buffer,
        sizeof(buffer),
        100
    );
}

// =============================================
// INICIALIZACION DEL ITG-3205
// =============================================

esp_err_t ITG3205_Init(
    i2c_master_bus_handle_t bus_handle,
    i2c_master_dev_handle_t *device_handle
)
{
    if (bus_handle == NULL || device_handle == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }

    i2c_device_config_t config =
    {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = ITG3205_I2C_ADDRESS,
        .scl_speed_hz = I2C_BUS_FREQUENCY_HZ
    };

    esp_err_t resultado = i2c_master_bus_add_device(
        bus_handle,
        &config,
        device_handle
    );

    if (resultado != ESP_OK)
    {
        return resultado;
    }

    // =============================================
    // VERIFICAR IDENTIDAD DEL GIROSCOPIO
    // =============================================

    uint8_t identificacion = 0;

    resultado = ITG3205_ReadRegister(
        *device_handle,
        ITG3205_WHO_AM_I,
        &identificacion
    );

    if (resultado != ESP_OK)
    {
        goto error;
    }

    if (identificacion != ITG3205_I2C_ADDRESS)
    {
        resultado = ESP_ERR_INVALID_RESPONSE;
        goto error;
    }

    // =============================================
    // CONFIGURAR RANGO Y FILTRO DIGITAL
    // =============================================
    //
    // FS_SEL = 3: +/-2000 grados/s
    // DLPF_CFG = 4: filtro de 20 Hz
    //
    // 0x1C = 00011100
    //

    resultado = ITG3205_WriteRegister(
        *device_handle,
        ITG3205_DLPF_FS,
        ITG3205_FILTER_CONFIG
    );

    if (resultado != ESP_OK)
    {
        goto error;
    }

    // =============================================
    // CONFIGURAR FRECUENCIA DE SALIDA
    // =============================================
    //
    // Frecuencia interna = 1000 Hz
    // Divisor = 9
    //
    // 1000 / (9 + 1) = 100 Hz
    //

    resultado = ITG3205_WriteRegister(
        *device_handle,
        ITG3205_SMPLRT_DIV,
        ITG3205_SAMPLE_DIVIDER
    );

    if (resultado != ESP_OK)
    {
        goto error;
    }

    // =============================================
    // SELECCIONAR RELOJ INTERNO
    // =============================================

    resultado = ITG3205_WriteRegister(
        *device_handle,
        ITG3205_PWR_MGM,
        ITG3205_CLOCK_CONFIG
    );

    if (resultado != ESP_OK)
    {
        goto error;
    }

    /* La estabilizacion de sensores se gestiona de forma no bloqueante
     * durante SAMPLE_STARTUP_SETTLE_MS en IMU_Task.
     */
    return ESP_OK;

error:

    i2c_master_bus_rm_device(*device_handle);
    *device_handle = NULL;

    return resultado;
}

// =============================================
// DECODIFICACION DE EJES
// =============================================

static int16_t ITG3205_DecodeAxis(
    uint8_t high_byte,
    uint8_t low_byte
)
{
    uint16_t combined =
        ((uint16_t)high_byte << 8) | low_byte;

    return (int16_t)combined;
}

// =============================================
// LECTURA DE LOS TRES EJES
// =============================================

esp_err_t ITG3205_ReadRaw(
    i2c_master_dev_handle_t device_handle,
    ITG3205_Data_t *data
)
{
    if (device_handle == NULL || data == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t register_address = ITG3205_GYRO_XOUT_H;
    uint8_t buffer[6] = {0};

    esp_err_t resultado = i2c_master_transmit_receive(
        device_handle,
        &register_address,
        1,
        buffer,
        sizeof(buffer),
        100
    );

    if (resultado != ESP_OK)
    {
        return resultado;
    }

    data->x = ITG3205_DecodeAxis(buffer[0], buffer[1]);
    data->y = ITG3205_DecodeAxis(buffer[2], buffer[3]);
    data->z = ITG3205_DecodeAxis(buffer[4], buffer[5]);

    return ESP_OK;
}

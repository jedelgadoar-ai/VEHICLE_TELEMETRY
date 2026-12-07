
#include <stdint.h>

#include "bma180.h"
#include "app_config.h"

#define BMA180_ACC_X_LSB     0x02

#define BMA180_CTRL_REG0     0x0D
#define BMA180_BW_TCS        0x20

#define BMA180_EE_W_MASK     0x10
#define BMA180_BW_MASK       0xF0
#define BMA180_TCS_MASK      0x0F

// =============================================
// INICIALIZACION
// =============================================

esp_err_t BMA180_Init(
    i2c_master_bus_handle_t bus_handle,
    i2c_master_dev_handle_t *device_handle
)
{
    if (bus_handle == NULL || device_handle == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }

    i2c_device_config_t config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = BMA180_I2C_ADDRESS,
        .scl_speed_hz = I2C_BUS_FREQUENCY_HZ
    };

    return i2c_master_bus_add_device(
        bus_handle,
        &config,
        device_handle
    );
}

// =============================================
// LECTURA DE REGISTROS
// =============================================

esp_err_t BMA180_ReadRegister(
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

esp_err_t BMA180_WriteRegister(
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
// CONFIGURACION DEL ANCHO DE BANDA
// =============================================

esp_err_t BMA180_SetBandwidth(
    i2c_master_dev_handle_t device_handle,
    uint8_t bandwidth_code
)
{
    if (device_handle == NULL || bandwidth_code > 7)
    {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t ctrl_reg0 = 0;
    uint8_t bw_tcs = 0;

    // Guardar configuracion original de CTRL_REG0
    esp_err_t resultado = BMA180_ReadRegister(
        device_handle,
        BMA180_CTRL_REG0,
        &ctrl_reg0
    );

    if (resultado != ESP_OK)
    {
        return resultado;
    }

    // Leer BW_TCS para conservar los bits TCS
    resultado = BMA180_ReadRegister(
        device_handle,
        BMA180_BW_TCS,
        &bw_tcs
    );

    if (resultado != ESP_OK)
    {
        return resultado;
    }

    // Habilitar EE_W sin alterar los demas bits
    resultado = BMA180_WriteRegister(
        device_handle,
        BMA180_CTRL_REG0,
        ctrl_reg0 | BMA180_EE_W_MASK
    );

    if (resultado != ESP_OK)
    {
        return resultado;
    }

    // Sustituir solamente los cuatro bits de BW
    uint8_t nuevo_bw_tcs =
        (uint8_t)(
            (bw_tcs & BMA180_TCS_MASK) |
            ((bandwidth_code << 4) & BMA180_BW_MASK)
        );

    resultado = BMA180_WriteRegister(
        device_handle,
        BMA180_BW_TCS,
        nuevo_bw_tcs
    );

    // Restaurar CTRL_REG0 original, deshabilitando EE_W
    esp_err_t resultado_restauracion =
        BMA180_WriteRegister(
            device_handle,
            BMA180_CTRL_REG0,
            ctrl_reg0
        );

    if (resultado != ESP_OK)
    {
        return resultado;
    }

    if (resultado_restauracion != ESP_OK)
    {
        return resultado_restauracion;
    }

    // Verificar la configuracion escrita
    uint8_t verificacion = 0;

    resultado = BMA180_ReadRegister(
        device_handle,
        BMA180_BW_TCS,
        &verificacion
    );

    if (resultado != ESP_OK)
    {
        return resultado;
    }

    if (verificacion != nuevo_bw_tcs)
    {
        return ESP_ERR_INVALID_RESPONSE;
    }

    return ESP_OK;
}

// =============================================
// DECODIFICACION DE EJES
// =============================================

static int16_t BMA180_DecodeAxis(
    uint8_t lsb,
    uint8_t msb
)
{
    uint16_t combined =
        ((uint16_t)msb << 8) | lsb;

    uint16_t value14 =
        (combined >> 2) & 0x3FFF;

    int32_t signed_value;

    if (value14 & 0x2000)
    {
        signed_value = (int32_t)value14 - 0x4000;
    }
    else
    {
        signed_value = (int32_t)value14;
    }

    return (int16_t)signed_value;
}

// =============================================
// LECTURA DE LOS TRES EJES
// =============================================

esp_err_t BMA180_ReadRaw(
    i2c_master_dev_handle_t device_handle,
    BMA180_Data_t *data
)
{
    if (device_handle == NULL || data == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t register_address = BMA180_ACC_X_LSB;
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

    data->x = BMA180_DecodeAxis(buffer[0], buffer[1]);
    data->y = BMA180_DecodeAxis(buffer[2], buffer[3]);
    data->z = BMA180_DecodeAxis(buffer[4], buffer[5]);

    return ESP_OK;
}

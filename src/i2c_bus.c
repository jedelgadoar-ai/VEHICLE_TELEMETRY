#include <stdio.h>
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#include "i2c_bus.h"
#include "app_config.h"
#include "driver/gpio.h"

esp_err_t I2C_Init(i2c_master_bus_handle_t *bus_handle)
{
    i2c_master_bus_config_t config = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = (gpio_num_t)I2C_SDA_GPIO,
        .scl_io_num = (gpio_num_t)I2C_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true
    };

    return i2c_new_master_bus(&config, bus_handle);
}

void I2C_Scan(i2c_master_bus_handle_t bus_handle)
{
    int encontrados = 0;

    printf("\n========== ESCANER I2C ==========\n");

    for (uint8_t direccion = 0x08;
         direccion <= 0x77;
         direccion++)
    {
        esp_err_t resultado =
            i2c_master_probe(bus_handle, direccion, 50);

        if (resultado == ESP_OK)
        {
            printf("Dispositivo encontrado: 0x%02X\n",
                   direccion);

            encontrados++;
        }
        else if (resultado == ESP_ERR_TIMEOUT)
        {
            printf("Timeout en direccion 0x%02X\n",
                   direccion);
        }
    }

    printf("\nTotal de dispositivos: %d\n", encontrados);
    printf("================================\n");
}

esp_err_t I2C_ReadRegisters(
    i2c_master_bus_handle_t bus_handle,
    uint8_t device_address,
    uint8_t first_register,
    uint8_t *data,
    size_t length
)
{
    if (bus_handle == NULL || data == NULL || length == 0)
    {
        return ESP_ERR_INVALID_ARG;
    }

    i2c_device_config_t device_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = device_address,
        .scl_speed_hz = I2C_BUS_FREQUENCY_HZ
    };

    i2c_master_dev_handle_t device_handle = NULL;

    esp_err_t resultado = i2c_master_bus_add_device(
        bus_handle,
        &device_config,
        &device_handle
    );

    if (resultado != ESP_OK)
    {
        return resultado;
    }

    resultado = i2c_master_transmit_receive(
        device_handle,
        &first_register,
        1,
        data,
        length,
        100
    );

    esp_err_t resultado_cierre =
        i2c_master_bus_rm_device(device_handle);

    if (resultado != ESP_OK)
    {
        return resultado;
    }

    return resultado_cierre;
}
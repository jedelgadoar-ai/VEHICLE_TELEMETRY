#ifndef I2C_BUS_H
#define I2C_BUS_H

#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "driver/i2c_master.h"

esp_err_t I2C_Init(i2c_master_bus_handle_t *bus_handle);

void I2C_Scan(i2c_master_bus_handle_t bus_handle);

esp_err_t I2C_ReadRegisters(
    i2c_master_bus_handle_t bus_handle,
    uint8_t device_address,
    uint8_t first_register,
    uint8_t *data,
    size_t length
);

#endif
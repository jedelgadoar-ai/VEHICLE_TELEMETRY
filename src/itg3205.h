
#ifndef ITG3205_H
#define ITG3205_H

#include <stdint.h>

#include "esp_err.h"
#include "driver/i2c_master.h"

typedef struct
{
    int16_t x;
    int16_t y;
    int16_t z;

} ITG3205_Data_t;

esp_err_t ITG3205_Init(
    i2c_master_bus_handle_t bus_handle,
    i2c_master_dev_handle_t *device_handle
);

esp_err_t ITG3205_ReadRegister(
    i2c_master_dev_handle_t device_handle,
    uint8_t register_address,
    uint8_t *value
);

esp_err_t ITG3205_WriteRegister(
    i2c_master_dev_handle_t device_handle,
    uint8_t register_address,
    uint8_t value
);

esp_err_t ITG3205_ReadRaw(
    i2c_master_dev_handle_t device_handle,
    ITG3205_Data_t *data
);

#endif

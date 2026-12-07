
#ifndef BMA180_H
#define BMA180_H

#include <stdint.h>

#include "esp_err.h"
#include "driver/i2c_master.h"

typedef struct
{
    int16_t x;
    int16_t y;
    int16_t z;

} BMA180_Data_t;

esp_err_t BMA180_Init(
    i2c_master_bus_handle_t bus_handle,
    i2c_master_dev_handle_t *device_handle
);

esp_err_t BMA180_ReadRegister(
    i2c_master_dev_handle_t device_handle,
    uint8_t register_address,
    uint8_t *value
);

esp_err_t BMA180_WriteRegister(
    i2c_master_dev_handle_t device_handle,
    uint8_t register_address,
    uint8_t value
);

esp_err_t BMA180_SetBandwidth(
    i2c_master_dev_handle_t device_handle,
    uint8_t bandwidth_code
);

esp_err_t BMA180_ReadRaw(
    i2c_master_dev_handle_t device_handle,
    BMA180_Data_t *data
);

#endif

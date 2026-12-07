#ifndef UART_CLI_H
#define UART_CLI_H

#include "esp_err.h"
#include "driver/i2c_master.h"

esp_err_t UART_CLI_Init(
    i2c_master_dev_handle_t bma180_handle,
    i2c_master_dev_handle_t itg3205_handle
);

#endif

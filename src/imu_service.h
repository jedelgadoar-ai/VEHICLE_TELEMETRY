#ifndef IMU_SERVICE_H
#define IMU_SERVICE_H

#include <stdint.h>
#include "esp_err.h"
#include "driver/i2c_master.h"

typedef struct
{
    uint32_t samples_attempted;
    uint32_t samples_ok;
    uint32_t bma180_errors;
    uint32_t itg3205_errors;
    uint32_t telemetry_dropped;

    int32_t ax_millig;
    int32_t ay_millig;
    int32_t az_millig;

    int32_t gx_mdeg_s;
    int32_t gy_mdeg_s;
    int32_t gz_mdeg_s;

    int64_t last_timestamp_us;
} IMU_Status_t;

esp_err_t IMU_ServiceStart(
    i2c_master_dev_handle_t bma180_handle,
    i2c_master_dev_handle_t itg3205_handle
);

void IMU_ServiceGetStatus(IMU_Status_t *status);

#endif

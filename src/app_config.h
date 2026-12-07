#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include "driver/uart.h"

/*
 * Configuracion central del VEHICLE TELEMETRY.
 * Los valores de adquisicion y calibracion se conservaron de la version
 * entregada por el usuario el 04-12-2026.
 */

/* Muestreo IMU: 100 Hz -> periodo de 10 ms. */
#define SAMPLE_PERIOD_MS             10
#define SAMPLE_STARTUP_SETTLE_MS     100

/* FreeRTOS: sdkconfig.defaults fija una resolucion de tick de 1 ms. */
#define FREERTOS_TICK_HZ             1000

/* BMA180: se conserva BW code 2 = 40 Hz y rango verificado +/-2 g. */
#define BMA180_BANDWIDTH_CODE        2
#define BMA180_BANDWIDTH_HZ          40
#define BMA180_RANGE_CODE            2
#define BMA180_RANGE_G               2

/* ITG3205: se conservan 100 Hz, filtro de 20 Hz y +/-2000 grados/s. */
#define ITG3205_OUTPUT_RATE_HZ       100
#define ITG3205_FILTER_HZ            20
#define ITG3205_RANGE_DPS            2000
#define ITG3205_SENSITIVITY          14.375f

/* Bus I2C existente. */
#define I2C_SDA_GPIO                 21
#define I2C_SCL_GPIO                 22
#define I2C_BUS_FREQUENCY_HZ         100000
#define BMA180_I2C_ADDRESS           0x40
#define ITG3205_I2C_ADDRESS          0x68

/* UART0: consola USB-serie del ESP32 DevKit. */
#define TELEMETRY_UART_NUM           UART_NUM_0
#define TELEMETRY_BAUD_RATE          115200

/* GNSS NEO-6M-0-001: UART2 independiente de la consola USB. */
#define GPS_UART_NUM                 UART_NUM_2
#define GPS_UART_BAUD_RATE           9600
#define GPS_RX_GPIO                  16  /* ESP32 RX2 <- TX del GPS */
#define GPS_TX_GPIO                  17  /* ESP32 TX2 -> RX del GPS (opcional) */
#define GPS_READ_PERIOD_MS           10
#define GPS_RX_BUFFER_SIZE           1024
#define GPS_TASK_STACK_SIZE          4096
#define GPS_TASK_PRIORITY            3
#define CLI_TASK_PERIOD_MS           5
#define CLI_RX_BUFFER_SIZE           512
#define CLI_LINE_BUFFER_SIZE         96

/* Pulsador fisico de inicio/final de recorrido. */
#define TRIP_BUTTON_GPIO              27
#define TRIP_BUTTON_POLL_MS           5
#define TRIP_BUTTON_DEBOUNCE_MS       40
#define TRIP_BUTTON_TASK_STACK_SIZE   2048
#define TRIP_BUTTON_TASK_PRIORITY     4

/* Prioridades y memoria de tareas. */
#define IMU_TASK_STACK_SIZE          4096
#define IMU_TASK_PRIORITY            5
#define CLI_TASK_STACK_SIZE          3072
#define CLI_TASK_PRIORITY            4
#define TELEMETRY_TX_TASK_STACK_SIZE 3072
#define TELEMETRY_TX_TASK_PRIORITY   4
#define IMU_TELEMETRY_QUEUE_LENGTH   32

/* Calibracion original del acelerometro BMA180: NO MODIFICADA. */
#define BMA180_OFFSET_X              3
#define BMA180_OFFSET_Y             -49
#define BMA180_OFFSET_Z             107

#define BMA180_SENSITIVITY_X         4069
#define BMA180_SENSITIVITY_Y         4118
#define BMA180_SENSITIVITY_Z         4054

/* Calibracion original del giroscopio ITG3205: NO MODIFICADA. */
#define ITG3205_OFFSET_X            -32.10f
#define ITG3205_OFFSET_Y            -58.35f
#define ITG3205_OFFSET_Z              0.94f

/*
 * Orientacion fisica documentada:
 * - Cara de componentes hacia arriba.
 * - X positivo: izquierda del vehiculo.
 * - Y positivo: parte trasera del vehiculo.
 * - Z positivo: arriba.
 */

#endif

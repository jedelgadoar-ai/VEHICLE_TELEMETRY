# Registro de cambios — VEHICLE TELEMETRY

## Revisión académica 1

### Conservado
- BMA180: 40 Hz (BW code 2), ±2 g.
- ITG3205: 100 Hz, filtro 20 Hz, ±2000 °/s.
- Sample period: 10 ms / 100 Hz.
- I2C0 GPIO21/GPIO22 a 100 kHz.
- Direcciones 0x40 y 0x68.
- Todas las calibraciones del acelerómetro y giroscopio.
- UART 115200.
- Formato de línea IMU_DATA exacto.

### Reorganizado
- Parámetros en `app_config.h`.
- Adquisición y calibración en `imu_service.c/.h`.
- CLI en `uart_cli.c/.h`.
- `main.c` contiene solo la secuencia de inicialización y arranque.

### Cambios funcionales
- Se fija FreeRTOS tick a 1000 Hz (1 ms).
- Se elimina el vTaskDelay de ITG3205_Init.
- Se elimina el vTaskDelay de estabilización del BMA180 en main.
- La estabilización se mide de forma no bloqueante en IMU_Task durante 100 ms.
- Se añade consola UART con HELP, PING, STATUS, CONFIG, BMA_REG, ITG_REG.
- Se separa adquisicion y transmision mediante una cola FreeRTOS: IMU_Task usa xQueueSend(..., 0) y Telemetry_TX usa xQueueReceive().
- La recepción de CLI usa uart_read_bytes con timeout cero.
- Se imprime la frecuencia real de CPU y el tick de FreeRTOS al arrancar.

### Importante
Esta carpeta es una copia modificada. La carpeta `backup_original` conserva los archivos clave anteriores.

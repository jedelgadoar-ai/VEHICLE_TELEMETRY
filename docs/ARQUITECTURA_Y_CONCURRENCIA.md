# Arquitectura y concurrencia

## Flujo de datos

```mermaid
flowchart LR
  BMA[BMA180] -->|I2C 0x40| I2C[I2C0 GPIO21/22]
  ITG[ITG3205] -->|I2C 0x68| I2C
  I2C --> IMUT[IMU_Task]
  IMUT --> QI[(Cola IMU 32)]
  QI --> TXI[Telemetry_TX]
  GPS[NEO-6M] -->|UART2 9600| GPST[GPS_Task / NMEA]
  GPST --> QG[(Cola GPS 4)]
  QG --> TXG[GPS_TX_Task]
  BTN[Pulsador GPIO27] --> BT[TripButton_Task]
  CLI[CLI UART0] <--> MCU[ESP32 + FreeRTOS]
  TXI --> U0[UART0 USB 115200]
  TXG --> U0
  U0 --> APP[Aplicación Python]
```

## Tareas identificadas en el código V5

| Tarea | Prioridad | Periodo o espera | Rol |
|---|---:|---|---|
| IMU_Task | 5 | 10 ms | Lectura, calibración y publicación IMU |
| Telemetry_TX | 4 | Bloquea en cola | Serializa y envía IMU_DATA |
| GPS_Task | 3 | 10 ms, UART timeout 0 | Parser NMEA |
| GPS_TX_Task | 3 | Bloquea en cola | Envía GPS_DATA |
| CLI_Task | 4 | 5 ms, UART timeout 0 | Procesa comandos |
| TripButton_Task | 4 | 5 ms, debounce 40 ms | Lee GPIO27 y alterna recorrido |

## Observaciones técnicas

- Las tareas periódicas ceden CPU con `vTaskDelayUntil()`.
- Las colas desacoplan adquisición y transmisión; la adquisición IMU no espera espacio de cola (`timeout=0`).
- Las tareas TX esperan en colas cuando no hay datos (`portMAX_DELAY`).
- Los servicios usan secciones críticas/`portMUX` para proteger estados compartidos.
- I2C se ejecuta mediante transacciones síncronas en la tarea solicitante.
- No hay DMA de aplicación implementado en esta versión.

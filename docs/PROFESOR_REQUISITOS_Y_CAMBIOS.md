# VEHICLE TELEMETRY — Requisitos del profesor y trazabilidad de la revisión GNSS

## 1. Objetivo

Conservar la adquisición inercial que ya se validó y ampliar el sistema con ubicación y velocidad GNSS. El receptor NEO-6M se añade como periférico UART independiente, sin alterar el muestreo ni el protocolo IMU existente.

## 2. Parámetros congelados

| Elemento | Configuración |
|---|---|
| MCU | ESP32 clásico / ESP-WROOM-32 |
| CPU | 160 MHz configurados en `sdkconfig.defaults`; reportar valor real en arranque |
| FreeRTOS tick | 1000 Hz, 1 ms |
| IMU | GY-81, BMA180 + ITG3205 |
| I²C0 | GPIO21 SDA, GPIO22 SCL, 100 kHz |
| BMA180 | 0x40, BW code 2 = 40 Hz, ±2 g |
| ITG3205 | 0x68, 100 Hz ODR configurada, filtro 20 Hz, ±2000 °/s |
| Muestreo de la tarea IMU | 100 Hz, 10 ms |
| Calibración BMA180 | offsets 3, −49, 107; escalas 4069, 4118, 4054 |
| Calibración ITG3205 | offsets −32.10, −58.35, +0.94; 14.375 cuentas/(°/s) |
| UART0 | 115200, USB/CLI/telemetría |
| UART2 | 9600, NEO-6M, RX GPIO16, TX GPIO17 opcional |
| GPS VCC | 3,3 V desde pin 3V3 ESP32, según confirmación del usuario con el vendedor |
| Pulsador físico | GPIO27 a GND, normalmente abierto, pull-up interno, activo LOW |

No se modifican calibraciones, rango, filtros, ODR configurada, periodo de muestreo ni columnas IMU_DATA al incorporar GPS.

## 3. Mapa de módulos

| Archivo | Responsabilidad |
|---|---|
| `main.c` | Llama a inicializaciones y arranca servicios |
| `app_config.h` | Pines, velocidades, periodos y calibraciones |
| `i2c_bus.c/.h` | Inicialización I²C0 |
| `bma180.c/.h` | Driver BMA180 y registros |
| `itg3205.c/.h` | Driver ITG3205 y registros |
| `imu_service.c/.h` | Muestreo 100 Hz, calibración y cola IMU |
| `uart_cli.c/.h` | UART0, comandos y diagnóstico |
| `gps_service.c/.h` | UART2, parser NMEA, estado GNSS y salida GPS_DATA |
| `trip_button.c/.h` | GPIO27, pulsador activo en LOW, antirrebote y estado START/STOP |

Cada periférico se inicializa en su propia función. `main.c` orquesta el orden; no contiene la implementación de registros del GPS.

## 4. Integración física del GPS

- NEO-6M TX → GPIO16 (UART2 RX).
- GPIO17 (UART2 TX) → NEO-6M RX solo si se decide enviar comandos de configuración; puede quedar sin conectar para la recepción inicial.
- GND del módulo → GND del ESP32.
- VCC del módulo se conectará a 3V3 del ESP32 (3,3 V), según confirmación del usuario con el vendedor. No aplicar 5 V. Confirmar la serigrafía de VCC y GND antes de energizar.

La antena debe tener vista despejada al cielo para la prueba de fix. No se requiere driver USB para el receptor.

## 5. Protocolo y compatibilidad

UART0 continúa entregando exactamente 15 campos por `IMU_DATA`. El GPS emite `GPS_DATA` como línea independiente cuando procesa RMC. Sus coordenadas están en grados decimales × 1e7; velocidad en centésimas de km/h; curso y HDOP en centésimas. GPS opera a su frecuencia propia (normalmente 1 Hz de fábrica; el receptor NEO-6M permite hasta 5 Hz), no se remuestrea artificialmente a 100 Hz.

La aplicación Python almacena las líneas originales, sigue abriendo capturas históricas sin GPS y, cuando existen registros GPS, genera trayectoria, velocidad GPS frente a estimación inercial, calidad GNSS y `gps_procesado.csv`.

## 6. Concurrencia / cumplimiento de no bloqueo

| Tarea | Periodo o condición | Mecanismo |
|---|---|---|
| IMU | 10 ms | `vTaskDelayUntil()`; cola no bloqueante al publicar |
| GPS parser | 10 ms | `uart_read_bytes(..., 0)` y `vTaskDelayUntil()` |
| CLI | 5 ms | `uart_read_bytes(..., 0)` y `vTaskDelayUntil()` |
| Pulsador | 5 ms | Lectura GPIO27 y `vTaskDelayUntil()`; acepta transición tras 40 ms estables |
| IMU TX | Dato disponible | Espera en cola; solo se bloquea esta tarea TX |
| GPS TX | Dato disponible | Espera en cola; solo se bloquea esta tarea TX |

El driver UART atiende la recepción mediante ISR y buffer circular; las tareas consultan el buffer con timeout cero. La lectura de GPS nunca espera activamente a que llegue un byte. Las tareas TX esperan en colas, no consumen CPU en sondeo. No se utiliza `delay()`, `HAL_Delay()`, `sleep()` ni busy-wait.

## 7. CLI de diagnóstico

`HELP`, `PING`, `STATUS`, `GPS_STATUS`, `TRIP_START`, `TRIP_STOP`, `TRIP_STATUS`, `CONFIG`, `BMA_REG 0x20`, `ITG_REG 0x16`. `TRIP_START/STOP` permiten a la aplicación cambiar el mismo estado lógico que el pulsador físico; `TRIP_STATUS` informa si está activo. `GPS_STATUS` informa fix, posición, velocidad, curso, satélites, HDOP, sentencias RMC/GGA, errores de checksum/formato y registros no enviados por cola llena.

## 8. Requisitos no declarados como cumplidos

No se inventa una implementación para llenar una cuota de periféricos. Esta versión utiliza I²C0, UART0, UART2, GPIO de asignación, temporizador de alta resolución, tick FreeRTOS y colas RTOS. El driver UART usa ISR y buffer; el programa consume esos buffers por sondeo no bloqueante. No se afirma un modo DMA de aplicación, PWM, ADC, Wi-Fi ni BLE. La estrategia para cumplir un requisito explícito de DMA debe tratarse como trabajo futuro con un caso de uso real y pruebas.

## 9. Pruebas de aceptación

1. Arranque sin módulo GPS: IMU y CLI deben seguir operativos; se imprime advertencia de GPS si falla UART2.
2. GPS conectado: UART2 inicializa sin afectar I²C0 ni UART0.
3. Cielo abierto: `GPS_STATUS` debe pasar a `fix=1`, con satélites y HDOP actualizados.
4. CLI concurrente: enviar `STATUS`, `GPS_STATUS` y `CONFIG` mientras se generan IMU_DATA; verificar que continúan las muestras.
5. Logger Python: comprobar que guarda ambos tipos de línea en el mismo LOG sin alterar sus campos.
6. Analizador: generar gráficas GPS solo cuando hay GPS_DATA; abrir también un LOG histórico solo-IMU para comprobar compatibilidad.
7. Pérdida temporal de señal: el sistema continúa capturando IMU; los registros GPS con `fix=0` no se consideran coordenadas válidas.

## 10. Alcance de la validación de esta copia

La aplicación Python se comprobó con una captura sintética de regresión: parser GPS, 600 muestras IMU, siete fixes GNSS, gráficas, CSV y reporte. La sintaxis Python pasó `py_compile`. La compilación de firmware ESP-IDF debe ejecutarse en el PC del usuario con PlatformIO; el entorno de preparación no cuenta con toolchain ESP-IDF. No se declara validación eléctrica ni adquisición real de satélites hasta probar el módulo físico.


## 11. Cronómetro de recorrido en PC (V4)

La aplicación de escritorio incluye un cronómetro controlado por `Iniciar recorrido` y `Finalizar recorrido y analizar`. Se mide con `time.monotonic()` en el PC, se registra en el LOG y se resume en `resumen_recorrido.json`. El cronómetro delimita una sesión de adquisición; no inicia, detiene ni altera las tareas de la IMU/GPS en el ESP32. Es una función de software de supervisión, no un periférico físico adicional del microcontrolador y no debe contarse como tal en la sustentación.

## 12. Pulsador físico y control de sesión (V5)

El pulsador es normalmente abierto (NO) y se conecta entre GPIO27 y GND. El firmware configura pull-up interno, por lo que HIGH significa reposo y LOW significa presionado. La tarea dedicada consulta cada 5 ms con `vTaskDelayUntil()` y aplica 40 ms de estabilidad para antirrebote. Una pulsación cambia el estado START/STOP. La aplicación debe mantener COM9 abierto para recibir esos eventos; también puede enviar `TRIP_START`/`TRIP_STOP` desde sus botones de pantalla. Ambos caminos modifican el mismo estado del ESP32. El cronómetro se mide en PC y delimita únicamente el LOG, no detiene la adquisición de IMU/GPS.

Pruebas de aceptación adicionales: verificar `TRIP_BUTTON,READY,GPIO27,ACTIVE_LOW`, una sola transición por pulsación incluso al mantener el botón presionado, inicio y parada mediante pulsador, sincronía entre pulsador y botones de pantalla, y continuidad de `IMU_DATA` a 100 Hz.

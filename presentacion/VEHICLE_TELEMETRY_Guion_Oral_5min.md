# VEHICLE TELEMETRY — Guion oral de 5 minutos

Presentación individual · Asignatura 4100901 · Estructuras Computacionales 2026-2

La exposición está organizada para durar **5:00 minutos**. El discurso completo también está guardado en las notas del presentador del PowerPoint.

| Diapositiva | Tema | Tiempo |
|---|---|---:|
| 1 | Portada | 0:10 |
| 2 | Problema y propósito | 0:30 |
| 3 | Funcionamiento general | 0:40 |
| 4 | Sensores, interfaces y pines | 0:45 |
| 5 | Arquitectura modular | 0:40 |
| 6 | Periféricos y concurrencia | 0:55 |
| 7 | Resultados y evidencia de banco | 0:55 |
| 8 | Estado de validación y cierre | 0:25 |
| **Total** | | **5:00** |

## Diapositiva 1
**TIEMPO: 0:00–0:10 (10 s)**

Buenos días. Presento VEHICLE TELEMETRY, un prototipo de adquisición y análisis de variables de movimiento vehicular desarrollado con ESP32, sensores inerciales, GPS y una aplicación en Python.

## Diapositiva 2
**TIEMPO: 0:10–0:40 (30 s)**

El proyecto busca instrumentar un vehículo para estudiar su dinámica mediante variables físicas. Nos interesa observar aceleraciones longitudinales y laterales, rotaciones y desplazamiento. La finalidad es adquirir estas señales, registrarlas y analizarlas en una aplicación. En este momento presentamos el prototipo integrado y sus pruebas de banco; todavía no afirmamos resultados de conducción, porque esa validación está pendiente.

## Diapositiva 3
**TIEMPO: 0:40–1:20 (40 s)**

El BMA180 mide aceleración y el ITG3205 velocidad angular; el NEO-6M aporta posición y velocidad GPS. El ESP32 adquiere y organiza esos datos. Luego los transmite por USB-UART al computador, donde Python interpreta las tramas, registra las muestras y construye las gráficas. La IMU se adquiere a 100 Hz, es decir, una muestra cada 10 milisegundos. El GPS tiene su propia tasa de actualización. El pulsador solo marca el inicio y el final del registro en la aplicación; la adquisición del ESP32 continúa.

## Diapositiva 4
**TIEMPO: 1:20–2:05 (45 s)**

La unidad GY-81 incorpora el BMA180, que mide aceleración, y el ITG3205, que mide velocidad angular. Ambos comparten el bus I²C en los pines 21 y 22, a 100 kHz. El GPS NEO-6M se comunica por UART2 a 9600 baudios, con TX del GPS conectado al GPIO16 del ESP32. La comunicación con el computador se realiza por UART0 a través del USB, en COM9 y 115200 baudios. El pulsador se conecta al GPIO27 como entrada activa en bajo.

## Diapositiva 5
**TIEMPO: 2:05–2:45 (40 s)**

El firmware está escrito en C y organizado por módulos. main.c contiene app_main y coordina el arranque. Los drivers del bus I²C y de cada sensor encapsulan el acceso de bajo nivel. imu_service y gps_service realizan la adquisición y organizan los datos para transmitirlos. trip_button gestiona el pulsador y uart_cli implementa la consola. app_config.h concentra parámetros comunes. Esta separación facilita mantenimiento, depuración y cambios controlados sin concentrar toda la lógica en un solo archivo.

## Diapositiva 6
**TIEMPO: 2:45–3:40 (55 s)**

En la versión V5 identificamos seis tareas: IMU_Task, Telemetry_TX, GPS_Task, GPS_TX_Task, CLI_Task y TripButton_Task. La tarea de IMU se planifica cada 10 milisegundos, equivalente a 100 Hz. GPS y CLI consultan sus buffers de recepción de forma periódica, y la tarea del pulsador se ejecuta cada 5 milisegundos con antirrebote de 40 milisegundos. Las tareas de transmisión esperan datos en colas, de manera que la adquisición no tenga que esperar a que se envíe cada línea serial. El reloj de CPU reportado al arranque es 160 MHz y el tick de FreeRTOS es de 1 milisegundo. Es importante precisar que las lecturas I²C son síncronas; no afirmamos que todas las operaciones sean no bloqueantes.

## Diapositiva 7
**TIEMPO: 3:40–4:35 (55 s)**

Esta captura corresponde a una prueba de integración del prototipo fuera del vehículo. En el registro se contabilizaron 23.746 muestras IMU durante 263,23 segundos, con frecuencia indicada de 100 Hz. La aplicación reporta 2.578 huecos IMU, 236 GPS fixes y 102 eventos del algoritmo. Estos eventos todavía no se pueden interpretar como maniobras vehiculares verificadas. También se observa una diferencia entre la velocidad integrada por IMU y la velocidad GPS, además de una trayectoria acumulada de 3.046,9 metros entre fixes. Por los huecos reportados y la posible deriva inercial y GNSS, no presentamos esas estimaciones como mediciones vehiculares validadas. La evidencia sí demuestra la integración y visualización de datos; la validación en vehículo sigue pendiente.

## Diapositiva 8
**TIEMPO: 4:35–5:00 (25 s)**

En conclusión, tenemos integrado el prototipo de adquisición, GPS, pulsador, comunicación y visualización. Lo que sigue es instalarlo de forma segura en el vehículo y realizar ensayos controlados de aceleración, frenado y giro, para validar las mediciones y ajustar la detección de maniobras. Gracias.

## Criterios para presentar los resultados

- La evidencia de la diapositiva 7 es una prueba de integración del prototipo fuera del vehículo, no un ensayo de conducción.
- Los valores visibles son 23.746 muestras IMU, 263,23 s, 100 Hz, 2.578 huecos IMU, 236 GPS fixes y 102 eventos reportados por el algoritmo.
- No presentar los 102 eventos como maniobras vehiculares verificadas.
- No presentar los 3.046,9 m acumulados entre fixes ni la velocidad integrada como mediciones vehiculares validadas.
- La validación de aceleración, frenado, giros, velocidad y trayectoria durante conducción permanece pendiente.

## Fotografías que pueden enriquecer una siguiente revisión

1. Foto real del ESP32 conectado al GY-81.
2. Foto del GPS NEO-6M con la antena cerámica visible.
3. Foto del pulsador conectado a GPIO27.
4. Foto del montaje instalado de forma segura en el vehículo, cuando se realicen esas pruebas.

Las fotografías físicas no son indispensables para esta presentación: el diagrama funcional y la captura real de la aplicación ya proporcionan apoyo visual.
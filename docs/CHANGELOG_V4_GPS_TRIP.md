# VEHICLE TELEMETRY V4 — Cambios GNSS + cronómetro

## Aplicación de escritorio

- Panel superior de estado del recorrido y cronómetro grande `HH:MM:SS`.
- `Iniciar recorrido` inicia captura serial y cronómetro monotónico del PC.
- `Finalizar recorrido y analizar` congela el tiempo, cierra la captura y genera el análisis.
- Cada LOG añade marcas `TRIP_START_LOCAL`, `TRIP_END_LOCAL`, `TRIP_DURATION_SECONDS`.
- El reporte `estadisticas.txt` incluye el tiempo de recorrido de la aplicación cuando está disponible.
- Nuevo `resumen_recorrido.json` con marcas temporales, duración, muestras IMU y estadísticas GNSS.
- Compatible con registros antiguos sin GPS ni metadatos de cronómetro.

## Firmware

- Se conserva la revisión GPS V3: NEO-6M UART2 independiente, parser NMEA, CLI de diagnóstico y `GPS_DATA` separado.
- No se modifica el formato ni las calibraciones de `IMU_DATA`.
- No se modifica la orientación, pines I²C, UART0/COM9, periodo 100 Hz ni configuración ITG/BMA empaquetada en la revisión.

## Pruebas de esta revisión

- `py_compile` de la aplicación V4.
- Prueba de lectura de metadatos del cronómetro.
- Regresión de LOG histórico solo-IMU y LOG mixto IMU+GPS.
- Prueba host del parser NMEA con sentencias GGA/RMC y validación checksum.
- La compilación completa ESP-IDF/PlatformIO y la prueba eléctrica/GNSS real deben ejecutarse en el PC y módulo del usuario.

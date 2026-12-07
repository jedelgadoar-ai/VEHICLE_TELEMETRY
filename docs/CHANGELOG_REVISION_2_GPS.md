# VEHICLE TELEMETRY — Revisión 2 GNSS

- Añadido `gps_service.c/.h` para NEO-6M por UART2 en GPIO16/17, 9600 8N1.
- Lectura UART no bloqueante cada 10 ms; recepción gestionada por ISR y buffer del driver ESP-IDF.
- Parser NMEA con checksum; interpreta RMC (fix, latitud, longitud, velocidad, rumbo, UTC) y GGA (satélites, HDOP).
- `GPS_DATA` viaja como registro independiente; `IMU_DATA` conserva exactamente su estructura previa.
- Separa parser y transmisión GPS mediante cola FreeRTOS y tarea TX.
- Añadido comando CLI `GPS_STATUS` y parámetros GPS a `CONFIG`.
- Se mantiene la tolerancia a fallo GPS: una avería GNSS no impide arrancar la IMU.
- Sin cambios en calibraciones, sensores, rango, filtros ni periodo IMU.
- No se declara uso de DMA, PWM, ADC, Wi-Fi o BLE.

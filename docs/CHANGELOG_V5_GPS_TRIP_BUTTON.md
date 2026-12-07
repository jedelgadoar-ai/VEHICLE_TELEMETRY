# VEHICLE TELEMETRY V5 — GPS + pulsador físico

## Firmware

- Nuevo módulo `trip_button.c/.h`.
- Pulsador normalmente abierto entre GPIO27 y GND; pull-up interno, entrada activa LOW.
- Sondeo periódico de 5 ms con `vTaskDelayUntil()` y antirrebote de 40 ms.
- Una pulsación alterna recorrido activo/inactivo y emite `TRIP_BUTTON,START,BUTTON` / `TRIP_BUTTON,STOP,BUTTON`.
- CLI añade `TRIP_START`, `TRIP_STOP`, `TRIP_STATUS`; los botones de la app cambian el mismo estado compartido.
- `main.c` llama a `Initialize_TripButton()` como servicio modular.

## Aplicación

- Nuevo botón **Conectar ESP32** y **Desconectar**.
- La conexión serie permanece abierta en reposo para poder recibir eventos del pulsador.
- El botón físico y los botones de pantalla disparan el mismo inicio/fin de sesión.
- El pulsador físico al finalizar cierra LOG y lanza análisis.
- La app consulta `TRIP_STATUS` al conectar y sincroniza estado lógico.
- Al cerrar la app durante una sesión, se intenta devolver el firmware a estado IDLE y se cierra el LOG.

## Hardware documentado

- GPS VCC fijado en 3,3 V según confirmación del usuario; no aplicar 5 V.
- GPS TX → GPIO16; RX opcional → GPIO17; GND común.
- Pulsador NO: terminal 1 → GPIO27; terminal 2 → GND.
- GY-81 permanece en GPIO21/22.

## Validaciones ejecutadas en el entorno de preparación

- `py_compile` de la aplicación V5.
- Prueba aislada de apertura/cierre de sesión y metadatos del LOG.
- Prueba del parser existente con registros IMU y GPS sintéticos.
- Revisión estática de la lógica de antirrebote y estado compartido en firmware.

Pendiente en el PC del usuario: compilación ESP-IDF/PlatformIO, carga, prueba eléctrica y prueba del GPS en exterior. No se declara firmware compilado ni probado en hardware hasta obtener el resultado real de PlatformIO y pruebas físicas.

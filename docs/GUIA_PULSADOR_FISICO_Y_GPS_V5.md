# Guía rápida — GPS y pulsador físico V5

## GPS NEO-6M

- VCC → 3V3 ESP32 (3,3 V; no usar 5 V).
- GND → GND.
- TX GPS → GPIO16 ESP32.
- RX GPS → GPIO17 ESP32 (opcional inicialmente).
- Antena cerámica mirando hacia arriba y fijada, con vista despejada al cielo.

## Pulsador de recorrido

- Pulsador momentáneo normalmente abierto (NO), dos terminales.
- Un terminal → GPIO27.
- El otro terminal → GND.
- No conectar el pulsador a 3V3 ni 5V.

Esquema: `GPIO27 ── pulsador NO ── GND` (el pull-up interno mantiene GPIO27 en HIGH cuando no se presiona).
- El ESP32 activa pull-up interno: reposo HIGH, pulsado LOW.
- Antirrebote: 40 ms. Consulta de GPIO: cada 5 ms.
- Primera pulsación: iniciar. Segunda pulsación: finalizar.

## Pines que se conservan

- GY-81 SDA → GPIO21.
- GY-81 SCL → GPIO22.
- USB del ESP32 → COM9, 115200 baudios.

## Operación

1. Conectar ESP32 por USB.
2. Abrir app y pulsar **Conectar ESP32**; debe permanecer conectada a COM9.
3. Pulsar el botón físico o **Iniciar recorrido**.
4. Hacer la prueba.
5. Pulsar otra vez o **Finalizar recorrido y analizar**.

La pulsación física finaliza y dispara análisis automático. La adquisición IMU/GPS del ESP32 sigue funcionando; solo se abre/cierra el LOG de la aplicación.

## Prueba rápida CLI

- `TRIP_STATUS` — consulta estado.
- `TRIP_START` — inicia desde la app/CLI.
- `TRIP_STOP` — finaliza desde la app/CLI.
- `GPS_STATUS` — diagnóstico GNSS.

## Instalación y compilación

Seguir `INTEGRACION_GPS_INSTALACION.md` dentro del paquete V5. Hacer respaldo, instalar el ZIP y ejecutar `pio run` antes de cargar. No abrir PlatformIO Monitor a la vez que la aplicación porque ambas necesitan COM9.

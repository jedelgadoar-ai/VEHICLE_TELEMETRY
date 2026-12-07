# VEHICLE TELEMETRY

**Prototipo de adquisición, transmisión y análisis de variables inerciales y GNSS para estudiar la dinámica vehicular.**

Asignatura: Estructuras Computacionales 2026-2 · UNAL  
Plataforma: ESP32 DevKit V1 / ESP-WROOM-32 · ESP-IDF 6.1.1 · FreeRTOS · Python

> **Estado:** integración funcional preliminar comprobada en banco. No se han realizado todavía ensayos de dinámica vehicular; la validación durante conducción permanece pendiente. Las gráficas de este repositorio son evidencia de banco, no resultados de conducción.

## 1. ¿Qué hace el sistema?

El ESP32 adquiere datos de una unidad inercial GY-81 y de un receptor GPS NEO-6M. El firmware transmite las mediciones al computador por USB-UART. Una aplicación Python recibe, registra, procesa y visualiza la información.

- **BMA180:** aceleración triaxial.
- **ITG3205:** velocidad angular triaxial.
- **NEO-6M:** posición, velocidad, hora y calidad GNSS.
- **Pulsador físico:** delimita el inicio y el fin de una sesión de captura.
- **Aplicación Python:** gráficas en vivo, registro LOG, análisis de señales, eventos candidatos y trayectoria GNSS.

## 2. Arquitectura y conexiones

| Función | Interfaz / pin | Configuración de referencia |
|---|---|---|
| BMA180 | I²C0, dirección `0x40` | ±2 g; ancho de banda 40 Hz |
| ITG3205 | I²C0, dirección `0x68` | ±2000 °/s; filtro 20 Hz; 14.375 cuentas/(°/s) |
| Bus I²C | SDA GPIO21 / SCL GPIO22 | 100 kHz |
| GPS NEO-6M | UART2 RX GPIO16 / TX GPIO17 | 9600 baudios; TX del GPS → RX ESP32 |
| USB / PC | UART0 a través del conversor USB-serial | 115200 baudios; puerto COM asignado por Windows |
| Pulsador | GPIO27 a GND | Entrada activa LOW; pull-up interno; debounce 40 ms |
| Alimentación de módulos | 3V3 y GND común | 3.3 V según el montaje documentado; consumo total no medido |

![Arquitectura funcional](docs/figuras/arquitectura_funcional.png)

## 3. Firmware y concurrencia

El firmware se organiza en `src/`. `main.c` coordina la inicialización; `app_config.h` centraliza parámetros; los drivers gestionan el acceso a los sensores y los servicios implementan adquisición, GPS, CLI y pulsador.

Se identifican seis tareas FreeRTOS propias del proyecto:

| Tarea | Prioridad | Periodo / espera | Responsabilidad |
|---|---:|---|---|
| `IMU_Task` | 5 | 10 ms | Lee BMA180 e ITG3205, aplica calibraciones y publica muestras |
| `Telemetry_TX` | 4 | Espera en cola | Transmite `IMU_DATA` por UART0 |
| `GPS_Task` | 3 | 10 ms; UART timeout 0 | Recibe y procesa sentencias NMEA por UART2 |
| `GPS_TX_Task` | 3 | Espera en cola | Transmite `GPS_DATA` por UART0 |
| `CLI_Task` | 4 | 5 ms; UART timeout 0 | Procesa comandos de la consola |
| `TripButton_Task` | 4 | 5 ms; debounce 40 ms | Consulta GPIO27 y alterna START/STOP |

Parámetros que se imprimen durante el arranque: CPU reportada a 160 MHz; tick FreeRTOS de 1000 Hz (1 ms); muestreo IMU de 100 Hz (10 ms). Las colas desacoplan adquisición y transmisión. Las transacciones I²C son síncronas desde la tarea que las solicita.

No se declara DMA de aplicación, PWM, ADC, SPI, CAN/TWAI ni Wi-Fi/Bluetooth como funcionalidades implementadas en esta versión.

## 4. Aplicación de escritorio

Código en `analysis_app/vehicle_telemetry_app.py`.

### Preparar entorno (Windows PowerShell)

```powershell
py -3 -m venv .venv_analysis
.\.venv_analysis\Scripts\python.exe -m pip install --upgrade pip
.\.venv_analysis\Scripts\python.exe -m pip install -r .\analysis_app\requirements.txt
```

### Ejecutar

```powershell
.\.venv_analysis\Scripts\python.exe .\analysis_app\vehicle_telemetry_app.py
```

Selecciona el puerto COM correspondiente al ESP32 (en las pruebas realizadas fue COM9). No abras simultáneamente otro monitor serial que ocupe el mismo puerto.

### Compilar y cargar firmware

Con PlatformIO instalado y desde la raíz del proyecto:

```powershell
pio run
pio run --target upload --upload-port COM9
```

Cargar únicamente después de una compilación exitosa. Si la placa no entra al bootloader automáticamente, puede requerirse el procedimiento BOOT/EN.

## 5. Protocolo serial y CLI

- `IMU_DATA`: índice de muestra, timestamp, aceleración RAW y calibrada, giroscopio RAW y velocidad angular.
- `GPS_DATA`: timestamp, fix, latitud/longitud escaladas, velocidad, rumbo, satélites, HDOP y hora/fecha UTC.
- CLI documentada en V5: `HELP`, `PING`, `STATUS`, `GPS_STATUS`, `TRIP_START`, `TRIP_STOP`, `TRIP_STATUS`, `CONFIG`, `BMA_REG 0x20`, `ITG_REG 0x16`.

## 6. Evidencia y resultados de banco

La carpeta `evidencia/pruebas_banco/` contiene capturas del análisis posterior y de la interfaz en vivo. La evidencia principal reporta 23.746 registros IMU procesados, 263,23 s de ventana temporal, 100 Hz indicados, 236 GPS fixes, 102 eventos candidatos y 2.578 intervalos temporales marcados como hueco. La aplicación también mostró en una captura en vivo GNSS FIX, 10 satélites y HDOP 0,9.

Estos datos sirven para demostrar integración, adquisición y visualización en banco. No acreditan que los eventos sean maniobras vehiculares ni que la velocidad o distancia integradas sean exactas. La definición de los contadores de huecos en vivo y offline debe armonizarse.

Más detalle: [`docs/RESULTADOS_PRUEBAS_BANCO.md`](docs/RESULTADOS_PRUEBAS_BANCO.md).

## 7. Validación en vehículo pendiente

Se reservó una ficha para registrar cada ensayo de conducción: aceleración, velocidad aproximadamente constante, frenado, giros a izquierda/derecha, reposo inicial/final, estado GNSS, orientación y archivo LOG. No completar esa sección con datos de banco o simulados.

Antes de subir datos crudos al repositorio, revisar que no incluyan coordenadas, trayectorias o información privada. No se incluyen LOG originales en este repositorio.

## 8. Documentación y presentación

- `docs/VEHICLE_TELEMETRY_Informe_Tecnico_Final.docx`: informe técnico editable.
- `docs/VEHICLE_TELEMETRY_Informe_Tecnico_Final.pdf`: versión de lectura del informe.
- `presentacion/VEHICLE_TELEMETRY_Presentacion_Final_5min.pptx`: presentación de cinco minutos con evidencia principal.
- `presentacion/VEHICLE_TELEMETRY_Guion_Oral_5min.md`: guion de apoyo.
- `docs/INTEGRACION_GPS_INSTALACION.md`: conexiones e integración V5.
- `docs/GUIA_PULSADOR_FISICO_Y_GPS_V5.md`: pulsador y GPS.
- `docs/VALIDACION_EN_VEHICULO_PENDIENTE.md`: plantilla para ensayos futuros.

## 9. Limitaciones conocidas

1. No existe todavía validación dinámica en vehículo.
2. La velocidad obtenida por integración de aceleración presenta deriva y no se considera validada.
3. La distancia GNSS es una suma punto a punto sensible a la dispersión de posición.
4. Los eventos detectados son candidatos algorítmicos; falta contrastarlos con maniobras etiquetadas.
5. La captura principal reporta intervalos temporales discontinuos. Los indicadores de huecos online y offline usan métodos distintos y no deben compararse directamente.
6. El consumo eléctrico del conjunto no se ha medido; el power budget queda abierto.

## 10. Licencia y publicación

No se ha asignado una licencia de software. Antes de publicar el código como abierto, confirmar la decisión de licencia con los autores. Para la entrega académica, asegúrate de que el docente pueda abrir el enlace al repositorio. Instrucciones de publicación: [`PUBLICAR_EN_GITHUB.md`](PUBLICAR_EN_GITHUB.md).

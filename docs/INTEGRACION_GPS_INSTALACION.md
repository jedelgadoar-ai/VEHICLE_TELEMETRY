# VEHICLE TELEMETRY V5 — NEO-6M + pulsador físico + cronómetro de recorrido

**Esta es la guía vigente para V5.** Integra el GPS y un pulsador físico de inicio/finalización. Mantiene los controles equivalentes en pantalla. VCC del GPS se fija en **3,3 V**, de acuerdo con la confirmación del usuario con el vendedor.

## 1. Arquitectura que se conserva

- ESP32 DevKit V1 con ESP-WROOM-32; PlatformIO `esp32dev` y ESP-IDF.
- GY-81: BMA180 e ITG3205 por I²C, SDA GPIO21 y SCL GPIO22.
- Adquisición inercial: 100 Hz, periodo 10 ms; calibraciones y trama `IMU_DATA` sin cambios.
- UART0 por USB-CH340: COM9, 115200 baudios, telemetría y CLI.
- NEO-6M: UART2, RX del ESP32 GPIO16 y TX GPIO17 opcional, 9600 baudios.
- Pulsador físico: GPIO27, entrada activa en nivel bajo con pull-up interno.
- El ESP32 mantiene la adquisición IMU/GPS aunque no haya un recorrido grabándose en el PC.

## 2. Cableado del GPS NEO-6M-0-001

| Pin del GPS | ESP32 DevKit V1 | Nota |
|---|---|---|
| VCC | 3V3 | Alimentación confirmada de 3,3 V; no utilizar 5 V |
| GND | GND | Tierra común |
| TX | GPIO16 | TX GPS → RX2 ESP32; obligatorio para recibir NMEA |
| RX | GPIO17 | Opcional en la primera prueba; permite enviar configuración al GPS |

El chip NEO-6M trabaja en el rango de alimentación de 2,7–3,6 V. En este proyecto se utilizará el pin 3V3 del ESP32 como VCC según la confirmación del vendedor. Comprobar que se está conectando al pin VCC real del breakout, no a una salida o pin de señal.

La antena cerámica debe mirar hacia arriba, paralela al horizonte, fijada y con la mayor vista posible del cielo. Evitar colocarla bajo metal, junto a convertidores conmutados o transmisores. El tablero próximo al parabrisas suele ser un lugar práctico, siempre que el parabrisas no tenga recubrimiento metálico y el montaje no interfiera con airbags ni visibilidad.

## 3. Pulsador físico de recorrido

### Tipo de pulsador

Utilizar un **pulsador momentáneo normalmente abierto (NO), de dos terminales**. No se necesita un interruptor enclavable. Cada pulsación cambia el estado del recorrido: una inicia y la siguiente finaliza.

### Conexión

| Terminal | Conexión |
|---|---|
| Terminal 1 del pulsador | GPIO27 del ESP32 |
| Terminal 2 del pulsador | GND del ESP32 |

No conectar el pulsador a 3V3 ni a 5V. El cableado equivale a este esquema:

```text
             ESP32 DevKit V1
          pull-up interno a 3,3 V
                     │
GPIO27 ──────────────┴──────[ PULSADOR NO ]────── GND
```

El firmware habilita la resistencia pull-up interna del GPIO27. Por lo tanto:

- Sin presionar: GPIO27 lee HIGH.
- Presionado: el pulsador conecta GPIO27 a GND y lee LOW.
- Al soltar: vuelve a HIGH.

No se requiere resistencia externa para un cableado corto en el prototipo porque se usa el pull-up interno. Mantener los cables cortos y sujetos. Si el cableado final resulta largo o recoge ruido, se podrá valorar una resistencia externa de 10 kΩ entre GPIO27 y 3V3, sin cambiar la conexión del pulsador a GND.

### Antirrebote y funcionamiento

- Tarea `TripButton_Task`: consulta GPIO27 cada 5 ms.
- Antirrebote por software: el nuevo nivel debe permanecer estable 40 ms.
- Solo se reconoce el flanco estable de pulsación; mantenerlo presionado no repite la orden.
- Una pulsación genera `TRIP_BUTTON,START,BUTTON` o `TRIP_BUTTON,STOP,BUTTON` por UART0.
- Los botones de la aplicación envían `TRIP_START` / `TRIP_STOP` a la CLI; el firmware modifica el mismo estado compartido. Así el pulsador físico y los botones en pantalla quedan sincronizados.

GPIO27 se eligió para no interferir con I²C GPIO21/22, UART2 GPS GPIO16/17 ni UART0 USB GPIO1/3. No mover esas conexiones.

## 4. Mapa completo de pines

| Función | ESP32 DevKit V1 | Conexión |
|---|---|---|
| I²C SDA | GPIO21 | GY-81 SDA |
| I²C SCL | GPIO22 | GY-81 SCL |
| GPS UART2 RX | GPIO16 | GPS TX |
| GPS UART2 TX | GPIO17 | GPS RX opcional |
| Pulsador | GPIO27 | Un terminal del pulsador |
| Tierra pulsador | GND | Otro terminal del pulsador |
| Alimentación GPS | 3V3 | GPS VCC, 3,3 V |
| Tierra GPS | GND | GPS GND |
| USB/CLI/telemetría | USB, COM9 | PC, 115200 baudios |

El cableado de GY-81 no se modifica. Compartir GND entre ESP32, GY-81, GPS y pulsador es obligatorio.

## 5. Cómo se opera

1. Conectar el ESP32 por USB al PC.
2. Abrir la aplicación Python V5 y pulsar **Conectar ESP32**. La conexión COM9 permanece abierta aunque no haya recorrido activo.
3. Iniciar el recorrido con una pulsación física o con **Iniciar recorrido** en pantalla.
4. Mantener el vehículo detenido durante los primeros 4 segundos para establecer la referencia inicial de la IMU.
5. Finalizar con otra pulsación física o con **Finalizar recorrido y analizar**.
6. Al finalizar desde el pulsador físico, la aplicación cierra el LOG y abre el análisis automáticamente. El botón de pantalla también finaliza y analiza.
7. COM9 permanece conectado para el siguiente recorrido. Desconectar solo después de finalizar.

**Importante:** la aplicación debe estar conectada a COM9 antes de pulsar el botón físico. Si el ESP32 cambia a estado ACTIVE cuando la app no está conectada, la aplicación puede detectar ese estado al conectarse, pero los datos anteriores a la conexión no se pueden recuperar; el registro comenzará al sincronizarse.

El cronómetro oficial lo mide el PC mediante `time.monotonic()`. El firmware solo informa eventos START/STOP. Las tareas de adquisición del ESP32 no se detienen cuando finaliza un recorrido; el registro Python simplemente delimita qué muestras pertenecen a esa sesión.

## 6. Instalar V5 sobre el proyecto existente

1. Cerrar la aplicación y cualquier monitor serial que utilice COM9.
2. Descargar `VEHICLE_TELEMETRY_GPS_TRIP_BUTTON_V5.zip` en Descargas.
3. Ejecutar en PowerShell:

```powershell
$project = "$env:USERPROFILE\Downloads\VEHICLE_TELEMETRY_FIRMWARE_REV1"
$zip = "$env:USERPROFILE\Downloads\VEHICLE_TELEMETRY_GPS_TRIP_BUTTON_V5.zip"

if (!(Test-Path $project)) { throw "No encuentro el proyecto: $project" }
if (!(Test-Path $zip)) { throw "No encuentro el ZIP V5 en Descargas" }

$stamp = Get-Date -Format "yyyyMMdd_HHmmss"
$backup = Join-Path $project "_backup_antes_V5_$stamp"
New-Item -ItemType Directory -Path $backup -Force | Out-Null
Copy-Item (Join-Path $project "src") $backup -Recurse -Force
Copy-Item (Join-Path $project "analysis_app") $backup -Recurse -Force
Copy-Item (Join-Path $project "platformio.ini") $backup -Force
Copy-Item (Join-Path $project "sdkconfig.defaults") $backup -Force

Expand-Archive -Path $zip -DestinationPath $project -Force
Set-Location $project
```

No borrar `_backup_antes_V5_...` hasta validar la nueva versión.

## 7. Compilar firmware antes de cargar

```powershell
$project = "$env:USERPROFILE\Downloads\VEHICLE_TELEMETRY_FIRMWARE_REV1"
Set-Location $project
$pio = "$env:USERPROFILE\.platformio\penv\Scripts\platformio.exe"
& $pio run
```

No cargar si la compilación falla. La prueba completa ESP-IDF/PlatformIO debe hacerse en el PC que tiene instalado el entorno del proyecto.

## 8. Cargar firmware

Después de compilar correctamente y verificar el cableado:

```powershell
$project = "$env:USERPROFILE\Downloads\VEHICLE_TELEMETRY_FIRMWARE_REV1"
Set-Location $project
$pio = "$env:USERPROFILE\.platformio\penv\Scripts\platformio.exe"
& $pio run --target upload --upload-port COM9
```

La placa ya ha requerido el procedimiento BOOT + EN durante una carga anterior. Si el cargador no entra al bootloader, repetir el procedimiento conocido; no modificar los pines de la IMU, GPS o pulsador.

## 9. Abrir aplicación V5

```powershell
$project = "$env:USERPROFILE\Downloads\VEHICLE_TELEMETRY_FIRMWARE_REV1"
Set-Location $project
.\.venv_analysis\Scripts\python.exe -m pip install -r .\analysis_app\requirements.txt
.\.venv_analysis\Scripts\python.exe .\analysis_app\vehicle_telemetry_app.py
```

Al conectar, la aplicación abre COM9 de forma persistente y consulta `TRIP_STATUS`. No abrir simultáneamente PlatformIO Monitor ni otro programa que ocupe COM9.

## 10. CLI disponible

- `HELP`
- `PING`
- `STATUS`
- `GPS_STATUS`
- `TRIP_START`
- `TRIP_STOP`
- `TRIP_STATUS`
- `CONFIG`
- `BMA_REG 0x20`
- `ITG_REG 0x16`

`TRIP_STATUS` informa el estado lógico del pulsador/recorrido. Los comandos CLI y el botón físico actualizan el mismo estado.

## 11. Requisitos del profesor y concurrencia

- `TripButton_Task` consulta GPIO27 cada 5 ms y cede el procesador con `vTaskDelayUntil()`; no utiliza bucle ocupado ni retardo bloqueante.
- El antirrebote de 40 ms se mide con ticks de FreeRTOS configurados a 1 ms.
- La entrada del pulsador está separada en `trip_button.c/.h`; `main.c` solo llama a la inicialización modular.
- El CLI usa UART0 con recepción no bloqueante (`uart_read_bytes(..., 0)`).
- El servicio GPS usa UART2 y recepción desde buffer con timeout cero.
- La adquisición IMU conserva periodo de 10 ms (100 Hz), su tarea y sus colas.
- El registro de recorrido ocurre en Python y no altera el periodo de adquisición.
- No se declara DMA de aplicación, PWM o ADC implementados si no se han añadido y probado con un caso de uso real.

## 12. Pruebas de aceptación

1. Compilar V5 con PlatformIO sin errores.
2. Arrancar ESP32 sin GPS: la IMU y la CLI deben continuar funcionando.
3. Verificar mensaje `TRIP_BUTTON,READY,GPIO27,ACTIVE_LOW` al iniciar.
4. Conectar aplicación a COM9 y confirmar estado IDLE.
5. Pulsar una vez: interfaz pasa a RECORRIDO EN CURSO y empieza el LOG.
6. Mantener pulsado 1 segundo: debe contar como una sola pulsación.
7. Pulsar de nuevo: el cronómetro se detiene, se cierra el LOG y se abre el análisis.
8. Repetir usando botones de pantalla y comprobar que el pulsador físico queda sincronizado.
9. Comprobar que `IMU_DATA` sigue llegando aproximadamente a 100 Hz y GPS conserva su frecuencia real.
10. Revisar un LOG y confirmar `TRIP_START_LOCAL`, `TRIP_END_LOCAL`, `TRIP_DURATION_SECONDS`, la fuente de inicio/final y las líneas IMU/GPS.

## 13. Seguridad

El conductor nunca debe manipular el PC ni el pulsador durante la marcha. Instalar el pulsador en una ubicación accesible para el acompañante, sin interferir con volante, palanca, airbags ni controles del vehículo. El montaje debe quedar firme y los cables aislados y asegurados. Realizar primero pruebas estáticas y después pruebas en un lugar controlado.

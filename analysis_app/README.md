# Aplicación VEHICLE TELEMETRY V5

Aplicación de escritorio para conectar el ESP32 por puerto serial, recibir telemetría IMU/GNSS, delimitar sesiones mediante el pulsador o los controles de pantalla, visualizar datos en vivo y analizar los LOG.

## Dependencias

- Python 3
- NumPy
- Matplotlib
- PySerial
- Tkinter (incluido en instalaciones estándar de Python para Windows)

Instalar desde la raíz:

```powershell
.\.venv_analysis\Scripts\python.exe -m pip install -r .\analysis_app\requirements.txt
```

Ejecutar:

```powershell
.\.venv_analysis\Scripts\python.exe .\analysis_app\vehicle_telemetry_app.py
```

Selecciona el COM asignado al ESP32 y 115200 baudios. El monitor de PlatformIO y la aplicación no deben ocupar el mismo puerto simultáneamente.

La adquisición embebida continúa aunque no haya una sesión de captura abierta en Python. Los botones de pantalla y el pulsador físico sincronizan el estado START/STOP del recorrido.

La velocidad y distancia inerciales son estimaciones con deriva. Los eventos son candidatos algorítmicos y requieren validación con maniobras controladas.

# Cambios — Analysis V3 GNSS

- Parser para registros `GPS_DATA` de 11 campos.
- Captura serial unificada IMU/GPS, manteniendo las líneas originales.
- Estado GNSS en vivo con fix, velocidad, satélites y HDOP.
- Paneles en vivo ampliados con trayectoria GNSS y velocidad GPS.
- Análisis offline añade trayectoria, velocidad GPS frente a estimación IMU y calidad de recepción.
- Exporta `gps_procesado.csv`, `10_trayectoria_gps.png` y `11_velocidad_gps_vs_inercial.png`.
- Conserva compatibilidad hacia atrás con logs IMU sin GPS.
- No añade dependencias Python.
- Prueba sintética: 600 muestras IMU + 7 registros GPS; generó 11 PNG, dos CSV y reporte.

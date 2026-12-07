# Resultados de pruebas preliminares en banco

## Alcance

Las capturas incluidas corresponden a pruebas preliminares de integración fuera del vehículo. No se dispone de un protocolo controlado que permita asociar cada evento algorítmico con una maniobra conocida. Por tanto, las señales se utilizan para demostrar adquisición, transmisión, registro y visualización; no para afirmar precisión dinámica del vehículo.

## Evidencia principal de análisis posterior

| Indicador | Resultado de la captura | Interpretación |
|---|---:|---|
| Muestras IMU procesadas | 23.746 | Registros aceptados por el analizador |
| Ventana de datos | 263,23 s | Tiempo entre marcas temporales consideradas |
| Frecuencia indicada | 100,0 Hz | Intervalo típico; no implica continuidad perfecta |
| Eventos del algoritmo | 102 | Candidatos de aceleración, frenado o giro; no maniobras verificadas |
| GPS fixes | 236 | Registros GNSS válidos utilizados |
| Huecos IMU | 2.578 | Intervalos por encima del umbral temporal del análisis offline |
| Trayectoria acumulada entre fixes | 3.046,9 m | Suma de distancias punto a punto, no contrastada con distancia real |

![Resultado de análisis de banco](../evidencia/pruebas_banco/resultado_analisis_banco.png)

## Evidencia complementaria de interfaz en vivo

La segunda captura de interfaz muestra el estado `RECORRIDO FINALIZADO`, cronómetro aproximado de 1 min 39 s, 8.948 muestras, 98,2 s de datos IMU, 100,0 Hz, 7 líneas IMU inválidas, 0 líneas GPS inválidas, 2.592 huecos temporales, 5 anomalías de índice y GNSS FIX con 10 satélites y HDOP 0,9. La captura tiene una notificación superpuesta; por ese motivo se trata como evidencia auxiliar.

![Interfaz en vivo](../evidencia/pruebas_banco/interfaz_captura_en_vivo.png)

## Interpretación y limitaciones

- La adquisición, el parser, la comunicación serial y la aplicación han funcionado de forma integrada en banco.
- Los 102 eventos son salidas del algoritmo, no 102 maniobras reales. No se dispone de etiquetas externas para calcular precisión, sensibilidad o falsos positivos.
- La velocidad inercial se obtiene por integración de aceleración y acumula deriva; la comparación con GPS no constituye validación metrológica.
- La distancia acumulada GNSS puede aumentar por dispersión entre fixes aunque el receptor esté inmóvil.
- El analizador offline cuenta intervalos temporales que superan 1,5 veces el intervalo mediano; la vista en vivo calcula espacios de muestra ausentes con otro método. Por tanto, 2.578 y 2.592 no son magnitudes directamente equivalentes.
- La causa de las discontinuidades no se ha aislado. Puede involucrar colas, transmisión UART, conversor USB-serie, planificación o registro Python.

## Validación pendiente

Realizar una prueba estática GNSS, prueba de orientación y reposo de IMU, y ensayos controlados en vehículo (aceleración, velocidad aproximadamente constante, frenado y giros), comparando contra una referencia independiente cuando sea posible. Mantener los LOG originales de forma privada y retirar coordenadas personales antes de compartirlos.

#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
VEHICLE TELEMETRY — Analizador inercial offline
Versión inicial: aceleración, frenado, izquierda, derecha, velocidad y distancia.

Orientación física acordada del GY-81:
    Cara de componentes hacia arriba.
    X positivo -> izquierda del vehículo.
    Y positivo -> parte trasera del vehículo.
    Z positivo -> arriba.

Acelerómetro:
    El reposo mide el vector de fuerza específica asociado a gravedad.
    Se estima ese vector al comienzo y se propaga con el giroscopio.
    Aceleración hacia delante = -a_y.
    Frenado = max(a_y, 0).
    Aceleración lateral izquierda = +a_x.
    Aceleración lateral derecha = -a_x.

IMPORTANTE:
    Es un estimador experimental 6DOF. La gravedad se estima propagando
    el vector inicial con el giroscopio; no hay referencia externa.
    La velocidad/distancia por integración inercial deriva con el tiempo.
    No sustituye GPS/OBD ni una IMU de navegación validada.
"""

from __future__ import annotations

import argparse
import csv
import math
import statistics
import sys
from pathlib import Path
from typing import Dict, List, Tuple

import numpy as np

G = 9.80665
EXPECTED_FIELDS = 15


def choose_file() -> Path | None:
    """Muestra selector de archivo en Windows; fallback a consola."""
    try:
        import tkinter as tk
        from tkinter import filedialog

        root = tk.Tk()
        root.withdraw()
        root.attributes("-topmost", True)
        selected = filedialog.askopenfilename(
            title="Selecciona una captura de VEHICLE TELEMETRY",
            filetypes=[("Capturas VEHICLE TELEMETRY", "*.log"),
                       ("Todos los archivos", "*.*")]
        )
        root.destroy()
        return Path(selected) if selected else None
    except Exception:
        return None


def load_log(path: Path):
    names = [
        "sample", "timestamp_us", "ax_raw", "ay_raw", "az_raw",
        "ax_mg", "ay_mg", "az_mg", "gx_raw", "gy_raw", "gz_raw",
        "gx_mdps", "gy_mdps", "gz_mdps"
    ]
    records = []
    malformed = 0
    imu_lines = 0

    with path.open("r", encoding="utf-8-sig", errors="replace") as file:
        for line in file:
            if not line.startswith("IMU_DATA,"):
                continue
            imu_lines += 1
            parts = line.strip().split(",")
            if len(parts) != EXPECTED_FIELDS:
                malformed += 1
                continue
            try:
                values = [int(value.strip()) for value in parts[1:]]
            except ValueError:
                malformed += 1
                continue
            records.append(dict(zip(names, values)))

    if not records:
        raise ValueError("No se encontraron filas IMU_DATA válidas.")

    seen = set()
    unique = []
    duplicates = 0
    for record in records:
        if record["sample"] in seen:
            duplicates += 1
            continue
        seen.add(record["sample"])
        unique.append(record)

    out_of_order = sum(
        1 for i in range(1, len(records))
        if records[i]["sample"] < records[i - 1]["sample"]
    )
    unique.sort(key=lambda item: item["timestamp_us"])

    # If duplicate sample numbers exist with different timestamps, keep the first
    # sample number occurrence. Then sort by the ESP32 timestamp.
    return unique, {
        "imu_lines": imu_lines,
        "malformed": malformed,
        "duplicates": duplicates,
        "out_of_order": out_of_order,
    }


def moving_average(values: np.ndarray, window: int) -> np.ndarray:
    if window <= 1:
        return values.copy()
    if window % 2 == 0:
        window += 1
    kernel = np.ones(window, dtype=float)
    sums = np.convolve(values, kernel, mode="same")
    counts = np.convolve(np.ones_like(values), kernel, mode="same")
    return sums / counts


def integrate_trapezoid(time_s: np.ndarray, acceleration: np.ndarray) -> np.ndarray:
    velocity = np.zeros_like(acceleration, dtype=float)
    dt = np.diff(time_s)
    velocity[1:] = np.cumsum(
        0.5 * (acceleration[:-1] + acceleration[1:]) * dt
    )
    return velocity


def gyro_gravity_compensation(
    time_s: np.ndarray,
    accel_mg: np.ndarray,
    gyro_dps: np.ndarray,
    baseline_seconds: float,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """
    Estimates the gravity/specific-force vector in body axes.

    Initial stationary mean is used as gravity reference. The vector is then
    propagated in the body frame using g_dot = -omega x g. Its magnitude is
    held at the initial reference magnitude. This compensates first-order
    gravity projection caused by pitch/roll changes, with gyro drift limitations.
    """
    baseline_idx = np.flatnonzero(time_s < baseline_seconds)
    if len(baseline_idx) < 20:
        raise ValueError(
            f"No hay suficientes muestras en los primeros {baseline_seconds:g} s "
            "para calcular la referencia estática."
        )

    accel_reference = np.mean(accel_mg[baseline_idx], axis=0)
    gyro_bias = np.mean(gyro_dps[baseline_idx], axis=0)

    gravity_mg = np.zeros_like(accel_mg, dtype=float)
    gravity_mg[0] = accel_reference
    gravity_norm = float(np.linalg.norm(accel_reference))
    if gravity_norm < 700 or gravity_norm > 1300:
        raise ValueError(
            f"La magnitud de referencia inicial es {gravity_norm:.1f} mg. "
            "No parece una referencia estática válida cercana a 1 g."
        )

    gyro_corrected = gyro_dps - gyro_bias

    for i in range(1, len(time_s)):
        dt = float(time_s[i] - time_s[i - 1])
        if dt <= 0 or dt > 0.1:
            # A timestamp discontinuity is not integrated as one long rotation.
            gravity_mg[i] = gravity_mg[i - 1]
            continue

        omega = 0.5 * (gyro_corrected[i - 1] + gyro_corrected[i])
        omega_rad = np.deg2rad(omega)
        previous = gravity_mg[i - 1]
        # Gravity vector expressed in body coordinates:
        # dg_body/dt = -omega_body x g_body.
        updated = previous - np.cross(omega_rad, previous) * dt
        norm = float(np.linalg.norm(updated))
        if norm > 1e-9:
            updated *= gravity_norm / norm
        gravity_mg[i] = updated

    linear_accel_mg = accel_mg - gravity_mg
    return linear_accel_mg, gravity_mg, accel_reference, gyro_bias


def positive_channel_stats(
    time_s: np.ndarray, values: np.ndarray, threshold: float
) -> Dict[str, float]:
    if len(values) == 0:
        return {"peak": 0, "peak_time": 0, "mean_active": 0,
                "rms": 0, "duration_active": 0}
    idx = int(np.argmax(values))
    active = values > threshold
    dt = float(np.median(np.diff(time_s))) if len(time_s) > 1 else 0.01
    active_values = values[active]
    return {
        "peak": float(values[idx]),
        "peak_time": float(time_s[idx]),
        "mean_active": float(np.mean(active_values)) if len(active_values) else 0.0,
        "rms": float(np.sqrt(np.mean(values ** 2))),
        "duration_active": float(np.sum(active) * dt),
    }


def save_line_plot(
    time_s: np.ndarray,
    values: np.ndarray,
    title: str,
    ylabel: str,
    destination: Path,
    label: str,
):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(figsize=(13, 5.3))
    ax.plot(time_s, values, linewidth=1.5, label=label)
    ax.fill_between(time_s, 0, values, where=values > 0, alpha=0.17)
    ax.set_title(title, fontsize=14, pad=10)
    ax.set_xlabel("Tiempo (s)")
    ax.set_ylabel(ylabel)
    ax.set_ylim(bottom=0)
    ax.grid(True, alpha=0.27)
    ax.legend(loc="best")
    fig.tight_layout()
    fig.savefig(destination, dpi=180, bbox_inches="tight")
    plt.close(fig)


def save_signed_plot(
    time_s: np.ndarray,
    series: List[Tuple[str, np.ndarray]],
    title: str,
    ylabel: str,
    destination: Path,
):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(figsize=(13, 5.8))
    for label, values in series:
        ax.plot(time_s, values, linewidth=1.1, label=label)
    ax.axhline(0, color="black", linestyle="--", linewidth=0.8)
    ax.set_title(title, fontsize=14, pad=10)
    ax.set_xlabel("Tiempo (s)")
    ax.set_ylabel(ylabel)
    ax.grid(True, alpha=0.27)
    ax.legend(loc="best")
    fig.tight_layout()
    fig.savefig(destination, dpi=180, bbox_inches="tight")
    plt.close(fig)


def ask_yes_no(question: str, default: bool = False) -> bool:
    suffix = "[S/n]" if default else "[s/N]"
    try:
        answer = input(f"{question} {suffix}: ").strip().lower()
    except EOFError:
        return default
    if not answer:
        return default
    return answer in ("s", "si", "sí", "y", "yes")


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Analiza una captura IMU de VEHICLE TELEMETRY."
    )
    parser.add_argument("logfile", nargs="?", help="Ruta de la captura .log")
    parser.add_argument("--baseline", type=float, default=4.0,
                        help="Duración de reposo inicial (s), por defecto 4.")
    parser.add_argument("--smooth", type=float, default=0.21,
                        help="Suavizado (s), por defecto 0.21.")
    parser.add_argument("--threshold", type=float, default=0.12,
                        help="Umbral de actividad (m/s²), por defecto 0.12.")
    parser.add_argument("--final-stop", choices=("yes", "no"), default=None,
                        help="Indica si el vehículo terminó detenido: yes/no.")
    args = parser.parse_args()

    path = Path(args.logfile).expanduser() if args.logfile else choose_file()
    if path is None:
        print("No se seleccionó ningún archivo.")
        return 1
    if not path.is_file():
        print(f"No existe el archivo: {path}")
        return 1
    if args.baseline <= 0 or args.smooth < 0 or args.threshold < 0:
        print("Los parámetros de procesamiento no son válidos.")
        return 1

    try:
        records, quality = load_log(path)
    except Exception as exc:
        print(f"Error leyendo la captura: {exc}")
        return 1

    time0 = records[0]["timestamp_us"]
    time_s = np.array(
        [(r["timestamp_us"] - time0) / 1_000_000.0 for r in records],
        dtype=float
    )
    sample = np.array([r["sample"] for r in records], dtype=int)

    # Remove any records with non-increasing timestamps (cannot integrate them).
    keep = np.ones(len(time_s), dtype=bool)
    keep[1:] = np.diff(time_s) > 0
    removed_time = int(np.sum(~keep))
    records = [r for r, ok in zip(records, keep) if ok]
    time_s = time_s[keep]
    sample = sample[keep]

    if len(records) < 50 or time_s[-1] <= 0:
        print("La captura no contiene suficientes muestras ordenadas.")
        return 1

    accel_mg = np.array(
        [[r["ax_mg"], r["ay_mg"], r["az_mg"]] for r in records],
        dtype=float
    )
    gyro_dps = np.array(
        [[r["gx_mdps"], r["gy_mdps"], r["gz_mdps"]] for r in records],
        dtype=float
    ) / 1000.0

    dt_values = np.diff(time_s)
    median_dt = float(np.median(dt_values))
    fs = 1.0 / median_dt
    window = max(1, int(round(args.smooth * fs)))
    if window % 2 == 0:
        window += 1

    try:
        linear_mg, gravity_mg, accel_reference, gyro_bias = gyro_gravity_compensation(
            time_s, accel_mg, gyro_dps, args.baseline
        )
    except Exception as exc:
        print(f"No se pudo estimar gravedad/orientación: {exc}")
        return 1

    # Convert the estimated linear acceleration from mg to m/s².
    linear_ms2 = linear_mg * (G / 1000.0)
    linear_smooth = np.column_stack([
        moving_average(linear_ms2[:, axis], window) for axis in range(3)
    ])

    # Vehicle coordinate convention, after gravity compensation:
    # +Y is rearward -> forward acceleration is -aY.
    # +X is leftward -> left lateral acceleration is +aX.
    longitudinal_forward = -linear_smooth[:, 1]
    lateral_left_signed = linear_smooth[:, 0]

    acceleration_forward = np.clip(longitudinal_forward, 0.0, None)
    braking = np.clip(-longitudinal_forward, 0.0, None)
    left = np.clip(lateral_left_signed, 0.0, None)
    right = np.clip(-lateral_left_signed, 0.0, None)

    # Remove a small deadband only from the signal integrated for speed.
    longitudinal_for_speed = longitudinal_forward.copy()
    longitudinal_for_speed[np.abs(longitudinal_for_speed) < args.threshold] = 0.0

    # Correct gyro bias using initial stationary interval.
    baseline_idx = np.flatnonzero(time_s < args.baseline)
    gyro_bias = np.mean(gyro_dps[baseline_idx], axis=0)
    gyro_corrected = gyro_dps - gyro_bias

    # Raw inertial velocity from rest at t=0.
    velocity_raw = integrate_trapezoid(time_s, longitudinal_for_speed)
    velocity_used = velocity_raw.copy()
    final_stop_applied = False

    if args.final_stop is None:
        final_stop = ask_yes_no(
            "¿El vehículo terminó completamente detenido y permaneció quieto "
            "al menos 2 segundos al final?",
            default=False
        )
    else:
        final_stop = args.final_stop == "yes"

    # Optional end-point drift correction under the explicit zero-final-velocity
    # assumption. This is a linear drift correction, not a physical speed sensor.
    if final_stop:
        duration = float(time_s[-1] - time_s[0])
        if duration > 0:
            drift_slope = velocity_raw[-1] / duration
            velocity_used = velocity_raw - drift_slope * (time_s - time_s[0])
            final_stop_applied = True

    # Distance from the chosen speed estimate.
    distance_m = np.zeros_like(velocity_used)
    distance_m[1:] = np.cumsum(
        0.5 * (velocity_used[:-1] + velocity_used[1:]) * np.diff(time_s)
    )

    velocity_kmh = velocity_used * 3.6
    distance_abs_m = distance_m - distance_m[0]

    # Positive yaw rates for left/right turn direction. Z+ corresponds to left yaw.
    yaw_dps = gyro_corrected[:, 2]
    yaw_left = np.clip(yaw_dps, 0.0, None)
    yaw_right = np.clip(-yaw_dps, 0.0, None)

    output = path.with_name(path.stem + "_analisis")
    output.mkdir(parents=True, exist_ok=True)

    plots = [
        (acceleration_forward, "Aceleración longitudinal hacia delante",
         "Aceleración (m/s²)", "01_aceleracion_positiva.png", "Aceleración"),
        (braking, "Frenado longitudinal",
         "Magnitud de frenado (m/s²)", "02_frenado_positivo.png", "Frenado"),
        (left, "Aceleración lateral hacia la izquierda",
         "Magnitud izquierda (m/s²)", "03_izquierda_positiva.png", "Izquierda"),
        (right, "Aceleración lateral hacia la derecha",
         "Magnitud derecha (m/s²)", "04_derecha_positiva.png", "Derecha"),
    ]
    for values, title, ylabel, filename, label in plots:
        save_line_plot(time_s, values, title, ylabel, output / filename, label)

    save_signed_plot(
        time_s,
        [("Velocidad estimada", velocity_kmh)],
        "Velocidad longitudinal estimada por integración inercial",
        "Velocidad (km/h)",
        output / "05_velocidad_estimada_tiempo.png"
    )
    save_signed_plot(
        distance_abs_m,
        [("Velocidad estimada", velocity_kmh)],
        "Telemetría estilo circuito — velocidad frente a distancia estimada",
        "Velocidad (km/h)",
        output / "06_velocidad_vs_distancia.png"
    )
    save_signed_plot(
        time_s,
        [("Distancia estimada", distance_abs_m)],
        "Distancia longitudinal estimada",
        "Distancia (m)",
        output / "07_distancia_estimada.png"
    )
    save_signed_plot(
        time_s,
        [
            ("Pitch — Gyro X", gyro_corrected[:, 0]),
            ("Roll — Gyro Y", gyro_corrected[:, 1]),
            ("Yaw — Gyro Z", gyro_corrected[:, 2]),
        ],
        "Velocidades angulares — ITG3205",
        "Velocidad angular (°/s)",
        output / "08_pitch_roll_yaw.png"
    )
    save_signed_plot(
        time_s,
        [("Yaw izquierda (+)", yaw_left), ("Yaw derecha (+)", yaw_right)],
        "Rotación de guiñada — izquierda y derecha",
        "Magnitud de yaw (°/s)",
        output / "09_yaw_izquierda_derecha.png"
    )

    channels = {
        "Aceleración hacia delante": acceleration_forward,
        "Frenado": braking,
        "Aceleración lateral izquierda": left,
        "Aceleración lateral derecha": right,
        "Yaw izquierda": yaw_left,
        "Yaw derecha": yaw_right,
    }
    stats = {
        name: positive_channel_stats(time_s, values, args.threshold)
        for name, values in channels.items()
    }

    # Data quality: missing sequence numbers after ordering and de-duplication.
    sample_sorted = sample
    missing = sum(
        max(0, int(sample_sorted[i] - sample_sorted[i - 1] - 1))
        for i in range(1, len(sample_sorted))
        if sample_sorted[i] > sample_sorted[i - 1]
    )

    csv_path = output / "datos_procesados.csv"
    with csv_path.open("w", newline="", encoding="utf-8-sig") as file:
        writer = csv.writer(file)
        writer.writerow([
            "time_s", "sample",
            "linear_ax_ms2", "linear_ay_ms2", "linear_az_ms2",
            "gravity_ax_mg", "gravity_ay_mg", "gravity_az_mg",
            "acceleration_forward_positive_ms2", "braking_positive_ms2",
            "left_positive_ms2", "right_positive_ms2",
            "velocity_estimated_ms", "velocity_estimated_kmh",
            "distance_estimated_m",
            "pitch_rate_deg_s", "roll_rate_deg_s", "yaw_rate_deg_s",
        ])
        for i in range(len(records)):
            writer.writerow([
                f"{time_s[i]:.6f}", int(sample[i]),
                *[f"{v:.6f}" for v in linear_smooth[i]],
                *[f"{v:.3f}" for v in gravity_mg[i]],
                f"{acceleration_forward[i]:.6f}",
                f"{braking[i]:.6f}",
                f"{left[i]:.6f}",
                f"{right[i]:.6f}",
                f"{velocity_used[i]:.6f}",
                f"{velocity_kmh[i]:.6f}",
                f"{distance_abs_m[i]:.6f}",
                *[f"{v:.6f}" for v in gyro_corrected[i]],
            ])

    report = output / "estadisticas.txt"
    with report.open("w", encoding="utf-8") as file:
        file.write("VEHICLE TELEMETRY — REPORTE AUTOMÁTICO\n")
        file.write("=" * 58 + "\n")
        file.write(f"Archivo: {path.name}\n")
        file.write(f"Muestras únicas procesadas: {len(records)}\n")
        file.write(f"Duración: {time_s[-1]:.3f} s\n")
        file.write(f"Frecuencia estimada: {fs:.3f} Hz\n")
        file.write(f"Intervalo mediano: {median_dt * 1000:.3f} ms\n")
        file.write(f"Líneas IMU inválidas: {quality['malformed']}\n")
        file.write(f"Muestras duplicadas eliminadas: {quality['duplicates']}\n")
        file.write(f"Descensos de índice detectados: {quality['out_of_order']}\n")
        file.write(f"Saltos de muestra estimados: {missing}\n")
        file.write(f"Timestamps no crecientes eliminados: {removed_time}\n\n")

        file.write("REFERENCIA INICIAL (reposo supuesto)\n")
        file.write(
            f"Acelerómetro X/Y/Z: {accel_reference[0]:.2f}, "
            f"{accel_reference[1]:.2f}, {accel_reference[2]:.2f} mg\n"
        )
        file.write(
            f"Sesgo giroscopio X/Y/Z: {gyro_bias[0]:.4f}, "
            f"{gyro_bias[1]:.4f}, {gyro_bias[2]:.4f} °/s\n"
        )
        file.write(f"Magnitud gravedad inicial: {np.linalg.norm(accel_reference):.2f} mg\n")
        file.write(f"Suavizado: {args.smooth:.3f} s ({window} muestras)\n")
        file.write(f"Umbral de integración: {args.threshold:.3f} m/s²\n\n")

        file.write("CANALES DE DINÁMICA VEHICULAR\n")
        for name, result in stats.items():
            file.write(f"\n{name}\n")
            file.write(f"  Pico: {result['peak']:.4f}\n")
            file.write(f"  Tiempo del pico: {result['peak_time']:.3f} s\n")
            file.write(f"  Media sobre umbral: {result['mean_active']:.4f}\n")
            file.write(f"  RMS: {result['rms']:.4f}\n")
            file.write(f"  Duración sobre umbral: {result['duration_active']:.3f} s\n")

        file.write("\nVELOCIDAD Y DISTANCIA ESTIMADAS\n")
        file.write(f"Velocidad final estimada: {velocity_kmh[-1]:.3f} km/h\n")
        file.write(f"Velocidad máxima estimada: {np.max(velocity_kmh):.3f} km/h\n")
        file.write(f"Velocidad mínima estimada: {np.min(velocity_kmh):.3f} km/h\n")
        file.write(f"Distancia neta estimada: {distance_abs_m[-1]:.3f} m\n")
        file.write(
            "Corrección de deriva por reposo final: "
            + ("APLICADA (asunción de velocidad final cero)\n"
               if final_stop_applied else "NO APLICADA\n")
        )

        file.write("\nNOTAS Y LIMITACIONES\n")
        file.write(
            "- La compensación de gravedad propaga el vector inicial mediante el "
            "giroscopio. El error de sesgo y la deriva angular afectan el resultado.\n"
        )
        file.write(
            "- La velocidad y distancia se obtienen integrando aceleración. "
            "Sin GPS/OBD o una referencia externa, la deriva puede crecer con el tiempo.\n"
        )
        file.write(
            "- Si se aplicó corrección por reposo final, se asumió explícitamente "
            "que el vehículo terminó detenido. Si esa condición no se cumplió, "
            "la velocidad corregida no es válida.\n"
        )
        file.write(
            "- El GY-81 es un IMU de 6 grados de libertad. No mide directamente "
            "velocidad, distancia, pedal de acelerador ni presión de freno.\n"
        )

    print("\nANÁLISIS TERMINADO")
    print(f"Archivo procesado: {path.name}")
    print(f"Muestras: {len(records)} | Duración: {time_s[-1]:.2f} s | Fs: {fs:.2f} Hz")
    print("\nPicos de dinámica:")
    for name in channels:
        result = stats[name]
        unit = "°/s" if name.startswith("Yaw") else "m/s²"
        print(f"  {name}: {result['peak']:.3f} {unit} en {result['peak_time']:.2f} s")
    print("\nEstimación inercial (no validada con referencia externa):")
    print(f"  Velocidad máxima: {np.max(velocity_kmh):.2f} km/h")
    print(f"  Velocidad final: {velocity_kmh[-1]:.2f} km/h")
    print(f"  Distancia neta: {distance_abs_m[-1]:.2f} m")
    print(f"\nResultados guardados en:\n{output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
VEHICLE TELEMETRY — Captura, análisis y detección de maniobras.

Compatible con VEHICLE_TELEMETRY_FIRMWARE_REV1 + GNSS NEO-6M.
Conserva IMU_DATA de 15 campos y admite GPS_DATA de 11 campos:
GPS_DATA,timestamp_us,fix,lat_e7,lon_e7,speed_centi_kmh,course_centi_deg,
satellites,hdop_centi,utc_time,utc_date

El GPS es asincrono y se analiza a su frecuencia real; no se interpola a 100 Hz.
"""
from __future__ import annotations

import csv
import json
import math
import queue
import statistics
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path
import tkinter as tk
from tkinter import ttk, filedialog, messagebox

import numpy as np
import serial
from serial.tools import list_ports

import matplotlib
matplotlib.use("TkAgg")
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure

G = 9.80665
BAUD_RATE = 115200
EXPECTED_FIELDS = 15
EXPECTED_GPS_FIELDS = 11
BASELINE_SECONDS_DEFAULT = 4.0
SMOOTH_SECONDS_DEFAULT = 0.21
INTEGRATION_THRESHOLD_DEFAULT = 0.12
LIVE_WINDOW_SECONDS = 20.0
SAMPLE_PERIOD_S = 0.010  # 100 Hz configurados en el firmware
EVENT_MIN_DURATION = {"longitudinal": 0.35, "lateral": 0.35, "yaw": 0.35}
EVENT_MERGE_GAP = {"longitudinal": 0.16, "lateral": 0.18, "yaw": 0.16}
EVENT_FLOORS = {"longitudinal": 0.40, "lateral": 0.22, "yaw": 1.80}

FIELD_NAMES = [
    "sample", "timestamp_us", "ax_raw", "ay_raw", "az_raw",
    "ax_mg", "ay_mg", "az_mg", "gx_raw", "gy_raw", "gz_raw",
    "gx_mdps", "gy_mdps", "gz_mdps",
]


def parse_imu_line(line: str) -> dict | None:
    """Parsea una línea IMU_DATA; ignora cabeceras, CLI y mensajes de arranque."""
    if not line.startswith("IMU_DATA,"):
        return None
    parts = line.strip().split(",")
    if len(parts) != EXPECTED_FIELDS:
        return None
    if parts[1].strip().lower() in {"muestra", "sample"}:
        return None
    try:
        values = [int(value.strip()) for value in parts[1:]]
    except ValueError:
        return None
    return dict(zip(FIELD_NAMES, values))


GPS_FIELD_NAMES = [
    "timestamp_us", "fix", "latitude_e7", "longitude_e7",
    "speed_centi_kmh", "course_centi_deg", "satellites", "hdop_centi",
    "utc_time", "utc_date",
]


def parse_gps_line(line: str) -> dict | None:
    """Decodifica una fila GPS_DATA emitida por gps_service.c."""
    if not line.startswith("GPS_DATA,"):
        return None
    parts = line.strip().split(",")
    if len(parts) != EXPECTED_GPS_FIELDS:
        return None
    try:
        numeric = [int(value.strip()) for value in parts[1:9]]
    except ValueError:
        return None
    record = dict(zip(GPS_FIELD_NAMES[:8], numeric))
    record["utc_time"] = parts[9].strip()
    record["utc_date"] = parts[10].strip()
    record["latitude_deg"] = record["latitude_e7"] / 10_000_000.0
    record["longitude_deg"] = record["longitude_e7"] / 10_000_000.0
    record["speed_kmh"] = record["speed_centi_kmh"] / 100.0
    record["course_deg"] = record["course_centi_deg"] / 100.0
    record["hdop"] = record["hdop_centi"] / 100.0
    return record


def load_gps_log(path: Path):
    """Carga GPS_DATA conservando muestras con y sin fix para diagnóstico."""
    records = []
    malformed = 0
    lines = 0
    with path.open("r", encoding="utf-8-sig", errors="replace") as file:
        for line in file:
            if not line.startswith("GPS_DATA,"):
                continue
            lines += 1
            record = parse_gps_line(line)
            if record is None:
                malformed += 1
            else:
                records.append(record)
    records.sort(key=lambda item: item["timestamp_us"])
    return records, {"gps_lines": lines, "gps_malformed": malformed}


def _gps_local_xy(records):
    """Proyección local equirectangular (metros) relativa al primer fix válido."""
    if not records:
        return np.array([]), np.array([])
    radius_m = 6371000.0
    lat0 = math.radians(records[0]["latitude_deg"])
    lon0 = math.radians(records[0]["longitude_deg"])
    east = np.array([
        radius_m * (math.radians(r["longitude_deg"]) - lon0) * math.cos(lat0)
        for r in records
    ], dtype=float)
    north = np.array([
        radius_m * (math.radians(r["latitude_deg"]) - lat0)
        for r in records
    ], dtype=float)
    return east, north


def _haversine_distance_m(lat1, lon1, lat2, lon2):
    radius_m = 6371000.0
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp = math.radians(lat2 - lat1)
    dl = math.radians(lon2 - lon1)
    a = math.sin(dp / 2.0) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2.0) ** 2
    return 2.0 * radius_m * math.asin(min(1.0, math.sqrt(a)))


class SerialCaptureWorker(threading.Thread):
    """Mantiene COM abierto y registra solo entre TRIP_BUTTON START/STOP."""
    def __init__(self, port: str, capture_dir: Path, output_queue: queue.Queue,
                 stop_event: threading.Event, command_queue: queue.Queue):
        super().__init__(daemon=True)
        self.port = port
        self.capture_dir = capture_dir
        self.output_queue = output_queue
        self.stop_event = stop_event
        self.command_queue = command_queue
        self.serial_handle = None
        self.log_handle = None
        self.logfile = None
        self.trip_active = False
        self.trip_start_local = None
        self.trip_start_monotonic = None
        self.write_lock = threading.Lock()

    def _start_trip(self, source: str):
        if self.trip_active:
            return

        self.capture_dir.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        self.logfile = self.capture_dir / f"vehicle_trip_{stamp}_{self.port}.log"
        self.trip_start_local = datetime.now().astimezone().isoformat(timespec="seconds")
        self.trip_start_monotonic = time.monotonic()
        self.trip_active = True
        self.log_handle = self.logfile.open("w", encoding="utf-8", newline="")
        self.log_handle.write("# VEHICLE TELEMETRY — captura IMU + GNSS\n")
        self.log_handle.write(f"# TRIP_START_LOCAL={self.trip_start_local}\n")
        self.log_handle.write("# TRIP_TIMER_SOURCE=Python time.monotonic\n")
        self.log_handle.write(f"# SERIAL_PORT={self.port}; BAUD={BAUD_RATE}\n")
        self.log_handle.write(f"# TRIP_START_SOURCE={source}\n")
        self.log_handle.flush()
        self.output_queue.put(("trip_started", {
            "path": str(self.logfile),
            "start_local": self.trip_start_local,
            "start_monotonic": self.trip_start_monotonic,
            "source": source,
        }))

    def _write_log_line(self, line: str):
        if self.log_handle is not None:
            self.log_handle.write(line + "\n")

    def _finish_trip(self, source: str):
        if not self.trip_active:
            return

        end_local = datetime.now().astimezone().isoformat(timespec="seconds")
        duration_s = max(0.0, time.monotonic() - self.trip_start_monotonic)
        path = self.logfile
        if self.log_handle is not None:
            self.log_handle.write(f"# TRIP_END_LOCAL={end_local}\n")
            self.log_handle.write(f"# TRIP_DURATION_SECONDS={duration_s:.3f}\n")
            self.log_handle.write(f"# TRIP_END_SOURCE={source}\n")
            self.log_handle.flush()
            self.log_handle.close()
            self.log_handle = None

        self.trip_active = False
        self.output_queue.put(("trip_finished", {
            "path": str(path),
            "end_local": end_local,
            "duration_s": duration_s,
            "source": source,
        }))

    def _send_cli(self, command: str):
        if self.serial_handle is None:
            return
        with self.write_lock:
            self.serial_handle.write((command.strip() + "\n").encode("ascii", errors="ignore"))
            self.serial_handle.flush()
        self.output_queue.put(("sent_command", command))

    def run(self):
        try:
            self.serial_handle = serial.Serial(
                port=self.port,
                baudrate=BAUD_RATE,
                timeout=0.12,
                write_timeout=0.5,
            )
            try:
                self.serial_handle.dtr = False
                self.serial_handle.rts = False
            except Exception:
                pass

            self.output_queue.put(("connected", self.port))
            status_requested = False

            while not self.stop_event.is_set():
                # Procesa ordenes de interfaz; la lectura serie nunca espera la cola.
                while True:
                    try:
                        command = self.command_queue.get_nowait()
                    except queue.Empty:
                        break

                    try:
                        if command == "__APP_START_TRIP__":
                            self._send_cli("TRIP_START")
                        elif command == "__APP_STOP_TRIP__":
                            self._send_cli("TRIP_STOP")
                        else:
                            self._send_cli(str(command))
                    except Exception as exc:
                        self.output_queue.put(("error", f"No se pudo enviar el comando: {exc}"))

                raw = self.serial_handle.readline()
                if not raw:
                    continue

                line = raw.decode("utf-8", errors="replace").rstrip("\r\n")

                if line.startswith("TRIP_BUTTON,READY,"):
                    self.output_queue.put(("button_ready", line))
                    if not status_requested:
                        self._send_cli("TRIP_STATUS")
                        status_requested = True
                    continue

                if line.startswith("TRIP_BUTTON,START"):
                    source = line.split(",")[2] if len(line.split(",")) > 2 else "BUTTON"
                    self._start_trip(source)
                    self._write_log_line(line)
                    continue

                if line.startswith("TRIP_BUTTON,STOP"):
                    self._write_log_line(line)
                    source = line.split(",")[2] if len(line.split(",")) > 2 else "BUTTON"
                    self._finish_trip(source)
                    continue

                if line.startswith("TRIP_BUTTON,STATE,"):
                    state = line.rsplit(",", 1)[-1].strip().upper()
                    if state == "ACTIVE" and not self.trip_active:
                        # Recupera el estado logico si la app se conecto despues del ESP32.
                        self._start_trip("SYNC_ON_CONNECT")
                    self.output_queue.put(("button_state", state))
                    continue

                if self.trip_active:
                    self._write_log_line(line)
                    record = parse_imu_line(line)
                    if record is not None:
                        self.output_queue.put(("sample", record))
                    elif line.startswith("IMU_DATA,") and not line.lower().startswith("imu_data,muestra,"):
                        self.output_queue.put(("malformed", line))

                    gps_record = parse_gps_line(line)
                    if gps_record is not None:
                        self.output_queue.put(("gps", gps_record))
                    elif line.startswith("GPS_DATA,"):
                        self.output_queue.put(("gps_malformed", line))

        except serial.SerialException as exc:
            self.output_queue.put(("error", f"No se pudo abrir/leer {self.port}: {exc}"))
        except Exception as exc:
            self.output_queue.put(("error", f"Error en conexion serial: {exc}"))
        finally:
            if self.trip_active:
                # Al cerrar la app, devuelve tambien el estado del firmware a reposo.
                try:
                    if self.serial_handle is not None and self.serial_handle.is_open:
                        self._send_cli("TRIP_STOP")
                except Exception:
                    pass
                self._finish_trip("APP_DISCONNECT")
            if self.serial_handle is not None:
                try:
                    self.serial_handle.close()
                except Exception:
                    pass
            self.output_queue.put(("disconnected", self.port))


class LiveGravityProcessor:
    """Procesamiento incremental para las curvas en vivo tras 4 s de reposo."""
    def __init__(self, baseline_seconds: float = BASELINE_SECONDS_DEFAULT):
        self.baseline_seconds = baseline_seconds
        self.records: list[dict] = []
        self.times: list[float] = []
        self.forward: list[float] = []
        self.braking: list[float] = []
        self.left: list[float] = []
        self.right: list[float] = []
        self.yaw_left: list[float] = []
        self.yaw_right: list[float] = []
        self.longitudinal_signed: list[float] = []
        self.lateral_signed: list[float] = []
        self.yaw_signed: list[float] = []
        self.pitch_rate: list[float] = []
        self.roll_rate: list[float] = []
        self.baseline_ready = False
        self.baseline_reference = None
        self.gyro_bias = None
        self.gravity_current = None
        self.processed_index = 0
        self.warning = "Esperando muestras; mantener el vehículo detenido al inicio."

    def add_record(self, record: dict):
        self.records.append(record)
        if not self.records:
            return
        t0 = self.records[0]["timestamp_us"]
        now_t = (record["timestamp_us"] - t0) / 1_000_000.0
        self.times.append(now_t)

        if not self.baseline_ready and now_t >= self.baseline_seconds:
            baseline_indices = [i for i, t in enumerate(self.times) if 0 <= t < self.baseline_seconds]
            if len(baseline_indices) < 50:
                self.warning = "No hay suficientes muestras para la referencia inicial."
                return
            acc_ref = np.mean([
                [self.records[i]["ax_mg"], self.records[i]["ay_mg"], self.records[i]["az_mg"]]
                for i in baseline_indices
            ], axis=0)
            gyro_bias = np.mean([
                [self.records[i]["gx_mdps"], self.records[i]["gy_mdps"], self.records[i]["gz_mdps"]]
                for i in baseline_indices
            ], axis=0) / 1000.0
            gravity_norm = float(np.linalg.norm(acc_ref))
            if not 700 <= gravity_norm <= 1300:
                self.warning = f"Referencia inicial no válida ({gravity_norm:.0f} mg). Revisa que el vehículo esté quieto."
                return
            self.baseline_reference = acc_ref
            self.gyro_bias = gyro_bias
            self.gravity_current = acc_ref.astype(float)
            self.baseline_ready = True
            self.warning = "Referencia inicial establecida; dinámica estimada en vivo."
            # Procesar todas las muestras acumuladas, incluyendo la referencia.
            self.processed_index = 0

        if self.baseline_ready:
            self._process_pending()

    def _process_pending(self):
        while self.processed_index < len(self.records):
            i = self.processed_index
            rec = self.records[i]
            accel = np.array([rec["ax_mg"], rec["ay_mg"], rec["az_mg"]], dtype=float)
            gyro = np.array([rec["gx_mdps"], rec["gy_mdps"], rec["gz_mdps"]], dtype=float) / 1000.0
            if i > 0:
                prev = self.records[i - 1]
                dt = (rec["timestamp_us"] - prev["timestamp_us"]) / 1_000_000.0
                if 0 < dt <= 0.1:
                    prev_gyro = np.array([prev["gx_mdps"], prev["gy_mdps"], prev["gz_mdps"]], dtype=float) / 1000.0
                    omega = np.deg2rad(0.5 * ((prev_gyro - self.gyro_bias) + (gyro - self.gyro_bias)))
                    updated = self.gravity_current - np.cross(omega, self.gravity_current) * dt
                    norm = float(np.linalg.norm(updated))
                    ref_norm = float(np.linalg.norm(self.baseline_reference))
                    if norm > 1e-9:
                        updated *= ref_norm / norm
                    self.gravity_current = updated
            linear = accel - self.gravity_current
            linear_ms2 = linear * (G / 1000.0)
            long_forward = -linear_ms2[1]
            lateral_left = linear_ms2[0]
            gyro_corrected = gyro - self.gyro_bias
            self.longitudinal_signed.append(float(long_forward))
            self.lateral_signed.append(float(lateral_left))
            self.yaw_signed.append(float(gyro_corrected[2]))
            self.pitch_rate.append(float(gyro_corrected[0]))
            self.roll_rate.append(float(gyro_corrected[1]))
            self.forward.append(max(0.0, long_forward))
            self.braking.append(max(0.0, -long_forward))
            self.left.append(max(0.0, lateral_left))
            self.right.append(max(0.0, -lateral_left))
            self.yaw_left.append(max(0.0, gyro_corrected[2]))
            self.yaw_right.append(max(0.0, -gyro_corrected[2]))
            self.processed_index += 1


# ------------------------------- OFFLINE ANALYSIS -------------------------------

def load_log(path: Path):
    records = []
    counters = {"imu_lines": 0, "malformed": 0, "duplicates": 0,
                "out_of_order": 0, "non_increasing_time": 0}
    with path.open("r", encoding="utf-8-sig", errors="replace") as file:
        for line in file:
            if not line.startswith("IMU_DATA,"):
                continue
            counters["imu_lines"] += 1
            parts = line.strip().split(",")
            if len(parts) != EXPECTED_FIELDS or parts[1].strip().lower() in {"muestra", "sample"}:
                if parts[1:2] and parts[1].strip().lower() in {"muestra", "sample"}:
                    continue
                counters["malformed"] += 1
                continue
            try:
                values = [int(value.strip()) for value in parts[1:]]
            except ValueError:
                counters["malformed"] += 1
                continue
            records.append(dict(zip(FIELD_NAMES, values)))

    if not records:
        raise ValueError("No se encontraron muestras IMU_DATA válidas.")

    # Quitar repeticiones exactas; admitir reinicio del contador si cambia timestamp.
    unique = []
    seen_pairs = set()
    for rec in records:
        key = (rec["sample"], rec["timestamp_us"])
        if key in seen_pairs:
            counters["duplicates"] += 1
            continue
        seen_pairs.add(key)
        unique.append(rec)
    counters["out_of_order"] = sum(
        1 for i in range(1, len(unique))
        if unique[i]["sample"] < unique[i - 1]["sample"]
    )
    unique.sort(key=lambda r: r["timestamp_us"])
    clean = []
    last_timestamp = None
    for rec in unique:
        if last_timestamp is not None and rec["timestamp_us"] <= last_timestamp:
            counters["non_increasing_time"] += 1
            continue
        clean.append(rec)
        last_timestamp = rec["timestamp_us"]
    if len(clean) < 50:
        raise ValueError(f"Solo hay {len(clean)} muestras válidas; se requieren al menos 50.")
    return clean, counters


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
    if len(acceleration) > 1:
        dt = np.diff(time_s)
        velocity[1:] = np.cumsum(0.5 * (acceleration[:-1] + acceleration[1:]) * dt)
    return velocity


def gravity_compensation(time_s, accel_mg, gyro_dps, baseline_seconds):
    baseline_idx = np.flatnonzero(time_s < baseline_seconds)
    if len(baseline_idx) < 50:
        raise ValueError(
            f"No hay suficientes muestras en los primeros {baseline_seconds:g} s. "
            "La captura debe comenzar con el vehículo detenido."
        )
    accel_reference = np.mean(accel_mg[baseline_idx], axis=0)
    gyro_bias = np.mean(gyro_dps[baseline_idx], axis=0)
    gravity_norm = float(np.linalg.norm(accel_reference))
    if not 700 <= gravity_norm <= 1300:
        raise ValueError(
            f"La referencia inicial tiene magnitud {gravity_norm:.1f} mg; "
            "no parece una condición estática cercana a 1 g."
        )
    gravity = np.zeros_like(accel_mg, dtype=float)
    gravity[0] = accel_reference
    for i in range(1, len(time_s)):
        dt = float(time_s[i] - time_s[i - 1])
        if dt <= 0 or dt > 0.1:
            gravity[i] = gravity[i - 1]
            continue
        omega = 0.5 * (gyro_dps[i - 1] + gyro_dps[i] - 2.0 * gyro_bias)
        omega_rad = np.deg2rad(omega)
        updated = gravity[i - 1] - np.cross(omega_rad, gravity[i - 1]) * dt
        norm = float(np.linalg.norm(updated))
        if norm > 1e-9:
            updated *= gravity_norm / norm
        gravity[i] = updated
    return accel_mg - gravity, gravity, accel_reference, gyro_bias


def channel_stats(time_s, values, threshold):
    values = np.asarray(values, dtype=float)
    idx = int(np.argmax(np.abs(values)))
    active = np.abs(values) > threshold
    dt = float(np.median(np.diff(time_s))) if len(time_s) > 1 else 0.0
    return {
        "peak": float(values[idx]),
        "peak_abs": float(abs(values[idx])),
        "peak_time": float(time_s[idx]),
        "mean_active": float(np.mean(np.abs(values[active]))) if np.any(active) else 0.0,
        "rms": float(np.sqrt(np.mean(values ** 2))),
        "duration_active": float(np.sum(active) * dt),
    }


def robust_noise_sigma(values: np.ndarray) -> float:
    """Estimación robusta del ruido usando MAD, resistente a algunos impulsos."""
    values = np.asarray(values, dtype=float)
    if values.size == 0:
        return 0.0
    med = float(np.median(values))
    return float(1.4826 * np.median(np.abs(values - med)))


def hysteresis_segments(time_s, signal, enter_threshold, exit_threshold,
                         min_duration, merge_gap):
    """Devuelve segmentos [inicio, fin] para una señal direccional no negativa."""
    signal = np.asarray(signal, dtype=float)
    raw = []
    active = False
    start = 0
    for i, value in enumerate(signal):
        if not active and value >= enter_threshold:
            active = True
            start = i
        elif active and value < exit_threshold:
            raw.append([start, i - 1])
            active = False
    if active:
        raw.append([start, len(signal) - 1])

    if not raw:
        return []

    # Une interrupciones cortas para no fragmentar una sola maniobra.
    merged = [raw[0]]
    for a, b in raw[1:]:
        prev = merged[-1]
        gap = float(time_s[a] - time_s[prev[1]])
        if gap <= merge_gap:
            prev[1] = b
        else:
            merged.append([a, b])

    result = []
    for a, b in merged:
        duration = float(time_s[b] - time_s[a])
        if duration < min_duration:
            continue
        peak_i = a + int(np.argmax(signal[a:b + 1]))
        result.append((a, b, peak_i))
    return result


def combine_turn_events(raw_events, thresholds):
    """Fusiona evidencia lateral y de yaw en una sola maniobra por dirección."""
    final_events = [e.copy() for e in raw_events if e["family"] == "longitudinal"]
    candidates = [e for e in raw_events if e["family"] in {"lateral", "yaw"}]
    direction_labels = {"Giro izquierda": "left", "Guiñada izquierda": "left",
                        "Giro derecha": "right", "Guiñada derecha": "right"}

    for direction, title in (("left", "Giro izquierda"), ("right", "Giro derecha")):
        group = sorted([e for e in candidates if direction_labels.get(e["type"]) == direction],
                       key=lambda e: e["start"])
        clusters = []
        for event in group:
            if not clusters or event["start"] > max(x["end"] for x in clusters[-1]) + 0.70:
                clusters.append([event])
            else:
                clusters[-1].append(event)
        for cluster in clusters:
            families = sorted({e["family"] for e in cluster})
            start = min(e["start"] for e in cluster)
            end = max(e["end"] for e in cluster)
            peak_by_family = {}
            for family in families:
                same = [e for e in cluster if e["family"] == family]
                peak_by_family[family] = max(same, key=lambda e: e["peak_abs"])
            # Pico representativo: el que más supera su propio umbral de entrada.
            dominant = max(cluster, key=lambda e: e["peak_abs"] / max(e["threshold_enter"], 1e-9))
            lateral_peak = peak_by_family.get("lateral")
            yaw_peak = peak_by_family.get("yaw")
            parts = []
            if lateral_peak:
                parts.append(f"lateral {lateral_peak['peak_abs']:.2f} m/s²")
            if yaw_peak:
                parts.append(f"yaw {yaw_peak['peak_abs']:.2f} °/s")
            final_events.append({
                "type": title,
                "family": "turn_" + direction,
                "families": families,
                "start": start,
                "end": end,
                "duration": end - start,
                "peak_time": dominant["peak_time"],
                "peak_value": dominant["peak_value"],
                "peak_abs": dominant["peak_abs"],
                "mean_abs": float(np.mean([e["mean_abs"] for e in cluster])),
                "threshold_enter": dominant["threshold_enter"],
                "unit": dominant["unit"],
                "peak_by_family": peak_by_family,
                "peak_label": " | ".join(parts) if parts else f"{dominant['peak_abs']:.2f} {dominant['unit']}",
            })
    for event in final_events:
        event.setdefault("families", [event["family"]])
        event.setdefault("peak_by_family", {event["family"]: event})
        event.setdefault("peak_label", f"{event['peak_abs']:.2f} {event['unit']}")
    final_events.sort(key=lambda e: (e["start"], e["end"]))
    for i, event in enumerate(final_events, 1):
        event["id"] = f"E{i:02d}"
    return final_events


def detect_events(time_s, longitudinal, lateral, yaw, baseline_seconds=BASELINE_SECONDS_DEFAULT):
    """Detecta maniobras con umbrales adaptativos, histéresis y duración mínima."""
    time_s = np.asarray(time_s, dtype=float)
    base = time_s < baseline_seconds
    if np.count_nonzero(base) < 50:
        base = np.arange(len(time_s)) < min(len(time_s), 400)

    definitions = [
        ("Aceleración", "longitudinal", np.asarray(longitudinal), +1, "m/s²"),
        ("Frenado", "longitudinal", np.asarray(longitudinal), -1, "m/s²"),
        ("Giro izquierda", "lateral", np.asarray(lateral), +1, "m/s²"),
        ("Giro derecha", "lateral", np.asarray(lateral), -1, "m/s²"),
        ("Guiñada izquierda", "yaw", np.asarray(yaw), +1, "°/s"),
        ("Guiñada derecha", "yaw", np.asarray(yaw), -1, "°/s"),
    ]
    events = []
    thresholds = {}
    for label, family, signed, direction, unit in definitions:
        baseline_values = signed[base]
        baseline_median = float(np.median(baseline_values)) if len(baseline_values) else 0.0
        centered = signed - baseline_median
        sigma = robust_noise_sigma(centered[base])
        floor = EVENT_FLOORS[family]
        enter = max(floor, 6.0 * sigma)
        leave = max(floor * 0.48, 3.0 * sigma)
        thresholds[label] = {"enter": enter, "exit": leave, "noise_sigma": sigma,
                             "baseline_median": baseline_median, "unit": unit}
        directional = np.clip(direction * centered, 0.0, None)
        segments = hysteresis_segments(
            time_s, directional, enter, leave,
            EVENT_MIN_DURATION[family], EVENT_MERGE_GAP[family]
        )
        for a, b, peak_i in segments:
            events.append({
                "type": label,
                "family": family,
                "start": float(time_s[a]),
                "end": float(time_s[b]),
                "duration": float(time_s[b] - time_s[a]),
                "peak_time": float(time_s[peak_i]),
                "peak_value": float(centered[peak_i]),
                "peak_abs": float(abs(centered[peak_i])),
                "mean_abs": float(np.mean(directional[a:b + 1])),
                "threshold_enter": float(enter),
                "unit": unit,
            })
    events = combine_turn_events(events, thresholds)
    return events, thresholds


def mark_events(ax, events, family):
    relevant = [e for e in events if family in e.get("families", [e.get("family")])]
    for event in relevant:
        ax.axvspan(event["start"], event["end"], color="0.5", alpha=0.08, linewidth=0)
        peak = event.get("peak_by_family", {}).get(family, event)
        ax.axvline(peak["peak_time"], color="0.25", alpha=0.35, linewidth=0.7, linestyle=":")
        # Limita etiquetas en gráficas con muchos eventos; la tabla conserva todos.
        if len(relevant) <= 12:
            ax.annotate(event["id"], (peak["peak_time"], peak["peak_value"]),
                        xytext=(2, 6), textcoords="offset points", fontsize=7,
                        color="0.2", rotation=30, clip_on=True)


def save_signed_pair(time_s, signed, positive_label, negative_label, positive_color,
                     negative_color, title, ylabel, destination, events, family):
    import matplotlib.pyplot as plt
    signed = np.asarray(signed, dtype=float)
    positive = np.where(signed >= 0, signed, np.nan)
    negative = np.where(signed < 0, signed, np.nan)
    fig, ax = plt.subplots(figsize=(13, 5.4))
    ax.plot(time_s, positive, color=positive_color, linewidth=1.05, label=positive_label)
    ax.plot(time_s, negative, color=negative_color, linewidth=1.05, label=negative_label)
    ax.axhline(0, color="black", linewidth=0.9)
    mark_events(ax, events, family)
    ax.set_title(title)
    ax.set_xlabel("Tiempo (s)")
    ax.set_ylabel(ylabel)
    ax.grid(True, alpha=0.25)
    ax.legend(loc="upper right")
    fig.tight_layout()
    fig.savefig(destination, dpi=170, bbox_inches="tight")
    plt.close(fig)


def save_analysis_plot(time_s, series, title, ylabel, destination, positive=False,
                       xlabel="Tiempo (s)", events=None, family=None):
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(12.5, 5.2))
    for label, values in series:
        ax.plot(time_s, values, linewidth=1.05, label=label)
    if not positive:
        ax.axhline(0, color="black", linestyle="--", linewidth=0.7)
    if events and family:
        mark_events(ax, events, family)
    ax.set_title(title)
    ax.set_xlabel(xlabel)
    ax.set_ylabel(ylabel)
    ax.grid(True, alpha=0.27)
    ax.legend(loc="best")
    fig.tight_layout()
    fig.savefig(destination, dpi=170, bbox_inches="tight")
    plt.close(fig)


def save_event_timeline(events, destination):
    import matplotlib.pyplot as plt
    labels = ["Aceleración", "Frenado", "Giro izquierda", "Giro derecha"]
    colors = {"Aceleración": "#2ca02c", "Frenado": "#d62728",
              "Giro izquierda": "#1f77b4", "Giro derecha": "#ff7f0e"}
    fig, ax = plt.subplots(figsize=(13, 5.4))
    for row, label in enumerate(labels):
        for event in (e for e in events if e["type"] == label):
            ax.barh(row, max(event["duration"], 0.01), left=event["start"], height=0.58,
                    color=colors[label], alpha=0.78)
            ax.text(event["start"], row, event["id"], fontsize=7, va="center", ha="left", color="black")
    ax.set_yticks(range(len(labels)), labels)
    ax.set_xlabel("Tiempo (s)")
    ax.set_title("Cronología automática de maniobras detectadas")
    ax.grid(True, axis="x", alpha=0.25)
    ax.invert_yaxis()
    fig.tight_layout()
    fig.savefig(destination, dpi=170, bbox_inches="tight")
    plt.close(fig)

def save_gps_route_plot(records, east, north, destination):
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(8.5, 7.0))
    if records:
        ax.plot(east, north, linewidth=1.25, marker=".", markersize=3, label="Trayectoria GNSS")
        ax.scatter([east[0]], [north[0]], marker="o", s=55, label="Inicio")
        ax.scatter([east[-1]], [north[-1]], marker="X", s=65, label="Final")
        ax.set_aspect("equal", adjustable="datalim")
        ax.legend()
        ax.set_title("Trayectoria GPS — coordenadas locales")
        ax.set_xlabel("Este relativo (m)")
        ax.set_ylabel("Norte relativo (m)")
    else:
        ax.text(0.5, 0.5, "Esta captura no contiene posiciones GPS válidas", ha="center", va="center",
                transform=ax.transAxes)
        ax.set_title("Trayectoria GPS")
    ax.grid(True, alpha=0.25)
    fig.tight_layout()
    fig.savefig(destination, dpi=170, bbox_inches="tight")
    plt.close(fig)


def save_gps_speed_plot(time_s, inertial_speed_kmh, gps_time_s, gps_speed_kmh, destination):
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(12.5, 5.2))
    ax.plot(time_s, inertial_speed_kmh, linewidth=1.05, label="Velocidad estimada por IMU")
    if len(gps_time_s):
        ax.plot(gps_time_s, gps_speed_kmh, linewidth=1.2, marker=".", markersize=3,
                label="Velocidad GPS (RMC)")
    ax.axhline(0, color="black", linewidth=0.7)
    ax.set_title("Comparación de velocidad: estimación inercial y GPS")
    ax.set_xlabel("Tiempo desde inicio de captura (s)")
    ax.set_ylabel("Velocidad (km/h)")
    ax.grid(True, alpha=0.25)
    ax.legend()
    fig.tight_layout()
    fig.savefig(destination, dpi=170, bbox_inches="tight")
    plt.close(fig)


def read_trip_metadata(path: Path) -> dict:
    """Lee las marcas opcionales del cronometro; LOG historicos siguen siendo validos."""
    metadata = {}
    with path.open("r", encoding="utf-8-sig", errors="replace") as file:
        for line in file:
            if not line.startswith("# TRIP_"):
                continue
            key, separator, value = line[2:].strip().partition("=")
            if separator:
                metadata[key] = value.strip()
    try:
        metadata["TRIP_DURATION_SECONDS"] = float(metadata["TRIP_DURATION_SECONDS"])
    except (KeyError, ValueError):
        metadata.pop("TRIP_DURATION_SECONDS", None)
    return metadata


def analyze_log(path: Path, baseline_seconds=BASELINE_SECONDS_DEFAULT,
                smooth_seconds=SMOOTH_SECONDS_DEFAULT,
                threshold=INTEGRATION_THRESHOLD_DEFAULT, final_stop=False):
    records, quality = load_log(path)
    gps_records, gps_quality = load_gps_log(path)
    trip_metadata = read_trip_metadata(path)
    t0 = records[0]["timestamp_us"]
    time_s = np.array([(r["timestamp_us"] - t0) / 1e6 for r in records], dtype=float)
    sample = np.array([r["sample"] for r in records], dtype=int)
    dt_values = np.diff(time_s)
    keep = np.ones(len(time_s), dtype=bool)
    keep[1:] = dt_values > 0
    removed = int(np.sum(~keep))
    records = [r for r, good in zip(records, keep) if good]
    time_s = time_s[keep]
    sample = sample[keep]
    if len(records) < 50 or time_s[-1] <= 0:
        raise ValueError("La captura no contiene suficientes muestras con tiempo creciente.")

    accel_mg = np.array([[r["ax_mg"], r["ay_mg"], r["az_mg"]] for r in records], dtype=float)
    gyro_dps = np.array([[r["gx_mdps"], r["gy_mdps"], r["gz_mdps"]] for r in records], dtype=float) / 1000.0
    median_dt = float(np.median(np.diff(time_s)))
    fs = 1.0 / median_dt if median_dt > 0 else 0.0
    window = max(1, int(round(smooth_seconds * fs)))
    if window % 2 == 0:
        window += 1

    linear_mg, gravity_mg, accel_reference, gyro_bias = gravity_compensation(
        time_s, accel_mg, gyro_dps, baseline_seconds
    )
    linear_ms2 = linear_mg * (G / 1000.0)
    linear_smooth = np.column_stack([
        moving_average(linear_ms2[:, axis], window) for axis in range(3)
    ])

    # Convención física del montaje: X izquierda+, Y atrás+, Z arriba+.
    # Centrar los canales longitudinal y lateral respecto al reposo inicial.
    longitudinal_forward = -linear_smooth[:, 1]
    lateral_left_signed = linear_smooth[:, 0]
    baseline_mask = time_s < baseline_seconds
    long_zero = float(np.median(longitudinal_forward[baseline_mask]))
    lateral_zero = float(np.median(lateral_left_signed[baseline_mask]))
    longitudinal_signed = longitudinal_forward - long_zero
    lateral_signed = lateral_left_signed - lateral_zero
    acceleration_forward = np.clip(longitudinal_signed, 0.0, None)
    braking = np.clip(-longitudinal_signed, 0.0, None)
    left = np.clip(lateral_signed, 0.0, None)
    right = np.clip(-lateral_signed, 0.0, None)

    long_for_speed = longitudinal_signed.copy()
    long_for_speed[np.abs(long_for_speed) < threshold] = 0.0
    velocity_raw = integrate_trapezoid(time_s, long_for_speed)
    velocity = velocity_raw.copy()
    final_stop_applied = False
    if final_stop:
        duration = float(time_s[-1] - time_s[0])
        if duration > 0:
            velocity = velocity_raw - (velocity_raw[-1] / duration) * (time_s - time_s[0])
            final_stop_applied = True
    distance = np.zeros_like(velocity)
    distance[1:] = np.cumsum(0.5 * (velocity[:-1] + velocity[1:]) * np.diff(time_s))
    velocity_kmh = velocity * 3.6
    distance_m = distance - distance[0]

    gyro_corrected = gyro_dps - gyro_bias
    yaw_signed = gyro_corrected[:, 2]
    yaw_left = np.clip(yaw_signed, 0.0, None)
    yaw_right = np.clip(-yaw_signed, 0.0, None)

    # GNSS es asincrono (habitualmente 1-5 Hz); se conserva su tiempo real.
    gps_valid = [r for r in gps_records if r["fix"] == 1]
    gps_time_all = np.array([(r["timestamp_us"] - t0) / 1e6 for r in gps_records], dtype=float)
    gps_valid_time = np.array([(r["timestamp_us"] - t0) / 1e6 for r in gps_valid], dtype=float)
    gps_speed = np.array([r["speed_kmh"] for r in gps_valid], dtype=float)
    gps_satellites_all = np.array([r["satellites"] for r in gps_records], dtype=float)
    gps_hdop_all = np.array([r["hdop"] for r in gps_records], dtype=float)
    gps_east, gps_north = _gps_local_xy(gps_valid)
    gps_distance_m = 0.0
    for i in range(1, len(gps_valid)):
        gps_distance_m += _haversine_distance_m(
            gps_valid[i - 1]["latitude_deg"], gps_valid[i - 1]["longitude_deg"],
            gps_valid[i]["latitude_deg"], gps_valid[i]["longitude_deg"]
        )

    # Umbrales adaptativos + histéresis para convertir señales en maniobras.
    events, event_thresholds = detect_events(
        time_s, longitudinal_signed, lateral_signed, yaw_signed, baseline_seconds
    )

    output = path.with_name(path.stem + "_analisis")
    output.mkdir(parents=True, exist_ok=True)
    legacy_plots = [
        "01_aceleracion_positiva.png", "02_frenado_positivo.png",
        "03_izquierda_positiva.png", "04_derecha_positiva.png",
        "05_giroscopio_pitch_roll_yaw.png", "08_pitch_roll_yaw.png",
        "09_yaw_izquierda_derecha.png",
    ]
    for old_plot in legacy_plots:
        old_path = output / old_plot
        if old_path.exists():
            old_path.unlink()
    save_signed_pair(time_s, longitudinal_signed, "Aceleración hacia delante (+)",
                     "Frenado (−)", "#2ca02c", "#d62728",
                     "Dinámica longitudinal — aceleración y frenado", "Aceleración longitudinal (m/s²)",
                     output / "01_longitudinal_aceleracion_frenado.png", events, "longitudinal")
    save_signed_pair(time_s, lateral_signed, "Giro/aceleración izquierda (+)",
                     "Giro/aceleración derecha (−)", "#1f77b4", "#ff7f0e",
                     "Dinámica lateral — izquierda y derecha", "Aceleración lateral (m/s²)",
                     output / "02_lateral_izquierda_derecha.png", events, "lateral")
    save_signed_pair(time_s, yaw_signed, "Guiñada izquierda (+)", "Guiñada derecha (−)",
                     "#9467bd", "#8c564b", "Velocidad de guiñada — izquierda y derecha",
                     "Velocidad angular Z (°/s)", output / "03_yaw_izquierda_derecha.png",
                     events, "yaw")
    save_analysis_plot(time_s, [("Pitch — Gyro X", gyro_corrected[:, 0]),
                                ("Roll — Gyro Y", gyro_corrected[:, 1]),
                                ("Yaw — Gyro Z", gyro_corrected[:, 2])],
                       "Velocidades angulares — ITG3205", "Velocidad angular (°/s)",
                       output / "04_pitch_roll_yaw.png")
    save_analysis_plot(time_s, [("Velocidad estimada", velocity_kmh)],
                       "Velocidad longitudinal estimada (inercial)", "Velocidad (km/h)",
                       output / "05_velocidad_estimada_tiempo.png")
    save_analysis_plot(distance_m, [("Velocidad estimada", velocity_kmh)],
                       "Velocidad frente a distancia estimada", "Velocidad (km/h)",
                       output / "06_velocidad_vs_distancia.png", xlabel="Distancia acumulada estimada (m)")
    save_analysis_plot(time_s, [("Distancia estimada", distance_m)],
                       "Distancia longitudinal estimada", "Distancia (m)",
                       output / "07_distancia_estimada.png")
    save_analysis_plot(time_s, [("Aceleración lineal X", linear_smooth[:, 0]),
                                ("Aceleración lineal Y", linear_smooth[:, 1]),
                                ("Aceleración lineal Z", linear_smooth[:, 2])],
                       "Aceleración lineal compensada — ejes del sensor", "Aceleración (m/s²)",
                       output / "08_aceleracion_lineal_xyz.png")
    save_event_timeline(events, output / "09_cronologia_eventos.png")
    if gps_records:
        save_gps_route_plot(gps_valid, gps_east, gps_north, output / "10_trayectoria_gps.png")
        save_gps_speed_plot(time_s, velocity_kmh, gps_valid_time, gps_speed,
                            output / "11_velocidad_gps_vs_inercial.png")
        gps_csv = output / "gps_procesado.csv"
        with gps_csv.open("w", newline="", encoding="utf-8-sig") as file:
            writer = csv.writer(file)
            writer.writerow(["time_s", "timestamp_us", "fix", "latitude_deg", "longitude_deg",
                             "speed_kmh", "course_deg", "satellites", "hdop", "utc_time", "utc_date"])
            for r in gps_records:
                writer.writerow([
                    f"{(r['timestamp_us'] - t0) / 1e6:.6f}", r["timestamp_us"], r["fix"],
                    f"{r['latitude_deg']:.7f}", f"{r['longitude_deg']:.7f}",
                    f"{r['speed_kmh']:.2f}", f"{r['course_deg']:.2f}", r["satellites"],
                    f"{r['hdop']:.2f}", r["utc_time"], r["utc_date"]
                ])

    channels = {
        "Aceleración hacia delante": (acceleration_forward, "m/s²", EVENT_FLOORS["longitudinal"]),
        "Frenado": (braking, "m/s²", EVENT_FLOORS["longitudinal"]),
        "Aceleración lateral izquierda": (left, "m/s²", EVENT_FLOORS["lateral"]),
        "Aceleración lateral derecha": (right, "m/s²", EVENT_FLOORS["lateral"]),
        "Yaw izquierda": (yaw_left, "°/s", EVENT_FLOORS["yaw"]),
        "Yaw derecha": (yaw_right, "°/s", EVENT_FLOORS["yaw"]),
    }
    stats = {name: channel_stats(time_s, values, stat_threshold)
             for name, (values, unit, stat_threshold) in channels.items()}
    # Los huecos se calculan desde timestamp_us, no desde el contador sample.
    # sample puede reiniciarse o presentar anomalías y no equivale a pérdidas de paquetes.
    temporal_missing = 0
    temporal_gaps = 0
    for delta in np.diff(time_s):
        if delta > median_dt * 1.5:
            temporal_gaps += 1
            temporal_missing += max(0, int(round(delta / median_dt)) - 1)
    sample_resets = int(quality["out_of_order"])
    sample_large_jumps = int(np.sum(np.diff(sample) > max(100, int(fs * 2))))

    csv_path = output / "datos_procesados.csv"
    with csv_path.open("w", newline="", encoding="utf-8-sig") as file:
        writer = csv.writer(file)
        writer.writerow([
            "time_s", "sample", "linear_ax_ms2", "linear_ay_ms2", "linear_az_ms2",
            "gravity_ax_mg", "gravity_ay_mg", "gravity_az_mg",
            "longitudinal_signed_ms2", "lateral_signed_ms2", "yaw_signed_deg_s",
            "acceleration_forward_positive_ms2", "braking_positive_ms2",
            "left_positive_ms2", "right_positive_ms2", "velocity_estimated_ms",
            "velocity_estimated_kmh", "distance_estimated_m",
            "pitch_rate_deg_s", "roll_rate_deg_s", "yaw_rate_deg_s",
        ])
        for i in range(len(records)):
            writer.writerow([
                f"{time_s[i]:.6f}", int(sample[i]),
                *[f"{v:.6f}" for v in linear_smooth[i]],
                *[f"{v:.3f}" for v in gravity_mg[i]],
                f"{longitudinal_signed[i]:.6f}", f"{lateral_signed[i]:.6f}", f"{yaw_signed[i]:.6f}",
                f"{acceleration_forward[i]:.6f}", f"{braking[i]:.6f}",
                f"{left[i]:.6f}", f"{right[i]:.6f}",
                f"{velocity[i]:.6f}", f"{velocity_kmh[i]:.6f}",
                f"{distance_m[i]:.6f}",
                *[f"{v:.6f}" for v in gyro_corrected[i]],
            ])

    trip_summary_path = output / "resumen_recorrido.json"
    trip_summary = {
        "archivo_captura": path.name,
        "inicio_local": trip_metadata.get("TRIP_START_LOCAL"),
        "fin_local": trip_metadata.get("TRIP_END_LOCAL"),
        "duracion_cronometro_s": trip_metadata.get("TRIP_DURATION_SECONDS"),
        "duracion_datos_imu_s": float(time_s[-1]),
        "muestras_imu": int(len(records)),
        "registros_gps": int(gps_quality["gps_lines"]),
        "fix_gps_validos": int(len(gps_valid)),
    }
    with trip_summary_path.open("w", encoding="utf-8") as file:
        json.dump(trip_summary, file, ensure_ascii=False, indent=2)

    report_path = output / "estadisticas.txt"
    with report_path.open("w", encoding="utf-8") as f:
        f.write("VEHICLE TELEMETRY — REPORTE AUTOMÁTICO\n")
        f.write("=" * 64 + "\n")
        f.write(f"Archivo: {path.name}\nMuestras procesadas: {len(records)}\n")
        f.write("Resumen de recorrido JSON: resumen_recorrido.json\n")
        f.write(f"Duración de datos IMU: {time_s[-1]:.3f} s\nFrecuencia estimada: {fs:.3f} Hz\n")
        if "TRIP_DURATION_SECONDS" in trip_metadata:
            f.write(f"Tiempo oficial del recorrido (cronómetro de la app): {trip_metadata['TRIP_DURATION_SECONDS']:.3f} s\n")
            f.write(f"Inicio local del recorrido: {trip_metadata.get('TRIP_START_LOCAL', 'No disponible')}\n")
            f.write(f"Fin local del recorrido: {trip_metadata.get('TRIP_END_LOCAL', 'No disponible')}\n")
        f.write(f"Intervalo mediano: {median_dt * 1000:.3f} ms\n")
        f.write(f"Líneas IMU_DATA: {quality['imu_lines']}\n")
        f.write(f"Líneas inválidas: {quality['malformed']}\n")
        f.write(f"Líneas GPS_DATA: {gps_quality['gps_lines']}\n")
        f.write(f"Líneas GPS inválidas: {gps_quality['gps_malformed']}\n")
        f.write(f"Sentencias GPS con fix válido: {len(gps_valid)}\n")
        if gps_valid:
            f.write(f"Velocidad GPS máxima: {float(np.max(gps_speed)):.2f} km/h\n")
            f.write(f"Distancia recorrida estimada por puntos GPS: {gps_distance_m:.2f} m\n")
            f.write(f"Satélites visibles (última sentencia): {gps_records[-1]['satellites']}\n")
            f.write(f"HDOP (última sentencia): {gps_records[-1]['hdop']:.2f}\n")
        else:
            f.write("GPS: no se detectaron posiciones con fix válido.\n")
        f.write(f"Duplicados exactos eliminados: {quality['duplicates']}\n")
        f.write(f"Descensos/reinicios del índice sample: {sample_resets}\n")
        f.write(f"Saltos anómalos grandes del índice sample: {sample_large_jumps}\n")
        f.write(f"Huecos temporales detectados por timestamp: {temporal_gaps}\n")
        f.write(f"Muestras faltantes estimadas por tiempo: {temporal_missing}\n")
        f.write(f"Tiempos no crecientes eliminados: {quality['non_increasing_time'] + removed}\n\n")
        f.write("REFERENCIA INICIAL (primeros segundos en reposo supuesto)\n")
        f.write("Acelerómetro X/Y/Z: " + ", ".join(f"{v:.2f} mg" for v in accel_reference) + "\n")
        f.write("Sesgo giroscopio X/Y/Z: " + ", ".join(f"{v:.4f} °/s" for v in gyro_bias) + "\n")
        f.write(f"Magnitud vector inicial: {np.linalg.norm(accel_reference):.2f} mg\n")
        f.write(f"Suavizado: {smooth_seconds:.3f} s ({window} muestras)\n")
        f.write(f"Umbral muerto longitudinal para integrar velocidad: {threshold:.3f} m/s²\n\n")
        f.write("CANALES DE DINÁMICA VEHICULAR\n")
        for name, (values, unit, stat_threshold) in channels.items():
            s = stats[name]
            f.write(f"\n{name}\n  Pico absoluto: {s['peak_abs']:.4f} {unit}\n")
            f.write(f"  Valor con signo en el pico: {s['peak']:.4f} {unit}\n")
            f.write(f"  Tiempo del pico: {s['peak_time']:.3f} s\n")
            f.write(f"  RMS: {s['rms']:.4f} {unit}\n")
            f.write(f"  Duración sobre umbral: {s['duration_active']:.3f} s\n")
        f.write("\nUMBRALES ADAPTATIVOS DEL DETECTOR\n")
        for name, cfg in event_thresholds.items():
            f.write(f"{name}: entrada={cfg['enter']:.3f}, salida={cfg['exit']:.3f} {cfg['unit']}; ruido MAD={cfg['noise_sigma']:.4f}\n")
        f.write("\nEVENTOS DETECTADOS (cronología)\n")
        if not events:
            f.write("No se detectaron eventos que superen los umbrales y duraciones mínimas.\n")
        for e in events:
            f.write(f"{e['id']} | {e['type']} | inicio={e['start']:.2f} s | fin={e['end']:.2f} s | duración={e['duration']:.2f} s | evidencia={'+'.join(e.get('families', []))} | pico={e['peak_label']} a {e['peak_time']:.2f} s\n")
        f.write("\nVELOCIDAD Y DISTANCIA ESTIMADAS\n")
        f.write(f"Velocidad máxima estimada: {np.max(velocity_kmh):.3f} km/h\n")
        f.write(f"Velocidad final estimada: {velocity_kmh[-1]:.3f} km/h\n")
        f.write(f"Distancia neta estimada: {distance_m[-1]:.3f} m\n")
        f.write("Corrección imponiendo velocidad final cero: " + ("APLICADA\n" if final_stop_applied else "NO APLICADA\n"))
        f.write("\nLIMITACIONES\n")
        f.write("- La compensación de gravedad propaga la referencia inicial con el giroscopio; el sesgo y la deriva afectan el resultado.\n")
        f.write("- Velocidad y distancia inerciales se obtienen integrando aceleración y pueden derivar.\n")
        f.write("- GPS NEO-6M aporta posición y velocidad sobre el suelo a su propia frecuencia (normalmente 1 Hz, configurable hasta 5 Hz); no sustituye la IMU a 100 Hz.\n")
        f.write("- La trayectoria GPS depende de recepción satelital, cielo visible y calidad del fix; los puntos no se interpolan a la frecuencia IMU.\n")
        f.write("- La corrección final solo es admisible si el vehículo realmente terminó detenido y quieto al menos 2 s.\n")
        f.write("- El GY-81 no mide directamente velocidad, distancia, pedal de acelerador ni presión de freno.\n")
        f.write("- Los eventos son detecciones algorítmicas por umbral adaptativo; deben validarse contra maniobras conocidas.\n")
        f.write("- Las discontinuidades del contador sample se informan aparte; los huecos se calculan con timestamp_us.\n")

    events_csv = output / "eventos_detectados.csv"
    with events_csv.open("w", newline="", encoding="utf-8-sig") as file:
        fields = ["id", "type", "start_s", "end_s", "duration_s", "peak_time_s", "peak_label", "peak_value", "peak_abs", "mean_abs", "unit", "evidence"]
        writer = csv.DictWriter(file, fieldnames=fields)
        writer.writeheader()
        for e in events:
            writer.writerow({"id": e["id"], "type": e["type"], "start_s": e["start"],
                             "end_s": e["end"], "duration_s": e["duration"],
                             "peak_time_s": e["peak_time"], "peak_label": e["peak_label"],
                             "peak_value": e["peak_value"], "peak_abs": e["peak_abs"],
                             "mean_abs": e["mean_abs"], "unit": e["unit"],
                             "evidence": "+".join(e.get("families", []))})

    summary = {
        "path": output,
        "samples": len(records),
        "duration": float(time_s[-1]),
        "fs": fs,
        "stats": stats,
        "vmax": float(np.max(velocity_kmh)),
        "vfinal": float(velocity_kmh[-1]),
        "distance": float(distance_m[-1]),
        "events": events,
        "event_thresholds": event_thresholds,
        "time_s": time_s,
        "longitudinal_signed": longitudinal_signed,
        "lateral_signed": lateral_signed,
        "yaw_signed": yaw_signed,
        "gyro_corrected": gyro_corrected,
        "velocity_kmh": velocity_kmh,
        "distance_m": distance_m,
        "linear_smooth": linear_smooth,
        "temporal_gaps": temporal_gaps,
        "temporal_missing": temporal_missing,
        "sample_resets": sample_resets,
        "gps_records": gps_records,
        "gps_valid": gps_valid,
        "gps_time_s": gps_valid_time,
        "gps_speed_kmh": gps_speed,
        "gps_east_m": gps_east,
        "gps_north_m": gps_north,
        "gps_satellites_all": gps_satellites_all,
        "gps_hdop_all": gps_hdop_all,
        "gps_time_all": gps_time_all,
        "gps_distance_m": gps_distance_m,
        "gps_quality": gps_quality,
        "trip_metadata": trip_metadata,
    }
    return summary


# ---------------------------------- GUI ----------------------------------
class VehicleTelemetryApp:
    def __init__(self, root: tk.Tk):
        self.root = root
        root.title("VEHICLE TELEMETRY — Captura, análisis y maniobras")
        root.geometry("1250x850")
        root.minsize(1050, 720)

        self.events = queue.Queue()
        self.commands = queue.Queue()
        self.stop_event = None
        self.worker = None
        self.connected = False
        self.current_log = None
        self.records = []
        self.gps_records = []
        self.malformed_lines = 0
        self.gps_malformed_lines = 0
        self.gap_count = 0
        self.last_sample = None
        self.last_timestamp_us = None
        self.sample_reset_count = 0
        self.live = LiveGravityProcessor()
        self.last_plot_update = 0.0
        self.pending_analyze = False
        self.trip_active = False
        self.trip_started_monotonic = None
        self.trip_started_local = None
        self.trip_elapsed_s = 0.0

        self.port_var = tk.StringVar(value="COM9")
        self.status_var = tk.StringVar(value="Desconectado")
        self.samples_var = tk.StringVar(value="Muestras: 0")
        self.elapsed_var = tk.StringVar(value="Tiempo IMU: 0.0 s")
        self.trip_clock_var = tk.StringVar(value="00:00:00")
        self.trip_state_var = tk.StringVar(value="SIN RECORRIDO ACTIVO")
        self.fs_var = tk.StringVar(value="Fs: —")
        self.quality_var = tk.StringVar(value="Inválidas: 0 | Huecos temporales: 0 | Reinicios índice: 0")
        self.gps_var = tk.StringVar(value="GNSS: esperando datos")
        self.detail_var = tk.StringVar(value="Conecta el ESP32. El pulsador fisico y los botones de pantalla controlan el mismo recorrido.")
        self.command_var = tk.StringVar(value="PING")

        self._build_ui()
        self.refresh_ports()
        self.root.after(100, self._poll_events)
        self.root.after(100, self._update_trip_clock)
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)

    def _build_ui(self):
        trip_panel = tk.Frame(self.root, bg="#14263d", padx=16, pady=10)
        trip_panel.pack(fill="x", padx=10, pady=(10, 4))
        trip_left = tk.Frame(trip_panel, bg="#14263d")
        trip_left.pack(side="left", fill="y")
        tk.Label(trip_left, text="VEHICLE TELEMETRY", bg="#14263d", fg="#ffffff",
                 font=("Segoe UI", 15, "bold")).pack(anchor="w")
        tk.Label(trip_left, text="CONTROL DEL RECORRIDO", bg="#14263d", fg="#8fb4d8",
                 font=("Segoe UI", 9, "bold")).pack(anchor="w", pady=(3, 0))
        trip_right = tk.Frame(trip_panel, bg="#14263d")
        trip_right.pack(side="right")
        tk.Label(trip_right, textvariable=self.trip_state_var, bg="#14263d", fg="#a9c4de",
                 font=("Segoe UI", 9, "bold")).pack(anchor="e")
        tk.Label(trip_right, textvariable=self.trip_clock_var, bg="#14263d", fg="#ffffff",
                 font=("Consolas", 25, "bold")).pack(anchor="e")

        top = ttk.Frame(self.root, padding=10)
        top.pack(fill="x")
        ttk.Label(top, text="Puerto COM:").pack(side="left")
        self.port_combo = ttk.Combobox(top, textvariable=self.port_var, width=9, state="readonly")
        self.port_combo.pack(side="left", padx=(5, 6))
        ttk.Button(top, text="Actualizar", command=self.refresh_ports).pack(side="left", padx=3)
        self.connect_button = ttk.Button(top, text="Conectar ESP32", command=self.connect_device)
        self.connect_button.pack(side="left", padx=4)
        self.disconnect_button = ttk.Button(top, text="Desconectar", command=self.disconnect_device, state="disabled")
        self.disconnect_button.pack(side="left", padx=3)
        self.start_button = ttk.Button(top, text="Iniciar recorrido", command=self.start_capture, state="disabled")
        self.start_button.pack(side="left", padx=(10, 4))
        self.stop_button = ttk.Button(top, text="Finalizar recorrido y analizar", command=self.stop_and_analyze, state="disabled")
        self.stop_button.pack(side="left", padx=4)
        ttk.Button(top, text="Abrir LOG y analizar", command=self.open_and_analyze).pack(side="left", padx=(8, 4))
        ttk.Label(top, text="Baudios: 115200").pack(side="right", padx=8)

        status = ttk.Frame(self.root, padding=(10, 0, 10, 8))
        status.pack(fill="x")
        for var in (self.status_var, self.samples_var, self.elapsed_var, self.fs_var, self.quality_var, self.gps_var):
            ttk.Label(status, textvariable=var).pack(side="left", padx=(0, 18))

        info = ttk.Frame(self.root, padding=(10, 0, 10, 8))
        info.pack(fill="x")
        ttk.Label(info, textvariable=self.detail_var, foreground="#1d5d85").pack(side="left")

        plot_frame = ttk.Frame(self.root, padding=(8, 0, 8, 4))
        plot_frame.pack(fill="both", expand=True)
        self.figure = Figure(figsize=(12.5, 8.5), dpi=90, constrained_layout=True)
        self.axes = self.figure.subplots(3, 2)
        ax_long, ax_lat, ax_yaw, ax_rates, ax_gps_map, ax_gps_speed = self.axes.flat
        self.lines = {}
        self.lines["long_accel"], = ax_long.plot([], [], color="#2ca02c", linewidth=1.1, label="Aceleración (+)")
        self.lines["long_brake"], = ax_long.plot([], [], color="#d62728", linewidth=1.1, label="Frenado (−)")
        ax_long.set_title("Dinámica longitudinal — aceleración / frenado")
        ax_long.set_ylabel("Aceleración (m/s²)")
        self.lines["lat_left"], = ax_lat.plot([], [], color="#1f77b4", linewidth=1.1, label="Izquierda (+)")
        self.lines["lat_right"], = ax_lat.plot([], [], color="#ff7f0e", linewidth=1.1, label="Derecha (−)")
        ax_lat.set_title("Dinámica lateral — izquierda / derecha")
        ax_lat.set_ylabel("Aceleración lateral (m/s²)")
        self.lines["yaw_left"], = ax_yaw.plot([], [], color="#9467bd", linewidth=1.1, label="Yaw izquierda (+)")
        self.lines["yaw_right"], = ax_yaw.plot([], [], color="#8c564b", linewidth=1.1, label="Yaw derecha (−)")
        ax_yaw.set_title("Velocidad de guiñada — izquierda / derecha")
        ax_yaw.set_ylabel("Velocidad angular (°/s)")
        self.lines["pitch"], = ax_rates.plot([], [], color="#17becf", linewidth=0.95, label="Pitch — X")
        self.lines["roll"], = ax_rates.plot([], [], color="#7f7f7f", linewidth=0.95, label="Roll — Y")
        ax_rates.set_title("Rotación de la carrocería")
        ax_rates.set_ylabel("Velocidad angular (°/s)")
        self.gps_route_line, = ax_gps_map.plot([], [], color="#2ca02c", linewidth=1.15, marker=".", markersize=3)
        ax_gps_map.set_title("Trayectoria GPS en vivo")
        ax_gps_map.set_xlabel("Este relativo (m)")
        ax_gps_map.set_ylabel("Norte relativo (m)")
        ax_gps_map.grid(True, alpha=0.24)
        ax_gps_map.set_aspect("equal", adjustable="datalim")
        self.gps_speed_line, = ax_gps_speed.plot([], [], color="#1f77b4", linewidth=1.15, marker=".", markersize=3,
                                                  label="Velocidad GPS")
        ax_gps_speed.set_title("Velocidad GPS sobre el suelo")
        ax_gps_speed.set_xlabel("Tiempo (s)")
        ax_gps_speed.set_ylabel("Velocidad (km/h)")
        ax_gps_speed.grid(True, alpha=0.24)
        ax_gps_speed.legend(loc="upper right", fontsize=8)
        for ax in self.axes.flat[:4]:
            ax.axhline(0, color="black", linewidth=0.7, alpha=0.65)
            ax.set_xlabel("Tiempo (s)")
            ax.grid(True, alpha=0.24)
            ax.legend(loc="upper right", fontsize=8)
        self.canvas = FigureCanvasTkAgg(self.figure, master=plot_frame)
        self.canvas.get_tk_widget().pack(fill="both", expand=True)

        bottom = ttk.Frame(self.root, padding=10)
        bottom.pack(fill="x")
        ttk.Label(bottom, text="Comando CLI:").pack(side="left")
        self.command_entry = ttk.Entry(bottom, textvariable=self.command_var, width=22)
        self.command_entry.pack(side="left", padx=6)
        self.command_button = ttk.Button(bottom, text="Enviar", command=self.send_command, state="disabled")
        self.command_button.pack(side="left")
        ttk.Label(bottom, text="Comandos: HELP, PING, STATUS, GPS_STATUS, TRIP_STATUS, CONFIG, BMA_REG, ITG_REG",
                  foreground="#666666").pack(side="left", padx=12)

    def refresh_ports(self):
        ports = [p.device for p in list_ports.comports()]
        self.port_combo["values"] = ports
        if self.port_var.get() not in ports:
            if "COM9" in ports:
                self.port_var.set("COM9")
            elif ports:
                self.port_var.set(ports[0])
        if not ports:
            self.status_var.set("No se detectan puertos serie")

    def connect_device(self):
        if self.worker and self.worker.is_alive():
            return
        port = self.port_var.get().strip()
        if not port:
            messagebox.showwarning("Puerto serie", "Selecciona el puerto COM del ESP32.")
            return

        project_root = Path(__file__).resolve().parent.parent
        capture_dir = project_root / "capturas"
        self.stop_event = threading.Event()
        self.worker = SerialCaptureWorker(
            port, capture_dir, self.events, self.stop_event, self.commands
        )
        self.worker.start()
        self.status_var.set(f"Conectando a {port}...")
        self.detail_var.set("Conectando. El puerto permanecerá abierto para detectar el pulsador físico.")
        self.connect_button.configure(state="disabled")

    def disconnect_device(self):
        if not self.worker or not self.worker.is_alive():
            return
        if self.trip_active:
            messagebox.showwarning(
                "Recorrido activo",
                "Finaliza el recorrido antes de desconectar el ESP32."
            )
            return
        self.stop_event.set()
        self.disconnect_button.configure(state="disabled")
        self.status_var.set("Desconectando ESP32...")

    def _reset_trip_capture_state(self):
        self.records = []
        self.gps_records = []
        self.malformed_lines = 0
        self.gps_malformed_lines = 0
        self.gap_count = 0
        self.last_sample = None
        self.last_timestamp_us = None
        self.sample_reset_count = 0
        self.live = LiveGravityProcessor()
        self.samples_var.set("Muestras: 0")
        self.elapsed_var.set("Tiempo IMU: 0.0 s")
        self.fs_var.set("Fs: —")
        self.quality_var.set("Inválidas: 0 | GPS inválidas: 0 | Huecos temporales: 0 | Reinicios índice: 0")
        self.gps_var.set("GNSS: esperando satélites...")
        self.last_plot_update = 0.0

    def start_capture(self):
        if not self.worker or not self.worker.is_alive() or not self.connected:
            messagebox.showwarning("ESP32 desconectado", "Conecta primero el ESP32 para poder usar el pulsador.")
            return
        if self.trip_active:
            return
        self.start_button.configure(state="disabled")
        self.detail_var.set("Solicitando inicio al ESP32...")
        self.commands.put("__APP_START_TRIP__")

    @staticmethod
    def _format_duration(seconds: float) -> str:
        total = max(0, int(seconds))
        hours, remainder = divmod(total, 3600)
        minutes, secs = divmod(remainder, 60)
        return f"{hours:02d}:{minutes:02d}:{secs:02d}"

    def _finish_trip_clock(self):
        if self.trip_active and self.trip_started_monotonic is not None:
            self.trip_elapsed_s = max(0.0, time.monotonic() - self.trip_started_monotonic)
        self.trip_active = False
        self.trip_clock_var.set(self._format_duration(self.trip_elapsed_s))
        self.trip_state_var.set("RECORRIDO FINALIZADO")

    def _update_trip_clock(self):
        if self.trip_active and self.trip_started_monotonic is not None:
            self.trip_elapsed_s = max(0.0, time.monotonic() - self.trip_started_monotonic)
            self.trip_clock_var.set(self._format_duration(self.trip_elapsed_s))
        self.root.after(100, self._update_trip_clock)

    def stop_and_analyze(self):
        if not self.worker or not self.worker.is_alive() or not self.trip_active:
            return
        self.pending_analyze = True
        self.status_var.set("Solicitando finalización al ESP32...")
        self.stop_button.configure(state="disabled")
        self.commands.put("__APP_STOP_TRIP__")

    def send_command(self):
        if not self.worker or not self.worker.is_alive():
            return
        command = self.command_var.get().strip()
        if command:
            self.commands.put(command)
            self.detail_var.set(f"Comando enviado a la CLI: {command}")

    def open_and_analyze(self):
        if self.trip_active:
            messagebox.showwarning("Captura activa", "Finaliza el recorrido actual antes de analizar otro archivo.")
            return
        project_root = Path(__file__).resolve().parent.parent
        capture_dir = project_root / "capturas"
        selected = filedialog.askopenfilename(
            title="Seleccionar captura de VEHICLE TELEMETRY",
            initialdir=str(capture_dir if capture_dir.exists() else project_root),
            filetypes=[("Capturas LOG", "*.log"), ("Todos los archivos", "*.*")],
        )
        if selected:
            self._analyze_path(Path(selected))

    def _poll_events(self):
        changed = False
        try:
            while True:
                kind, payload = self.events.get_nowait()
                if kind == "connected":
                    self.connected = True
                    self.status_var.set(f"Conectado: {payload} | esperando recorrido")
                    self.connect_button.configure(state="disabled")
                    self.disconnect_button.configure(state="normal")
                    self.start_button.configure(state="normal")
                    self.stop_button.configure(state="disabled")
                    self.command_button.configure(state="normal")
                    self.port_combo.configure(state="disabled")
                    self.commands.put("TRIP_STATUS")
                elif kind == "button_ready":
                    self.detail_var.set(f"Pulsador físico detectado: {payload}")
                elif kind == "button_state":
                    if payload == "IDLE" and not self.trip_active:
                        self.trip_state_var.set("SIN RECORRIDO ACTIVO")
                elif kind == "trip_started":
                    self._reset_trip_capture_state()
                    self.current_log = Path(payload["path"])
                    self.trip_started_local = payload["start_local"]
                    self.trip_started_monotonic = payload["start_monotonic"]
                    self.trip_elapsed_s = 0.0
                    self.trip_active = True
                    self.trip_clock_var.set("00:00:00")
                    self.trip_state_var.set("RECORRIDO EN CURSO")
                    self.start_button.configure(state="disabled")
                    self.stop_button.configure(state="normal")
                    self.status_var.set("Recorrido en curso")
                    self.detail_var.set(f"Recorrido iniciado desde: {payload['source']}. Mantén el vehículo quieto los primeros 4 s para la referencia inercial.")
                elif kind == "trip_finished":
                    # El pulsador fisico finaliza y lanza el analisis automaticamente.
                    if payload.get("source") == "BUTTON" and not self.pending_analyze:
                        self.pending_analyze = True
                    self.trip_active = False
                    self.trip_elapsed_s = max(0.0, float(payload["duration_s"]))
                    self.trip_clock_var.set(self._format_duration(self.trip_elapsed_s))
                    self.trip_state_var.set("RECORRIDO FINALIZADO")
                    self.current_log = Path(payload["path"])
                    self.start_button.configure(state="normal" if self.connected else "disabled")
                    self.stop_button.configure(state="disabled")
                    self.status_var.set("Recorrido finalizado")
                    self.detail_var.set(f"Registro guardado: {payload['path']} | finalizado desde: {payload['source']}")
                    if self.pending_analyze:
                        self.pending_analyze = False
                        self._analyze_path(Path(payload["path"]))
                elif kind == "disconnected":
                    self.connected = False
                    self.connect_button.configure(state="normal")
                    self.disconnect_button.configure(state="disabled")
                    self.start_button.configure(state="disabled")
                    self.stop_button.configure(state="disabled")
                    self.command_button.configure(state="disabled")
                    self.port_combo.configure(state="readonly")
                    if not self.trip_active:
                        self.status_var.set("Desconectado")
                elif kind == "sample":
                    record = payload
                    if self.last_timestamp_us is not None:
                        dt_record = (record["timestamp_us"] - self.last_timestamp_us) / 1_000_000.0
                        if dt_record > SAMPLE_PERIOD_S * 1.5:
                            self.gap_count += max(1, int(round(dt_record / SAMPLE_PERIOD_S)) - 1)
                    if self.last_sample is not None:
                        sample_delta = record["sample"] - self.last_sample
                        if sample_delta <= 0 or sample_delta > 200:
                            self.sample_reset_count += 1
                    self.last_sample = record["sample"]
                    self.last_timestamp_us = record["timestamp_us"]
                    self.records.append(record)
                    self.live.add_record(record)
                    changed = True
                elif kind == "gps":
                    self.gps_records.append(payload)
                    changed = True
                elif kind == "gps_malformed":
                    self.gps_malformed_lines += 1
                elif kind == "malformed":
                    self.malformed_lines += 1
                elif kind == "sent_command":
                    self.detail_var.set(f"CLI: {payload}")
                elif kind == "error":
                    self.status_var.set("Error de comunicación")
                    messagebox.showerror("Comunicación serial", payload)
        except queue.Empty:
            pass

        if changed:
            self._update_live_status()
        if changed and (time.monotonic() - self.last_plot_update) >= 0.20:
            self._update_live_plot()
            self.last_plot_update = time.monotonic()
        self.root.after(100, self._poll_events)

    def _update_live_status(self):
        count = len(self.records)
        self.samples_var.set(f"Muestras: {count}")
        if self.live.times:
            duration = max(0.0, self.live.times[-1])
            self.elapsed_var.set(f"Tiempo IMU: {duration:.1f} s")
            if len(self.live.times) > 2:
                recent = np.diff(self.live.times[-min(201, len(self.live.times)):])
                recent = recent[recent > 0]
                if len(recent):
                    self.fs_var.set(f"Fs: {1.0 / float(np.median(recent)):.1f} Hz")
        self.quality_var.set(
            f"IMU inválidas: {self.malformed_lines} | GPS inválidas: {self.gps_malformed_lines} | "
            f"Huecos temporales: {self.gap_count} | Anomalías índice: {self.sample_reset_count}"
        )
        if self.gps_records:
            gps = self.gps_records[-1]
            if gps["fix"]:
                self.gps_var.set(
                    f"GNSS: FIX | {gps['speed_kmh']:.1f} km/h | {gps['satellites']} sat. | "
                    f"HDOP {gps['hdop']:.1f}"
                )
            else:
                self.gps_var.set(f"GNSS: sin FIX | {gps['satellites']} sat.")
        else:
            self.gps_var.set("GNSS: esperando NEO-6M")
        self.detail_var.set(self.live.warning)

    def _update_live_plot(self):
        if not self.live.baseline_ready or not self.live.longitudinal_signed:
            self.canvas.draw_idle()
            return
        count = len(self.live.longitudinal_signed)
        times = np.asarray(self.live.times[:count], dtype=float)
        if not len(times):
            return
        mask = times >= max(0.0, times[-1] - LIVE_WINDOW_SECONDS)
        long_sig = np.asarray(self.live.longitudinal_signed, dtype=float)
        lat_sig = np.asarray(self.live.lateral_signed, dtype=float)
        yaw_sig = np.asarray(self.live.yaw_signed, dtype=float)
        pitch = np.asarray(self.live.pitch_rate, dtype=float)
        roll = np.asarray(self.live.roll_rate, dtype=float)
        series = {
            "long_accel": np.where(long_sig >= 0, long_sig, np.nan),
            "long_brake": np.where(long_sig < 0, long_sig, np.nan),
            "lat_left": np.where(lat_sig >= 0, lat_sig, np.nan),
            "lat_right": np.where(lat_sig < 0, lat_sig, np.nan),
            "yaw_left": np.where(yaw_sig >= 0, yaw_sig, np.nan),
            "yaw_right": np.where(yaw_sig < 0, yaw_sig, np.nan),
            "pitch": pitch,
            "roll": roll,
        }
        for key, values in series.items():
            self.lines[key].set_data(times[mask], values[mask])
        x0 = max(0.0, times[-1] - LIVE_WINDOW_SECONDS)
        x1 = max(LIVE_WINDOW_SECONDS, times[-1])
        for ax in self.axes.flat[:4]:
            ax.set_xlim(x0, x1)
        for ax, keys in zip(self.axes.flat[:4], [
            ("long_accel", "long_brake"), ("lat_left", "lat_right"),
            ("yaw_left", "yaw_right"), ("pitch", "roll")
        ]):
            finite = np.concatenate([np.abs(series[k][mask][np.isfinite(series[k][mask])]) for k in keys])
            ymax = max(0.15, float(np.max(finite)) * 1.18) if finite.size else 0.15
            ax.set_ylim(-ymax, ymax)

        if self.gps_records:
            gps_all = self.gps_records
            gps_valid = [r for r in gps_all if r["fix"] == 1]
            if gps_valid:
                east, north = _gps_local_xy(gps_valid)
                self.gps_route_line.set_data(east, north)
                self.axes.flat[4].relim()
                self.axes.flat[4].autoscale_view()
                self.axes.flat[4].set_aspect("equal", adjustable="datalim")
                t0 = self.records[0]["timestamp_us"] if self.records else gps_valid[0]["timestamp_us"]
                gps_times = [(r["timestamp_us"] - t0) / 1e6 for r in gps_valid]
                gps_speeds = [r["speed_kmh"] for r in gps_valid]
                self.gps_speed_line.set_data(gps_times, gps_speeds)
                self.axes.flat[5].relim()
                self.axes.flat[5].autoscale_view()
                if self.live.times:
                    self.axes.flat[5].set_xlim(x0, x1)
            else:
                self.gps_route_line.set_data([], [])
                self.gps_speed_line.set_data([], [])
        self.canvas.draw_idle()

    def _analyze_path(self, path: Path):
        if not path.is_file():
            messagebox.showerror("Análisis", f"No existe el archivo:\n{path}")
            return
        final_stop = messagebox.askyesno(
            "Condición al final de la prueba",
            "¿El vehículo terminó completamente detenido y permaneció quieto al menos 2 segundos?\n\n"
            "Sí: aplica una corrección de deriva imponiendo velocidad final cero.\n"
            "No: no aplica esa corrección."
        )
        try:
            self.status_var.set("Analizando archivo...")
            self.root.update_idletasks()
            result = analyze_log(path, final_stop=final_stop)
        except Exception as exc:
            self.status_var.set("Error de análisis")
            messagebox.showerror("No se pudo analizar", str(exc))
            return
        event_count = len(result["events"])
        self.status_var.set("Análisis terminado")
        trip_duration = result.get("trip_metadata", {}).get("TRIP_DURATION_SECONDS")
        trip_text = f" Tiempo de recorrido: {self._format_duration(trip_duration)}." if trip_duration is not None else ""
        self.detail_var.set(
            f"Análisis terminado: {event_count} eventos detectados.{trip_text} "
            f"Gráficas combinadas, CSV y cronología guardados en {result['path']}"
        )
        self._show_results_window(result)

    def _show_results_window(self, result):
        """Muestra gráficas combinadas y tabla cronológica dentro de la aplicación."""
        win = tk.Toplevel(self.root)
        win.title("VEHICLE TELEMETRY — Resultados y detección de maniobras")
        win.geometry("1320x740")
        win.minsize(1000, 620)

        header = ttk.Frame(win, padding=8)
        header.pack(fill="x")
        ttk.Label(header,
                  text=(f"{result['samples']:,} muestras IMU  |  {result['duration']:.2f} s  |  "
                        f"{result['fs']:.1f} Hz  |  {len(result['events'])} eventos  |  "
                        f"GPS fixes: {len(result['gps_valid'])}  |  "
                        f"Huecos IMU: {result['temporal_missing']}"),
                  font=("Segoe UI", 10, "bold")).pack(side="left")
        ttk.Label(header, text="Velocidad/distancia inerciales: estimaciones con deriva", foreground="#9a5b00").pack(side="right")

        fig = Figure(figsize=(13.0, 9.5), dpi=80, constrained_layout=True)
        axes = fig.subplots(4, 2)
        t = result["time_s"]
        long_sig = result["longitudinal_signed"]
        lat_sig = result["lateral_signed"]
        yaw_sig = result["yaw_signed"]
        ev = result["events"]

        def draw_signed(ax, signal, pos_label, neg_label, pos_color, neg_color, title, ylabel, family):
            ax.plot(t, np.where(signal >= 0, signal, np.nan), color=pos_color, linewidth=0.95, label=pos_label)
            ax.plot(t, np.where(signal < 0, signal, np.nan), color=neg_color, linewidth=0.95, label=neg_label)
            ax.axhline(0, color="black", linewidth=0.8)
            mark_events(ax, ev, family)
            ax.set_title(title)
            ax.set_ylabel(ylabel)
            ax.set_xlabel("Tiempo (s)")
            ax.grid(True, alpha=0.23)
            ax.legend(loc="upper right", fontsize=8)

        draw_signed(axes[0, 0], long_sig, "Aceleración (+)", "Frenado (−)", "#2ca02c", "#d62728",
                    "Longitudinal: aceleración y frenado", "m/s²", "longitudinal")
        draw_signed(axes[0, 1], lat_sig, "Izquierda (+)", "Derecha (−)", "#1f77b4", "#ff7f0e",
                    "Lateral: izquierda y derecha", "m/s²", "lateral")
        draw_signed(axes[1, 0], yaw_sig, "Yaw izquierda (+)", "Yaw derecha (−)", "#9467bd", "#8c564b",
                    "Guiñada: izquierda y derecha", "°/s", "yaw")

        gyro = result["gyro_corrected"]
        axes[1, 1].plot(t, gyro[:, 0], label="Pitch — X", linewidth=0.9)
        axes[1, 1].plot(t, gyro[:, 1], label="Roll — Y", linewidth=0.9)
        axes[1, 1].axhline(0, color="black", linewidth=0.7)
        axes[1, 1].set_title("Pitch y roll")
        axes[1, 1].set_ylabel("°/s")
        axes[1, 1].set_xlabel("Tiempo (s)")
        axes[1, 1].grid(True, alpha=0.23)
        axes[1, 1].legend(fontsize=8)

        axes[2, 0].plot(t, result["velocity_kmh"], color="#333333", label="Velocidad estimada por IMU")
        if len(result["gps_time_s"]):
            axes[2, 0].plot(result["gps_time_s"], result["gps_speed_kmh"], color="#1f77b4",
                            linewidth=1.2, marker=".", markersize=3, label="Velocidad GPS")
        axes[2, 0].axhline(0, color="black", linewidth=0.7)
        axes[2, 0].set_title("Velocidad: IMU frente a GPS")
        axes[2, 0].set_ylabel("km/h")
        axes[2, 0].set_xlabel("Tiempo (s)")
        axes[2, 0].grid(True, alpha=0.23)
        axes[2, 0].legend(fontsize=8)

        labels = ["Aceleración", "Frenado", "Giro izquierda", "Giro derecha"]
        colors = {"Aceleración": "#2ca02c", "Frenado": "#d62728", "Giro izquierda": "#1f77b4",
                  "Giro derecha": "#ff7f0e"}
        for row, label in enumerate(labels):
            for event in (e for e in ev if e["type"] == label):
                axes[2, 1].barh(row, max(event["duration"], 0.01), left=event["start"],
                                height=0.58, color=colors[label], alpha=0.78)
                axes[2, 1].text(event["start"], row, event["id"], fontsize=7, va="center", ha="left")
        axes[2, 1].set_yticks(range(len(labels)), labels)
        axes[2, 1].invert_yaxis()
        axes[2, 1].set_title("Cronología de eventos detectados")
        axes[2, 1].set_xlabel("Tiempo (s)")
        axes[2, 1].grid(True, axis="x", alpha=0.23)

        if len(result["gps_time_s"]):
            east = result["gps_east_m"]
            north = result["gps_north_m"]
            axes[3, 0].plot(east, north, color="#2ca02c", linewidth=1.2, marker=".", markersize=3,
                            label="Trayectoria GPS")
            axes[3, 0].scatter([east[0]], [north[0]], marker="o", s=45, label="Inicio")
            axes[3, 0].scatter([east[-1]], [north[-1]], marker="X", s=55, label="Final")
            axes[3, 0].set_aspect("equal", adjustable="datalim")
            axes[3, 0].legend(fontsize=8)
            axes[3, 0].set_xlabel("Este relativo (m)")
            axes[3, 0].set_ylabel("Norte relativo (m)")
            axes[3, 0].set_title(f"Trayectoria GPS — {result['gps_distance_m']:.1f} m entre fixes")
        else:
            axes[3, 0].text(0.5, 0.5, "Sin posiciones GPS válidas en esta captura",
                            ha="center", va="center", transform=axes[3, 0].transAxes)
            axes[3, 0].set_title("Trayectoria GPS")
        axes[3, 0].grid(True, alpha=0.23)

        gps_all_times = result["gps_time_all"]
        if len(gps_all_times):
            axes[3, 1].plot(gps_all_times, result["gps_satellites_all"], marker=".", linewidth=1.0,
                            label="Satélites")
            axes[3, 1].set_ylabel("Satélites")
            ax_hdop = axes[3, 1].twinx()
            ax_hdop.plot(gps_all_times, result["gps_hdop_all"], color="#d62728", marker=".",
                         linewidth=0.9, label="HDOP")
            ax_hdop.set_ylabel("HDOP")
            lines_a, labels_a = axes[3, 1].get_legend_handles_labels()
            lines_b, labels_b = ax_hdop.get_legend_handles_labels()
            axes[3, 1].legend(lines_a + lines_b, labels_a + labels_b, fontsize=8)
            axes[3, 1].set_xlabel("Tiempo (s)")
            axes[3, 1].set_title("Calidad de recepción GNSS")
        else:
            axes[3, 1].text(0.5, 0.5, "Sin mensajes GPS_DATA", ha="center", va="center",
                            transform=axes[3, 1].transAxes)
            axes[3, 1].set_title("Calidad de recepción GNSS")
        axes[3, 1].grid(True, alpha=0.23)

        canvas = FigureCanvasTkAgg(fig, master=win)
        canvas.draw()
        canvas.get_tk_widget().pack(fill="both", expand=True, padx=8, pady=(0, 3))

        table_frame = ttk.LabelFrame(win, text="Eventos detectados — orden cronológico", padding=6)
        table_frame.pack(fill="x", padx=8, pady=(0, 8))
        columns = ("id", "type", "start", "end", "duration", "peak", "peak_time")
        tree = ttk.Treeview(table_frame, columns=columns, show="headings", height=4)
        headings = {"id": "ID", "type": "Maniobra", "start": "Inicio (s)", "end": "Fin (s)",
                    "duration": "Duración (s)", "peak": "Pico", "peak_time": "Tiempo pico (s)"}
        widths = {"id": 55, "type": 210, "start": 105, "end": 105, "duration": 115, "peak": 120, "peak_time": 130}
        for col in columns:
            tree.heading(col, text=headings[col])
            tree.column(col, width=widths[col], anchor="center")
        for event in ev:
            tree.insert("", "end", values=(event["id"], event["type"], f"{event['start']:.2f}",
                                            f"{event['end']:.2f}", f"{event['duration']:.2f}",
                                            event["peak_label"], f"{event['peak_time']:.2f}"))
        scrollbar = ttk.Scrollbar(table_frame, orient="vertical", command=tree.yview)
        tree.configure(yscrollcommand=scrollbar.set)
        tree.pack(side="left", fill="x", expand=True)
        scrollbar.pack(side="right", fill="y")

        footer = ttk.Frame(win, padding=(8, 0, 8, 8))
        footer.pack(fill="x")
        ttk.Label(footer, text=f"Archivos y reporte: {result['path']}").pack(side="left")
        ttk.Button(footer, text="Abrir carpeta de resultados",
                   command=lambda: __import__("os").startfile(result["path"])).pack(side="right")

    def _on_close(self):
        if self.worker and self.worker.is_alive():
            message = ("Hay un recorrido activo. Al salir se cerrará y guardará la captura. ¿Salir?"
                       if self.trip_active else "El ESP32 está conectado. ¿Desconectar y salir?")
            if not messagebox.askyesno("Salir", message):
                return
            self.stop_event.set()
            self.worker.join(timeout=1.0)
        self.root.destroy()


def main():
    root = tk.Tk()
    try:
        ttk.Style().theme_use("clam")
    except tk.TclError:
        pass
    VehicleTelemetryApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()

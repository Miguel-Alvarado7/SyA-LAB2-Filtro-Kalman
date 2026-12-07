#!/usr/bin/env python3
"""Puente serie -> ZeroMQ con filtros de Kalman 6-DoF y 9-DoF.

Lee la trama CSV que envia la ESP32 por UART/USB:

    #t_us,ax,ay,az,gx,gy,gz,mx,my,mz,mag_ok
    12345678,-0.12,0.45,9.79,0.001,-0.002,0.000,22.3,-11.0,38.9,1

y publica por ZeroMQ (PUB, tcp://*:5556) los topicos:

    imu/raw    lecturas crudas
    est/6dof   Kalman con giroscopio + acelerometro (yaw solo por giro)
    est/9dof   Kalman con giroscopio + acelerometro + magnetometro
    est/gyro   integracion pura del giroscopio
    est/acc    roll/pitch solo con acelerometro
    est/mag    yaw solo con magnetometro (con compensacion de inclinacion)

Convencion BMI160: X adelante, Y izquierda, Z arriba; mundo norte-oeste-arriba.
Unidades: aceleracion m/s^2, giro rad/s, magnetometro uT,
angulos publicados en grados.

Uso:
    python3 python/bridge_kalman.py --port /dev/ttyUSB0 --baud 921600
    python3 python/bridge_kalman.py --demo --verbose
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time

import numpy as np
import serial
import serial.tools.list_ports
import zmq

G = 9.80665
DEG = math.pi / 180.0
RAD2DEG = 180.0 / math.pi

# Valores por defecto de covarianzas (se pueden cambiar por CLI).
DEFAULT_Q_ANGLE = 1.0e-4   # rad^2/s
DEFAULT_Q_YAW = 1.0e-3     # rad^2/s; equivale a 1.0e-5 por paso a 100 Hz
DEFAULT_Q_BIAS = 1.0e-6    # rad^2/s^3
DEFAULT_R_ACC = math.radians(2.0) ** 2
DEFAULT_R_MAG = math.radians(5.0) ** 2

TOPIC_RAW = "imu/raw"
TOPIC_6DOF = "est/6dof"
TOPIC_9DOF = "est/9dof"
TOPIC_GYRO = "est/gyro"
TOPIC_ACC = "est/acc"
TOPIC_MAG = "est/mag"


# ---------------------------------------------------------------------------
# Utilidades matematicas
# ---------------------------------------------------------------------------
def wrap_pi(angle: float) -> float:
    """Lleva un angulo a [-pi, pi]."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def wrap_pi_array(values) -> np.ndarray:
    values = np.asarray(values, dtype=float)
    return (values + math.pi) % (2.0 * math.pi) - math.pi


def accel_angles(acc) -> tuple[float, float]:
    """Roll y pitch (rad) a partir del acelerometro. Ecuaciones (19)-(20)."""
    ax, ay, az = (float(v) for v in acc)
    roll = math.atan2(ay, az)
    pitch = math.atan2(-ax, math.hypot(ay, az))
    return roll, pitch


def mag_heading(roll: float, pitch: float, mag, declination: float) -> float:
    """Yaw magnetico (rad) con compensacion de inclinacion. Ecuaciones (23)-(25)."""
    mx, my, mz = (float(v) for v in mag)
    sr, cr = math.sin(roll), math.cos(roll)
    sp, cp = math.sin(pitch), math.cos(pitch)

    m_h = mx * cp + my * sr * sp + mz * cr * sp
    m_h2 = my * cr - mz * sr
    # Declinación positiva al este, yaw positivo al oeste.
    return wrap_pi(math.atan2(-m_h2, m_h) - declination)


def quat_from_euler(roll: float, pitch: float, yaw: float) -> list[float]:
    """Cuaternion [w, x, y, z] para R = Rz(yaw) * Ry(pitch) * Rx(roll)."""
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    return [
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    ]


def rotation_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """R = Rz(yaw) * Ry(pitch) * Rx(roll), cuerpo -> norte-oeste-arriba."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array(
        [
            [cp * cy, sr * sp * cy - cr * sy, cr * sp * cy + sr * sy],
            [cp * sy, sr * sp * sy + cr * cy, cr * sp * sy - sr * cy],
            [-sp, sr * cp, cr * cp],
        ],
        dtype=float,
    )


def r_list(values, digits: int) -> list[float]:
    return [round(float(v), digits) for v in values]


def r_euler_deg(euler) -> list[float]:
    return [round(math.degrees(wrap_pi(float(v))), 3) for v in euler]


# ---------------------------------------------------------------------------
# Filtro de Kalman en angulos de Euler (estado de 6)
# ---------------------------------------------------------------------------
class EulerKF:
    """x = [roll, pitch, yaw, bias_roll, bias_pitch, bias_yaw]^T.

    use_mag=False: observacion [roll_acc, pitch_acc] (6-DoF).
    use_mag=True : observacion [roll_acc, pitch_acc, yaw_mag] (9-DoF).
    """

    def __init__(
        self,
        use_mag: bool,
        q_angle: float,
        q_bias: float,
        r_acc,
        r_mag: float,
        *,
        q_yaw: float | None = None,
    ):
        self.use_mag = bool(use_mag)
        self.q_angle = float(q_angle)
        self.q_yaw = self.q_angle if q_yaw is None else float(q_yaw)
        self.q_bias = float(q_bias)
        self.r_acc = np.asarray(r_acc, dtype=float)
        self.r_mag = float(r_mag)

        self.x = np.zeros(6, dtype=float)
        self.P = np.eye(6, dtype=float) * 1.0e-2
        self.K = np.zeros((6, 3 if self.use_mag else 2), dtype=float)
        self.initialized = False

        self.H = np.zeros((3 if self.use_mag else 2, 6), dtype=float)
        self.H[0, 0] = 1.0
        self.H[1, 1] = 1.0
        if self.use_mag:
            self.H[2, 2] = 1.0

        self._set_r(self.r_acc, self.r_mag)

    def _set_r(self, r_acc, r_mag: float) -> None:
        r_acc = np.asarray(r_acc, dtype=float)
        if r_acc.ndim == 0:
            r_acc = np.array([float(r_acc), float(r_acc)], dtype=float)
        self.r_acc = r_acc
        self.r_mag = float(r_mag)
        if self.use_mag:
            self.R = np.diag([self.r_acc[0], self.r_acc[1], self.r_mag])
        else:
            self.R = np.diag([self.r_acc[0], self.r_acc[1]])

    def reset(self, euler, bias) -> None:
        self.x = np.array([*euler, *bias], dtype=float)
        self.x[0:3] = wrap_pi_array(self.x[0:3])
        self.P = np.diag([1.0e-2, 1.0e-2, 1.0e-2, 1.0e-4, 1.0e-4, 1.0e-4])
        self.K = np.zeros_like(self.K)
        self.initialized = True

    def predict(self, gyro, dt: float) -> None:
        if not self.initialized or dt <= 0.0:
            return

        # x_{k+1} = F x_k + B u_k
        F = np.eye(6, dtype=float)
        F[0:3, 3:6] = -np.eye(3, dtype=float) * dt

        B = np.zeros((6, 3), dtype=float)
        B[0:3, :] = np.eye(3, dtype=float) * dt

        self.x = F @ self.x + B @ np.asarray(gyro, dtype=float)
        Q = np.diag([self.q_angle, self.q_angle, self.q_yaw] + [self.q_bias] * 3) * dt
        self.P = F @ self.P @ F.T + Q
        self.x[0:3] = wrap_pi_array(self.x[0:3])

    def update(self, measurement, use_mag: bool) -> None:
        if not self.initialized:
            return

        if use_mag and self.use_mag:
            H = self.H
            R = self.R
        else:
            H = self.H[:2]
            R = self.R[:2, :2]

        y = np.asarray(measurement, dtype=float)
        innovation = y - H @ self.x
        for i in range(len(innovation)):
            innovation[i] = wrap_pi(innovation[i])

        S = H @ self.P @ H.T + R
        # K = P H^T S^-1, resuelto sin invertir S explicitamente.
        K = np.linalg.solve(S, H @ self.P).T

        self.x = self.x + K @ innovation
        I = np.eye(6, dtype=float)
        A = I - K @ H
        # Forma de Joseph: mantiene P simetrica y definida positiva.
        self.P = A @ self.P @ A.T + K @ R @ K.T
        self.x[0:3] = wrap_pi_array(self.x[0:3])
        self.K = K

    @property
    def euler(self) -> np.ndarray:
        return self.x[0:3].copy()

    @property
    def bias(self) -> np.ndarray:
        return self.x[3:6].copy()

    @property
    def P_diag(self) -> np.ndarray:
        return np.diag(self.P).copy()

    @property
    def K_norm(self) -> np.ndarray:
        return np.linalg.norm(self.K, axis=1)


# ---------------------------------------------------------------------------
# Estimaciones de un solo sensor
# ---------------------------------------------------------------------------
class GyroIntegrator:
    def __init__(self) -> None:
        self.euler = np.zeros(3, dtype=float)
        self.initialized = False

    def reset(self, euler) -> None:
        self.euler = wrap_pi_array(euler)
        self.initialized = True

    def update(self, gyro, bias, dt: float) -> None:
        if not self.initialized or dt <= 0.0:
            return
        self.euler = wrap_pi_array(
            self.euler + (np.asarray(gyro, dtype=float) - np.asarray(bias, dtype=float)) * dt
        )


# ---------------------------------------------------------------------------
# Calibracion inicial en reposo
# ---------------------------------------------------------------------------
class Calibration:
    """Estima bias del giroscopio y las varianzas de medicion para R."""

    def __init__(
        self,
        seconds: float,
        declination: float,
        r_acc_default: float,
        r_mag_default: float,
    ):
        self.seconds = max(0.0, float(seconds))
        self.declination = float(declination)
        self.r_acc_default = float(r_acc_default)
        self.r_mag_default = float(r_mag_default)

        self.samples: list[tuple[np.ndarray, np.ndarray, np.ndarray | None]] = []
        self.t0: float | None = None
        self.done = self.seconds <= 0.0
        self.just_finished = False

        self.gyro_bias = np.zeros(3, dtype=float)
        self.r_acc = np.array([self.r_acc_default, self.r_acc_default], dtype=float)
        self.r_mag = self.r_mag_default

    def add(self, t: float, acc, gyr, mag) -> None:
        if self.done:
            return

        if self.t0 is None:
            self.t0 = t
        elif t < self.t0:
            # La ESP32 se reinicio: empezar de nuevo.
            self.t0 = t
            self.samples.clear()

        self.samples.append(
            (
                np.asarray(acc, dtype=float).copy(),
                np.asarray(gyr, dtype=float).copy(),
                None if mag is None else np.asarray(mag, dtype=float).copy(),
            )
        )

        if t - self.t0 >= self.seconds:
            self._finish()

    def _finish(self) -> None:
        if len(self.samples) >= 5:
            gyro = np.array([s[1] for s in self.samples], dtype=float)
            self.gyro_bias = gyro.mean(axis=0)

            rolls: list[float] = []
            pitches: list[float] = []
            yaws: list[float] = []
            for acc, _, mag in self.samples:
                roll, pitch = accel_angles(acc)
                rolls.append(roll)
                pitches.append(pitch)
                if mag is not None:
                    yaws.append(mag_heading(roll, pitch, mag, self.declination))

            self.r_acc = np.array(
                [
                    max(float(np.var(rolls)), self.r_acc_default),
                    max(float(np.var(pitches)), self.r_acc_default),
                ],
                dtype=float,
            )
            if len(yaws) >= 5:
                self.r_mag = max(float(np.var(yaws)), self.r_mag_default)

        self.done = True
        self.just_finished = True


# ---------------------------------------------------------------------------
# Trama serie
# ---------------------------------------------------------------------------
def parse_frame(line: bytes):
    """Devuelve (t_us, acc, gyr, mag, mag_ok) o None si la linea no es valida."""
    text = line.decode("ascii", "replace").strip()
    if not text or text.startswith("#"):
        return None

    parts = text.split(",")
    if len(parts) != 11:
        return None

    try:
        t_us = int(parts[0])
        values = [float(p) for p in parts[1:10]]
    except ValueError:
        return None

    if not all(math.isfinite(v) for v in values):
        return None

    mag_ok = parts[10].strip().lower() not in ("", "0", "false", "no")
    acc = np.array(values[0:3], dtype=float)
    gyr = np.array(values[3:6], dtype=float)
    mag = np.array(values[6:9], dtype=float)
    return t_us, acc, gyr, mag, mag_ok


# ---------------------------------------------------------------------------
# Pipeline de filtrado y publicacion
# ---------------------------------------------------------------------------
class Pipeline:
    def __init__(self, args, publisher: zmq.Socket):
        self.args = args
        self.pub = publisher
        self.verbose = bool(args.verbose)
        self.declination = math.radians(float(args.declination))

        self.mag_offset = np.asarray(args.mag_offset, dtype=float)
        self.imu_to_body = np.array([1, 1, 1] if args.imu_z == "up" else [1, -1, -1])
        indices = ["xyz".index(axis) for axis in args.mag_axis]
        self.mag_to_body = np.eye(3)[indices] * np.asarray(args.mag_sign)[:, None]

        self.cal = Calibration(
            seconds=args.calib_seconds,
            declination=self.declination,
            r_acc_default=args.r_acc,
            r_mag_default=args.r_mag,
        )
        q_angle = args.q_angle
        q_yaw = None
        if q_angle is None:
            q_angle = DEFAULT_Q_ANGLE
            q_yaw = DEFAULT_Q_YAW
        self.kf6 = EulerKF(False, q_angle, args.q_bias, args.r_acc, args.r_mag, q_yaw=q_yaw)
        self.kf9 = EulerKF(True, q_angle, args.q_bias, args.r_acc, args.r_mag, q_yaw=q_yaw)
        self.gyro = GyroIntegrator()

        self.last_t_us: int | None = None
        self.last_t = 0.0
        self.initialized = False

        self.stats_t0 = time.monotonic()
        self.stats_n = 0

    def reset_time(self) -> None:
        self.last_t_us = None

    def reset_calibration(self) -> None:
        """Reinicia la calibracion (por ejemplo, tras reconectar la ESP32)."""
        self.cal = Calibration(
            seconds=self.args.calib_seconds,
            declination=self.declination,
            r_acc_default=self.args.r_acc,
            r_mag_default=self.args.r_mag,
        )
        self.initialized = False

    def _map_mag(self, mag) -> np.ndarray:
        return self.mag_to_body @ mag - self.mag_offset

    def _reset_filters(self, euler0, bias) -> None:
        self.kf6.reset(euler0, bias)
        self.kf9.reset(euler0, bias)
        self.gyro.reset(euler0)

    def _apply_calibration(self, euler0) -> None:
        self.kf6._set_r(self.cal.r_acc, self.cal.r_mag)
        self.kf9._set_r(self.cal.r_acc, self.cal.r_mag)
        self._reset_filters(euler0, self.cal.gyro_bias)

    def _send(self, topic: str, payload: dict) -> None:
        data = json.dumps(payload, separators=(",", ":"), allow_nan=False)
        self.pub.send_multipart([topic.encode("ascii"), data.encode("ascii")])

    def _send_kf(self, topic: str, kf: EulerKF, calibrating: bool, mag_used: bool) -> None:
        euler = kf.euler
        self._send(
            topic,
            {
                "t": round(self.last_t, 6),
                "t_us": int(self.last_t_us or 0),
                "euler": r_euler_deg(euler),
                "q": r_list(quat_from_euler(*euler), 6),
                "bias": r_list(kf.bias, 6),
                "P_diag": r_list(kf.P_diag, 8),
                "K_diag": r_list(kf.K_norm, 6),
                "calibrating": calibrating,
                "mag_used": bool(mag_used),
            },
        )

    def process(self, t_us: int, acc, gyr, mag, mag_ok: bool) -> None:
        t = t_us * 1.0e-6

        if self.last_t_us is None:
            dt = 0.01
        else:
            dt = (t_us - self.last_t_us) * 1.0e-6
            if dt <= 0.0 or dt > 0.5:
                dt = 0.01
        dt = min(max(dt, 1.0e-4), 0.1)
        self.last_t_us = int(t_us)
        self.last_t = t

        # En reposo, la fuerza específica apunta hacia arriba (+Z del mundo).
        raw_acc, raw_gyr = acc, gyr
        acc = self.imu_to_body * raw_acc
        gyr = self.imu_to_body * raw_gyr
        mag_cal = self._map_mag(mag) if mag_ok else None

        roll_acc, pitch_acc = accel_angles(acc)
        yaw_mag_acc = (
            mag_heading(roll_acc, pitch_acc, mag_cal, self.declination)
            if mag_cal is not None
            else None
        )
        euler0 = np.array(
            [roll_acc, pitch_acc, 0.0 if yaw_mag_acc is None else yaw_mag_acc],
            dtype=float,
        )

        self.cal.add(t, acc, gyr, mag_cal)
        if self.cal.just_finished:
            self._apply_calibration(euler0)
            self.cal.just_finished = False

        if not self.initialized:
            self._reset_filters(euler0, self.cal.gyro_bias)
            self.initialized = True

        # Prediccion con el giroscopio.
        self.kf6.predict(gyr, dt)
        self.kf9.predict(gyr, dt)

        # Correccion con acelerometro; el 9-DoF agrega el magnetometro.
        self.kf6.update([roll_acc, pitch_acc], use_mag=False)
        if mag_cal is not None:
            yaw_mag_kf = mag_heading(
                self.kf9.euler[0], self.kf9.euler[1], mag_cal, self.declination
            )
            self.kf9.update([roll_acc, pitch_acc, yaw_mag_kf], use_mag=True)
        else:
            self.kf9.update([roll_acc, pitch_acc], use_mag=False)

        self.gyro.update(gyr, self.cal.gyro_bias, dt)

        self._publish(
            t_us,
            t,
            raw_acc,
            raw_gyr,
            mag_cal,
            mag_ok,
            roll_acc,
            pitch_acc,
            yaw_mag_acc,
        )

        self.stats_n += 1
        if self.verbose:
            now = time.monotonic()
            elapsed = now - self.stats_t0
            if elapsed >= 5.0:
                print(
                    f"[{elapsed:5.1f}s] {self.stats_n:5d} muestras "
                    f"({self.stats_n / elapsed:5.1f} Hz) "
                    f"mag={'ok' if mag_ok else 'no'} dt={dt * 1e3:5.2f} ms",
                    flush=True,
                )
                self.stats_t0 = now
                self.stats_n = 0

    def _publish(
        self,
        t_us: int,
        t: float,
        acc,
        gyr,
        mag,
        mag_ok: bool,
        roll_acc: float,
        pitch_acc: float,
        yaw_mag_acc: float | None,
    ) -> None:
        calibrating = not self.cal.done

        self._send(
            TOPIC_RAW,
            {
                "t": round(t, 6),
                "t_us": int(t_us),
                "acc": r_list(acc, 4),
                "gyr": r_list(gyr, 6),
                "mag": r_list(mag, 3) if mag is not None else None,
                "mag_ok": bool(mag_ok),
            },
        )

        self._send_kf(TOPIC_6DOF, self.kf6, calibrating, mag_used=False)
        self._send_kf(TOPIC_9DOF, self.kf9, calibrating, mag_used=mag is not None)

        gyro_euler = self.gyro.euler
        self._send(
            TOPIC_GYRO,
            {
                "t": round(t, 6),
                "t_us": int(t_us),
                "euler": r_euler_deg(gyro_euler),
                "q": r_list(quat_from_euler(*gyro_euler), 6),
                "calibrating": calibrating,
            },
        )

        self._send(
            TOPIC_ACC,
            {
                "t": round(t, 6),
                "t_us": int(t_us),
                "euler": [
                    round(math.degrees(roll_acc), 3),
                    round(math.degrees(pitch_acc), 3),
                    None,
                ],
                "calibrating": calibrating,
            },
        )

        if yaw_mag_acc is not None:
            mag_euler = np.array([roll_acc, pitch_acc, yaw_mag_acc], dtype=float)
            self._send(
                TOPIC_MAG,
                {
                    "t": round(t, 6),
                    "t_us": int(t_us),
                    "yaw": round(math.degrees(yaw_mag_acc), 3),
                    "euler": r_euler_deg(mag_euler),
                    "q": r_list(quat_from_euler(*mag_euler), 6),
                    "calibrating": calibrating,
                },
            )
        else:
            self._send(
                TOPIC_MAG,
                {
                    "t": round(t, 6),
                    "t_us": int(t_us),
                    "yaw": None,
                    "euler": [
                        round(math.degrees(roll_acc), 3),
                        round(math.degrees(pitch_acc), 3),
                        None,
                    ],
                    "calibrating": calibrating,
                },
            )


# ---------------------------------------------------------------------------
# Fuentes de datos
# ---------------------------------------------------------------------------
def run_serial(pipeline: Pipeline, port: str, baud: int) -> None:
    ser = None
    buffer = b""
    last_error = None

    while True:
        if ser is None:
            try:
                kwargs = {"port": port, "baudrate": baud, "timeout": 0.05}
                if sys.platform.startswith("linux"):
                    kwargs["exclusive"] = True
                ser = serial.Serial(**kwargs)
                buffer = b""
                pipeline.reset_time()
                pipeline.reset_calibration()
                print(f"Serie: {port}@{baud}", flush=True)
                last_error = None
            except (serial.SerialException, OSError) as exc:
                available = [p.device for p in serial.tools.list_ports.comports()]
                message = (
                    f"! No se pudo abrir {port}: {exc}\n"
                    f"  Puertos disponibles: {available or '(ninguno)'}"
                )
                if message != last_error:
                    print(message, file=sys.stderr, flush=True)
                    print("  Reintentando cada 2 s...", file=sys.stderr, flush=True)
                    last_error = message
                time.sleep(2.0)
                continue

        try:
            chunk = ser.read(256)
        except (serial.SerialException, OSError) as exc:
            print(f"! Serie desconectada: {exc}", file=sys.stderr, flush=True)
            try:
                ser.close()
            except Exception:
                pass
            ser = None
            continue

        if not chunk:
            continue

        buffer += chunk
        while b"\n" in buffer:
            line, buffer = buffer.split(b"\n", 1)
            frame = parse_frame(line)
            if frame is not None:
                pipeline.process(*frame)


def run_demo(pipeline: Pipeline, rate: float = 100.0) -> None:
    """Genera una trayectoria sintetica para probar sin hardware."""
    period = 1.0 / rate
    t0 = time.monotonic()
    next_t = t0
    calib = pipeline.args.calib_seconds
    mag_world = np.array([40.0, 0.0, -20.0], dtype=float)  # norte, oeste, arriba [uT]

    while True:
        now = time.monotonic()
        if now < next_t:
            time.sleep(next_t - now)
        next_t += period
        if now - next_t > 1.0:
            next_t = now

        t = next_t - t0
        if t < calib:
            roll = pitch = yaw = 0.0
            droll = dpitch = dyaw = 0.0
        else:
            tt = t - calib
            roll = math.radians(10.0) * math.sin(0.6 * tt)
            pitch = math.radians(6.0) * math.sin(0.4 * tt)
            yaw = math.radians(30.0) * tt
            droll = math.radians(10.0) * 0.6 * math.cos(0.6 * tt)
            dpitch = math.radians(6.0) * 0.4 * math.cos(0.4 * tt)
            dyaw = math.radians(30.0)

        R = rotation_matrix(roll, pitch, yaw)
        acc = R.T @ np.array([0.0, 0.0, G])
        mag = R.T @ mag_world

        # Velocidad angular del cuerpo para la secuencia ZYX.
        p = droll - dyaw * math.sin(pitch)
        q = dpitch * math.cos(roll) + dyaw * math.sin(roll) * math.cos(pitch)
        r = -dpitch * math.sin(roll) + dyaw * math.cos(roll) * math.cos(pitch)
        gyr = np.array([p, q, r], dtype=float)

        acc = acc + np.random.normal(0.0, 0.05, 3)
        gyr = gyr + np.random.normal(0.0, 0.002, 3)
        mag = mag + np.random.normal(0.0, 0.3, 3)

        # Simular las lecturas en los ejes físicos, como en la trama serie.
        pipeline.process(int(t * 1.0e6), pipeline.imu_to_body * acc,
                         pipeline.imu_to_body * gyr,
                         pipeline.mag_to_body.T @ (mag + pipeline.mag_offset), True)


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------
def parse_vector(text: str, length: int, name: str) -> list[float]:
    try:
        values = [float(v) for v in text.split(",")]
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f"{name} debe ser una lista de numeros") from exc
    if len(values) != length:
        raise argparse.ArgumentTypeError(f"{name} debe tener {length} valores")
    return values


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Lee la ESP32 por serie, filtra la orientacion y publica por ZeroMQ."
    )
    parser.add_argument("--port", default="/dev/ttyUSB0", help="puerto serie")
    parser.add_argument("--baud", type=int, default=921600, help="velocidad serie")
    parser.add_argument(
        "--bind",
        default="tcp://*:5556",
        help="endpoint ZeroMQ donde hace bind el PUB",
    )
    parser.add_argument(
        "--calib-seconds",
        type=float,
        default=2.0,
        help="segundos en reposo para calibrar bias y R (0 = desactivar)",
    )
    parser.add_argument(
        "--declination",
        type=float,
        default=0.0,
        help="declinacion magnetica en grados (positiva al este)",
    )
    parser.add_argument(
        "--mag-offset",
        default="-4.81,34.17,-6.98",
        help="offset de hierro duro en uT: x,y,z (marco ya mapeado)",
    )
    parser.add_argument("--imu-z", choices=["up", "down"], default="up",
                        help="sentido del +Z del BMI160 con +X hacia el frente")
    parser.add_argument(
        "--mag-axis",
        default="yxz",
        help="permutacion de ejes del magnetometro, por ejemplo xyz o xzy",
    )
    parser.add_argument(
        "--mag-sign",
        default="1,-1,1",
        help="signos de los ejes del magnetometro: sx,sy,sz",
    )
    parser.add_argument(
        "--q-angle",
        type=float,
        help="varianza de proceso comun a los tres angulos (rad^2/s); "
        "por defecto: 1e-4 para roll y pitch, 1e-3 para yaw",
    )
    parser.add_argument(
        "--q-bias",
        type=float,
        default=DEFAULT_Q_BIAS,
        help="varianza de proceso del bias (rad^2/s^3)",
    )
    parser.add_argument(
        "--r-acc",
        type=float,
        default=DEFAULT_R_ACC,
        help="varianza de medicion del acelerometro (rad^2)",
    )
    parser.add_argument(
        "--r-mag",
        type=float,
        default=DEFAULT_R_MAG,
        help="varianza de medicion del magnetometro (rad^2)",
    )
    parser.add_argument(
        "--no-calib",
        action="store_true",
        help="no calibrar al inicio (usa bias=0 y R por defecto)",
    )
    parser.add_argument(
        "--demo",
        action="store_true",
        help="generar datos sinteticos en vez de leer el puerto serie",
    )
    parser.add_argument(
        "--verbose",
        action="store_true",
        help="imprimir estadisticas cada 5 s",
    )
    return parser


def main() -> int:
    parser = build_parser()
    args = parser.parse_args()

    try:
        args.mag_offset = parse_vector(args.mag_offset, 3, "--mag-offset")
        args.mag_sign = parse_vector(args.mag_sign, 3, "--mag-sign")
    except argparse.ArgumentTypeError as exc:
        parser.error(str(exc))

    args.mag_axis = args.mag_axis.lower()
    if sorted(args.mag_axis) != ["x", "y", "z"]:
        parser.error("--mag-axis debe ser una permutacion de xyz")
    if any(v not in (-1.0, 1.0) for v in args.mag_sign):
        parser.error("--mag-sign solo admite valores 1 o -1")

    if args.no_calib:
        args.calib_seconds = 0.0

    context = zmq.Context()
    publisher = context.socket(zmq.PUB)
    publisher.setsockopt(zmq.LINGER, 0)

    try:
        publisher.bind(args.bind)
    except zmq.ZMQError as exc:
        print(f"! No se pudo hacer bind en {args.bind}: {exc}", file=sys.stderr)
        publisher.close(0)
        context.term()
        return 1

    print(f"ZeroMQ PUB en {args.bind}", flush=True)
    if args.demo:
        print("Modo demo: datos sinteticos.", flush=True)

    pipeline = Pipeline(args, publisher)

    try:
        if args.demo:
            run_demo(pipeline)
        else:
            run_serial(pipeline, args.port, args.baud)
    except KeyboardInterrupt:
        print("\nCerrando.", flush=True)
    finally:
        publisher.close(0)
        context.term()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())

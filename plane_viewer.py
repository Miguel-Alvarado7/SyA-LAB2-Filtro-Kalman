#!/usr/bin/env python3
"""Visor 3D del BMI160: avion que sigue la orientacion del sensor.

Cadena de datos:

    ESP32 (src/main.cpp) --serial--> zmq_bridge.py --ZMQ PUB-->
        plane_viewer.py --SSE--> navegador (Three.js en viewer/)

El visor estima la actitud con un filtro complementario de Mahony
(giroscopio + acelerometro) y la envia al navegador a la frecuencia de
entrada (~100 Hz). La posicion se integra a partir de la aceleracion con
amortiguamiento: es solo una ayuda visual, la doble integracion deriva.

Uso:
    # Terminal 1: puente serie -> ZMQ
    python3 zmq_bridge.py --port /dev/ttyUSB0

    # Terminal 2: visor
    python3 plane_viewer.py
    # abrir http://127.0.0.1:8000

    # Sin hardware (movimiento sintetico de demostracion)
    python3 plane_viewer.py --demo

Requiere pyzmq (para el modo en vivo). Three.js ya viene incluido en
viewer/three.module.min.js, no hace falta internet.
"""

from __future__ import annotations

import argparse
import json
import math
import mimetypes
import os
import queue
import struct
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlsplit

try:
    import zmq
except ImportError:  # el modo --demo tambien funciona sin pyzmq
    zmq = None

VIEWER_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "viewer")
G = 9.80665  # m/s^2

# Posicion visual: integracion amortiguada y acotada para que el avion no se
# escape de la escena por la deriva del acelerometro.
POS_TAU = 1.1        # constante de tiempo del amortiguamiento (s)
POS_DEADBAND = 0.06  # m/s^2, ignora ruido/bias pequeno
POS_LIMIT = 3.0      # m, radio maximo alrededor del origen


# ---------------------------------------------------------------------------
# Utilidades de cuaterniones
# ---------------------------------------------------------------------------
def _clamp(value: float, lo: float, hi: float) -> float:
    return lo if value < lo else hi if value > hi else value


def _mean(points) -> tuple[float, float, float]:
    n = len(points)
    if n == 0:
        return (0.0, 0.0, 0.0)
    sx = sum(p[0] for p in points)
    sy = sum(p[1] for p in points)
    sz = sum(p[2] for p in points)
    return (sx / n, sy / n, sz / n)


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


def euler_from_quat(q) -> tuple[float, float, float]:
    """Roll, pitch, yaw (rad) en convencion aeronautica ZYX."""
    w, x, y, z = q
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch = math.asin(_clamp(2.0 * (w * y - z * x), -1.0, 1.0))
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return roll, pitch, yaw


def quat_rotate(q, v) -> tuple[float, float, float]:
    """Rota el vector v del marco del sensor al marco mundo."""
    w, x, y, z = q
    vx, vy, vz = v
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return (
        vx + w * tx + (y * tz - z * ty),
        vy + w * ty + (z * tx - x * tz),
        vz + w * tz + (x * ty - y * tx),
    )


# ---------------------------------------------------------------------------
# Filtro de actitud (Mahony, IMU de 6 ejes)
# ---------------------------------------------------------------------------
class MahonyFilter:
    """Filtro complementario no lineal para acelerometro + giroscopio.

    Convencion del sensor: X = morro, Y = izquierda, Z = arriba (marco
    derecho). El cuaternion rota del marco del sensor al marco mundo con +Z
    arriba. El acelerometro (gravedad) corrige roll/pitch; el yaw solo puede
    venir del giroscopio, por lo que deriva lentamente.
    """

    def __init__(self, kp: float = 2.2, ki: float = 0.15):
        self.kp = kp
        self.ki = ki
        self.q = [1.0, 0.0, 0.0, 0.0]
        self.integral = [0.0, 0.0, 0.0]

    def reset(self, accel=(0.0, 0.0, G)) -> None:
        ax, ay, az = accel
        if abs(ax) + abs(ay) + abs(az) < 1e-6:
            self.q = [1.0, 0.0, 0.0, 0.0]
        else:
            roll = math.atan2(ay, az)
            pitch = math.atan2(-ax, math.hypot(ay, az))
            self.q = quat_from_euler(roll, pitch, 0.0)
        self.integral = [0.0, 0.0, 0.0]

    def update(self, gyro, accel, dt: float) -> None:
        gx, gy, gz = gyro
        ax, ay, az = accel

        an = math.sqrt(ax * ax + ay * ay + az * az)
        # Solo corrige con el acelerometro si su modulo es parecido a 1 g
        # (evita reacciones lineales fuertes del avion/mano).
        if an > 1e-3 and abs(an - G) < 0.4 * G:
            ax, ay, az = ax / an, ay / an, az / an
            q0, q1, q2, q3 = self.q
            # Direccion estimada de la gravedad (mundo +Z) en el marco cuerpo.
            vx = 2.0 * (q1 * q3 - q0 * q2)
            vy = 2.0 * (q0 * q1 + q2 * q3)
            vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3
            ex = ay * vz - az * vy
            ey = az * vx - ax * vz
            ez = ax * vy - ay * vx
            for i, err in enumerate((ex, ey, ez)):
                self.integral[i] = _clamp(self.integral[i] + err * dt, -0.3, 0.3)
            gx += self.kp * ex + self.ki * self.integral[0]
            gy += self.kp * ey + self.ki * self.integral[1]
            gz += self.kp * ez + self.ki * self.integral[2]

        # Integracion: q_dot = 0.5 * q (x) [0, gyro]
        q0, q1, q2, q3 = self.q
        qd0 = 0.5 * (-q1 * gx - q2 * gy - q3 * gz)
        qd1 = 0.5 * (q0 * gx + q2 * gz - q3 * gy)
        qd2 = 0.5 * (q0 * gy - q1 * gz + q3 * gx)
        qd3 = 0.5 * (q0 * gz + q1 * gy - q2 * gx)
        w = q0 + qd0 * dt
        x = q1 + qd1 * dt
        y = q2 + qd2 * dt
        z = q3 + qd3 * dt
        norm = math.sqrt(w * w + x * x + y * y + z * z) or 1.0
        self.q = [w / norm, x / norm, y / norm, z / norm]


def integrate_position(q, accel, dt: float, pos, vel) -> None:
    """Integra la aceleracion lineal (mundo) con amortiguamiento y tope."""
    ax, ay, az = quat_rotate(q, accel)
    az -= G  # quita la gravedad (mundo +Z arriba)

    if math.sqrt(ax * ax + ay * ay + az * az) < POS_DEADBAND:
        ax = ay = az = 0.0

    decay = math.exp(-dt / POS_TAU)
    for i, a in enumerate((ax, ay, az)):
        vel[i] = (vel[i] + a * dt) * decay
        pos[i] += vel[i] * dt

    radius = math.sqrt(pos[0] ** 2 + pos[1] ** 2 + pos[2] ** 2)
    if radius > POS_LIMIT:
        scale = POS_LIMIT / radius
        for i in range(3):
            pos[i] *= scale
            vel[i] *= scale


# ---------------------------------------------------------------------------
# Pipeline: calibracion, filtro, posicion y mensajes para el navegador
# ---------------------------------------------------------------------------
class AttitudePipeline:
    """Convierte muestras crudas del IMU en el estado que consume el visor."""

    def __init__(
        self,
        calib_seconds: float = 1.5,
        mode: str = "live",
        integrate_pos: bool = True,
    ):
        self._lock = threading.Lock()
        self._filter = MahonyFilter()
        self._mode = mode
        self._integrate_pos = integrate_pos
        self._bias = [0.0, 0.0, 0.0]
        self._pos = [0.0, 0.0, 0.0]
        self._vel = [0.0, 0.0, 0.0]
        self._last_t: float | None = None
        self._last_accel = (0.0, 0.0, G)
        self._rate = 0.0
        self._state = "running"
        self._calib = None
        self._calib_seconds = calib_seconds
        self._reset_flag = True
        if calib_seconds > 0.0:
            self.begin_calibration(calib_seconds)

    # -- API publica (llamada desde hilos HTTP / fuente de datos) -----------
    def begin_calibration(self, seconds: float) -> None:
        with self._lock:
            self._state = "calib"
            self._calib = {
                "target": max(0.3, float(seconds)),
                "t0": None,
                "acc": [],
                "gyr": [],
            }
            self._reset_flag = True

    def request_reset(self) -> None:
        with self._lock:
            self._filter.reset(self._last_accel)
            self._pos = [0.0, 0.0, 0.0]
            self._vel = [0.0, 0.0, 0.0]
            self._reset_flag = True

    def seed(self, accel) -> None:
        """Fija la actitud inicial (usado por el modo demo)."""
        with self._lock:
            self._filter.reset(accel)
            self._last_accel = accel
            self._reset_flag = True

    # -- Procesado ---------------------------------------------------------
    def process(self, accel, gyro, now: float | None = None) -> dict | None:
        now = time.monotonic() if now is None else now

        with self._lock:
            dt = 0.0
            if self._last_t is not None:
                dt = now - self._last_t
                if dt <= 0.0:
                    dt = 0.0
                elif dt > 0.5:
                    dt = 0.5
            self._last_t = now
            self._last_accel = accel
            if dt > 0.0:
                inst = 1.0 / dt
                self._rate = (
                    min(inst, 500.0)
                    if self._rate <= 0.0
                    else self._rate * 0.9 + min(inst, 500.0) * 0.1
                )

            if self._state == "calib":
                return self._process_calibration(accel, gyro, now)

            gyro_c = (
                gyro[0] - self._bias[0],
                gyro[1] - self._bias[1],
                gyro[2] - self._bias[2],
            )
            if dt > 0.0:
                self._filter.update(gyro_c, accel, dt)
                if self._integrate_pos:
                    integrate_position(self._filter.q, accel, dt, self._pos, self._vel)

            return self._make_message(accel, gyro)

    def _process_calibration(self, accel, gyro, now: float) -> dict:
        calib = self._calib
        if calib is None:  # defensivo
            self._state = "running"
            return self._make_message(accel, gyro)

        if calib["t0"] is None:
            calib["t0"] = now
        calib["acc"].append(accel)
        calib["gyr"].append(gyro)

        elapsed = now - calib["t0"]
        progress = min(1.0, elapsed / calib["target"])

        if progress >= 1.0 and len(calib["gyr"]) >= 5:
            self._bias = list(_mean(calib["gyr"]))
            self._filter.reset(_mean(calib["acc"]))
            self._pos = [0.0, 0.0, 0.0]
            self._vel = [0.0, 0.0, 0.0]
            self._state = "running"
            self._calib = None
            self._reset_flag = True
            return self._make_message(accel, gyro, mode_override="calib", cal=1.0)

        return self._make_message(accel, gyro, mode_override="calib", cal=progress)

    def _make_message(self, accel, gyro, mode_override=None, cal=None) -> dict:
        q = self._filter.q
        roll, pitch, yaw = euler_from_quat(q)
        msg = {
            "q": [round(c, 5) for c in q],
            "e": [round(math.degrees(a), 1) for a in (roll, pitch, yaw)],
            "a": [round(float(a), 3) for a in accel],
            "g": [round(float(g), 4) for g in gyro],
            "p": [round(p, 4) for p in self._pos],
            "b": [round(b, 4) for b in self._bias],
            "hz": round(self._rate, 1),
            "mode": mode_override or self._mode,
            "reset": self._reset_flag,
        }
        if cal is not None:
            msg["cal"] = round(cal, 3)
        self._reset_flag = False
        return msg


# ---------------------------------------------------------------------------
# Reparto de mensajes a los clientes SSE
# ---------------------------------------------------------------------------
class Hub:
    def __init__(self):
        self._clients: set[queue.Queue] = set()
        self._lock = threading.Lock()

    def register(self) -> queue.Queue:
        q: queue.Queue = queue.Queue(maxsize=16)
        with self._lock:
            self._clients.add(q)
        return q

    def unregister(self, q: queue.Queue) -> None:
        with self._lock:
            self._clients.discard(q)

    @property
    def count(self) -> int:
        with self._lock:
            return len(self._clients)

    def publish(self, msg: dict) -> None:
        data = json.dumps(msg, separators=(",", ":"))
        with self._lock:
            clients = list(self._clients)
        for q in clients:
            try:
                q.put_nowait(data)
            except queue.Full:
                try:
                    q.get_nowait()
                except queue.Empty:
                    pass
                try:
                    q.put_nowait(data)
                except queue.Full:
                    pass


# ---------------------------------------------------------------------------
# Servidor HTTP + SSE
# ---------------------------------------------------------------------------
class ViewerServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True

    def __init__(self, addr, handler, hub, pipeline, stop_event, calib_seconds):
        super().__init__(addr, handler)
        self.hub = hub
        self.pipeline = pipeline
        self.stop_event = stop_event
        self.calib_seconds = calib_seconds


class ViewerHandler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"
    server_version = "BMI160Viewer/1.0"

    # Silencia el log por peticion (SSE y sondeos serian muy ruidosos).
    def log_message(self, fmt, *args):
        pass

    # -- GET ---------------------------------------------------------------
    def do_GET(self):
        path = urlsplit(self.path).path
        if path == "/events":
            self._serve_events()
            return
        if path == "/favicon.ico":
            self._empty(204)
            return
        if path in ("/", "/index.html"):
            self._serve_file("index.html")
            return
        self._serve_static(path)

    # -- POST --------------------------------------------------------------
    def do_POST(self):
        length = int(self.headers.get("Content-Length") or 0)
        if length:
            self.rfile.read(length)
        path = urlsplit(self.path).path
        if path == "/api/reset":
            self.server.pipeline.request_reset()
            self._json({"ok": True})
        elif path == "/api/calibrate":
            self.server.pipeline.begin_calibration(self.server.calib_seconds)
            self._json({"ok": True, "seconds": self.server.calib_seconds})
        else:
            self._json({"ok": False, "error": "not found"}, code=404)

    # -- Helpers -----------------------------------------------------------
    def _empty(self, code: int):
        self.send_response(code)
        self.send_header("Content-Length", "0")
        self.end_headers()

    def _json(self, obj, code: int = 200):
        data = json.dumps(obj).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def _serve_static(self, path: str):
        name = path.lstrip("/")
        if not name or name.startswith(".") or ".." in name.split("/"):
            self._not_found()
            return
        self._serve_file(name)

    def _serve_file(self, name: str):
        base = os.path.realpath(VIEWER_DIR)
        full = os.path.realpath(os.path.join(base, name))
        if os.path.commonpath([base, full]) != base or not os.path.isfile(full):
            self._not_found()
            return
        try:
            with open(full, "rb") as fh:
                data = fh.read()
        except OSError:
            self._not_found()
            return

        ctype = mimetypes.guess_type(name)[0] or "application/octet-stream"
        if name.endswith(".js"):
            ctype = "text/javascript; charset=utf-8"
        elif name.endswith(".css"):
            ctype = "text/css; charset=utf-8"
        elif name.endswith(".html"):
            ctype = "text/html; charset=utf-8"
        elif name.endswith(".svg"):
            ctype = "image/svg+xml"

        self.send_response(200)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def _not_found(self):
        data = b"No encontrado\n"
        self.send_response(404)
        self.send_header("Content-Type", "text/plain; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def _serve_events(self):
        hub = self.server.hub
        q = hub.register()
        try:
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Connection", "keep-alive")
            self.send_header("X-Accel-Buffering", "no")
            self.end_headers()
            self.wfile.write(b"retry: 1000\n\n")
            self.wfile.flush()

            while not self.server.stop_event.is_set():
                try:
                    data = q.get(timeout=5.0)
                except queue.Empty:
                    self.wfile.write(b": ping\n\n")
                else:
                    self.wfile.write(b"data: " + data.encode("utf-8") + b"\n\n")
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError, OSError):
            pass
        finally:
            hub.unregister(q)
            self.close_connection = True


# ---------------------------------------------------------------------------
# Fuentes de datos
# ---------------------------------------------------------------------------
def live_source(endpoint: str, pipeline: AttitudePipeline, hub: Hub, stop: threading.Event):
    """Lee mensajes float32[6] del bridge ZMQ y los publica al navegador."""
    if zmq is None:
        print(
            "Falta pyzmq. Instala con:  pip install pyzmq\n"
            "Mientras tanto puedes probar el visor con --demo.",
            file=sys.stderr,
        )
        return

    ctx = zmq.Context()
    sock = ctx.socket(zmq.SUB)
    sock.setsockopt(zmq.SUBSCRIBE, b"")
    sock.setsockopt(zmq.RCVTIMEO, 250)
    sock.setsockopt(zmq.LINGER, 0)
    sock.connect(endpoint)

    try:
        while not stop.is_set():
            try:
                raw = sock.recv()
            except zmq.Again:
                continue
            if len(raw) != 24:
                continue
            acc = struct.unpack_from("<3f", raw, 0)
            gyr = struct.unpack_from("<3f", raw, 12)
            msg = pipeline.process(acc, gyr)
            if msg is not None:
                hub.publish(msg)
    finally:
        sock.close(0)
        ctx.term()


def demo_source(pipeline: AttitudePipeline, hub: Hub, stop: threading.Event, fps: float = 100.0):
    """Genera una actitud fisicamente coherente para probar sin hardware."""
    t0 = time.monotonic()
    period = 1.0 / fps

    def angles(t):
        roll = math.radians(28.0) * math.sin(0.7 * t)
        pitch = math.radians(18.0) * math.sin(0.5 * t + 0.7)
        yaw = math.radians(50.0) * math.sin(0.25 * t)
        return roll, pitch, yaw

    def accel_of(roll, pitch, yaw):
        q = quat_from_euler(roll, pitch, yaw)
        inv = [q[0], -q[1], -q[2], -q[3]]
        return quat_rotate(inv, (0.0, 0.0, G))  # gravedad en el marco cuerpo

    r0, p0, y0 = angles(0.0)
    pipeline.seed(accel_of(r0, p0, y0))

    while not stop.is_set():
        t = time.monotonic() - t0
        roll, pitch, yaw = angles(t)

        # Derivadas de los angulos y cinematica de velocidades angulares.
        roll_d = math.radians(28.0) * 0.7 * math.cos(0.7 * t)
        pitch_d = math.radians(18.0) * 0.5 * math.cos(0.5 * t + 0.7)
        yaw_d = math.radians(50.0) * 0.25 * math.cos(0.25 * t)
        p_rate = roll_d - yaw_d * math.sin(pitch)
        q_rate = pitch_d * math.cos(roll) + yaw_d * math.cos(pitch) * math.sin(roll)
        r_rate = -pitch_d * math.sin(roll) + yaw_d * math.cos(pitch) * math.cos(roll)

        msg = pipeline.process(
            accel_of(roll, pitch, yaw),
            (p_rate, q_rate, r_rate),
            time.monotonic(),
        )
        if msg is not None:
            # Trayectoria bonita e independiente del integrador (es un demo).
            # Amplitud mayor que la envergadura para que se aprecie el vuelo.
            msg["p"] = [
                round(2.4 * math.sin(0.45 * t), 4),
                round(1.9 * math.cos(0.35 * t), 4),
                round(0.7 * math.sin(0.6 * t), 4),
            ]
            msg["mode"] = "demo"
            hub.publish(msg)
        time.sleep(period)


# ---------------------------------------------------------------------------
# main
# ---------------------------------------------------------------------------
def main(argv=None) -> int:
    ap = argparse.ArgumentParser(
        description="Visor 3D del BMI160 (ZMQ -> navegador).",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    ap.add_argument("--connect", default="tcp://127.0.0.1:5555",
                    help="endpoint ZMQ PUB del bridge")
    ap.add_argument("--http-host", default="127.0.0.1",
                    help="interfaz donde escucha el servidor web")
    ap.add_argument("--http-port", type=int, default=8000,
                    help="puerto del servidor web")
    ap.add_argument("--demo", action="store_true",
                    help="movimiento sintetico, sin sensor ni bridge")
    ap.add_argument("--calib-seconds", type=float, default=1.5,
                    help="duracion de la calibracion inicial del giroscopio (0 = off)")
    ap.add_argument("--no-position", action="store_true",
                    help="desactiva la integracion de posicion")
    args = ap.parse_args(argv)

    calib = 0.0 if args.demo else max(0.0, args.calib_seconds)
    pipeline = AttitudePipeline(
        calib_seconds=calib,
        mode="demo" if args.demo else "live",
        integrate_pos=not args.no_position,
    )
    hub = Hub()
    stop = threading.Event()

    if args.demo:
        source = threading.Thread(
            target=demo_source, args=(pipeline, hub, stop), daemon=True, name="demo"
        )
    else:
        if zmq is None:
            print(
                "Falta pyzmq (necesario para leer del bridge).\n"
                "  pip install pyzmq\n"
                "Para probar sin hardware:  python3 plane_viewer.py --demo",
                file=sys.stderr,
            )
            return 1
        source = threading.Thread(
            target=live_source, args=(args.connect, pipeline, hub, stop),
            daemon=True, name="zmq",
        )
    source.start()

    try:
        httpd = ViewerServer(
            (args.http_host, args.http_port),
            ViewerHandler,
            hub,
            pipeline,
            stop,
            args.calib_seconds,
        )
    except OSError as exc:
        stop.set()
        print(f"No se pudo abrir {args.http_host}:{args.http_port}: {exc}", file=sys.stderr)
        return 1

    shown_host = "127.0.0.1" if args.http_host in ("0.0.0.0", "") else args.http_host
    print()
    print("  Visor 3D BMI160")
    print(f"  > Abre en el navegador: http://{shown_host}:{args.http_port}")
    if args.demo:
        print("  > Datos: DEMO (sin sensor)")
    else:
        print(f"  > Datos: ZMQ {args.connect}")
        if calib > 0:
            print(f"  > Calibracion inicial: {calib:.1f} s (deja el sensor quieto)")
    print("  > Ctrl+C para salir")
    print(flush=True)

    try:
        httpd.serve_forever(poll_interval=0.2)
    except KeyboardInterrupt:
        print("\nCerrando...")
    finally:
        stop.set()
        httpd.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

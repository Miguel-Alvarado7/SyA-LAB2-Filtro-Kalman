#!/usr/bin/env python3
"""Puente Serial -> ZeroMQ (y opcionalmente Teleplot UDP) para el BMI160.

Lee por puerto serie las lineas teleplot ">nombre:valor" del ESP32 y publica
los 6 canales como UN solo mensaje ZeroMQ binario compacto (24 bytes):

    payload = float32[6] little-endian = [acc_x, acc_y, acc_z, gyr_x, gyr_y, gyr_z]

Uso:
    python3 zmq_bridge.py                          # /dev/ttyUSB0, bind tcp://*:5555
    python3 zmq_bridge.py --port /dev/ttyUSB1
    python3 zmq_bridge.py --teleplot 127.0.0.1:47269     # reenvia a Teleplot
    python3 zmq_bridge.py --teleplot teleplot.fr:47269

Suscriptor de ejemplo:
    python3 -c "import zmq,struct; s=zmq.Context().socket(zmq.SUB); s.connect('tcp://127.0.0.1:5555'); s.setsockopt(zmq.SUBSCRIBE,b''); print(struct.unpack('<6f', s.recv()))"
"""
import argparse
import os
import socket
import struct
import sys
import time

import serial
import serial.tools.list_ports
import zmq

CHANNELS = ["acc_x", "acc_y", "acc_z", "gyr_x", "gyr_y", "gyr_z"]
NCHAN = len(CHANNELS)
PACK = struct.Struct("<6f")  # 24 bytes


def parse_line(buf, vals, tele_sock, tele_addr):
    """Procesa una linea; devuelve (payload|None). vals = dict acumulador."""
    line = buf.strip()
    if not line.startswith(">"):
        return None
    name, _, num = line[1:].partition(":")
    if name not in CHANNELS:
        return None
    try:
        vals[name] = float(num)
    except ValueError:
        return None

    # Envia a Teleplot UDP (formato teleplot: "nombre:valor|g")
    if tele_sock is not None:
        tele_sock.sendto(f"{name}:{num}|g".encode(), tele_addr)

    if name == CHANNELS[-1] and all(c in vals for c in CHANNELS):
        payload = PACK.pack(*(vals[c] for c in CHANNELS))
        vals.clear()
        return payload
    return None


def port_users(device):
    """Devuelve [(pid, nombre)] de los procesos con `device` abierto (Linux)."""
    if not sys.platform.startswith("linux"):
        return []
    target = os.path.realpath(device)
    users = []
    for entry in os.listdir("/proc"):
        if not entry.isdigit():
            continue
        fd_dir = f"/proc/{entry}/fd"
        try:
            fds = os.listdir(fd_dir)
        except OSError:
            continue
        for fd in fds:
            try:
                if os.path.realpath(os.path.join(fd_dir, fd)) != target:
                    continue
            except OSError:
                continue
            try:
                with open(f"/proc/{entry}/comm", encoding="utf-8", errors="replace") as fh:
                    name = fh.read().strip()
            except OSError:
                name = "?"
            users.append((int(entry), name or "?"))
            break
    return users


def open_serial(port, baud):
    kwargs = {"port": port, "baudrate": baud, "timeout": 0.05}
    if os.name == "posix":
        # Evita que otro programa (monitor serie del IDE) se cuele despues.
        kwargs["exclusive"] = True
    return serial.Serial(**kwargs)


def wait_for_serial(port, baud):
    """Abre el puerto; si esta ocupado o no existe, reintenta hasta lograrlo."""
    last_msg = None
    while True:
        holders = port_users(port)
        if holders:
            who = ", ".join(f"{name} (PID {pid})" for pid, name in holders)
            msg = (f"! {port} esta ocupado por: {who}\n"
                   "  Cierra el monitor serie (VS Code / PlatformIO) u otro programa.")
        else:
            try:
                ser = open_serial(port, baud)
                print(f"Conectado a {port}@{baud}")
                return ser
            except (serial.SerialException, OSError) as e:
                available = [p.device for p in serial.tools.list_ports.comports()]
                msg = (f"! No se pudo abrir {port}: {e}\n"
                       f"  Puertos disponibles: {available or '(ninguno)'}")
        if msg != last_msg:
            print(msg, file=sys.stderr)
            print("  Reintentando cada 2 s... (Ctrl+C para salir)", file=sys.stderr)
            last_msg = msg
        time.sleep(2.0)


def main():
    ap = argparse.ArgumentParser(description="Serial -> ZeroMQ bridge (BMI160)")
    ap.add_argument("--port", default="/dev/ttyUSB0", help="puerto serie (default /dev/ttyUSB0)")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--bind", default="tcp://0.0.0.0:5555", help="endpoint ZMQ a hacer bind (default tcp://*:5555)")
    ap.add_argument("--teleplot", metavar="ADDR:PORT", default=None,
                    help="reenviar tambien a Teleplot por UDP, ej: 127.0.0.1:47269")
    args = ap.parse_args()

    # Puerto serie
    try:
        ser = serial.Serial(args.port, args.baud, timeout=0.05)
    except serial.SerialException as e:
        print(f"Error abriendo {args.port}: {e}", file=sys.stderr)
        print("Puertos disponibles:", [p.device for p in serial.tools.list_ports.comports()],
              file=sys.stderr)
        sys.exit(1)

    # ZeroMQ PUB (bind: los SUB conectan a nosotros)
    ctx = zmq.Context()
    pub = ctx.socket(zmq.PUB)
    pub.bind(args.bind)

    # Teleplot UDP opcional
    tele_sock = None
    tele_addr = None
    if args.teleplot:
        host, _, port = args.teleplot.partition(":")
        tele_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        tele_addr = (host, int(port or 47269))

    print(f"Serie: {args.port}@{args.baud} | ZMQ bind: {args.bind}"
          + (f" | Teleplot UDP: {args.teleplot}" if args.teleplot else ""))
    print("Esperando lineas '>canal:valor'... Ctrl+C para salir.")

    vals = {}
    buf = b""
    nmsg = 0
    nbytes = 0
    last_stats = time.monotonic()
    last_msg = time.monotonic()

    try:
        while True:
            chunk = ser.read(256)
            if chunk:
                buf += chunk
                nbytes += len(chunk)
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    try:
                        payload = parse_line(line.decode("ascii", "replace"), vals,
                                             tele_sock, tele_addr)
                    except Exception as e:
                        print(f"parse: {e}", file=sys.stderr)
                        continue
                    if payload:
                        pub.send(payload)
                        nmsg += 1
                        last_msg = time.monotonic()

            now = time.monotonic()
            if now - last_stats >= 5.0:
                dt = now - last_stats
                print(f"[{now:8.1f}s] {nmsg} msgs ({nmsg/dt:5.1f} Hz) "
                      f"rx={nbytes} B ({8*nbytes/dt/1000:.1f} kbit/s)")
                if now - last_msg > 1.0:
                    print("  ! sin mensajes (¿desconecto el ESP32?)")
                nmsg = 0
                nbytes = 0
                last_stats = now
    except KeyboardInterrupt:
        print("\nCerrando.")
    finally:
        ser.close()
        pub.close()
        ctx.term()
        if tele_sock:
            tele_sock.close()


if __name__ == "__main__":
    main()

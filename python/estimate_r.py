"""Estima R en reposo a partir de las muestras de ZeroMQ (imu/raw)."""

import argparse
import json
import math

import numpy as np
import zmq

from bridge_kalman import TOPIC_RAW, accel_angles, mag_heading


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--connect", default="tcp://127.0.0.1:5556")
    parser.add_argument("--seconds", type=float, default=60)
    parser.add_argument("--imu-z", choices=["up", "down"], default="up",
                        help="usar la misma opción que en el puente")
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error("--seconds debe ser positivo y finito")

    tilt = []
    headings = []
    first_t = last_t = None
    accel_signs = np.array([1, 1, 1] if args.imu_z == "up" else [1, -1, -1])
    try:
        with zmq.Context() as ctx, ctx.socket(zmq.SUB) as sub:
            sub.setsockopt_string(zmq.SUBSCRIBE, TOPIC_RAW)
            sub.connect(args.connect)
            print(f"Mantén la placa quieta durante {args.seconds:g} s. "
                  "Esperando muestras…", flush=True)
            while sub.poll(5000):
                topic, payload = sub.recv_multipart()
                if topic != TOPIC_RAW.encode("ascii"):
                    continue
                data = json.loads(payload)
                t = data["t_us"]
                acc = np.asarray(data["acc"], dtype=float)
                if acc.shape != (3,) or not np.isfinite(acc).all() or not acc.any():
                    continue
                if last_t is not None and t <= last_t:
                    parser.exit(1, "El reloj de la ESP32 retrocedió o se repitió. Repite la captura.\n")
                if first_t is None:
                    first_t = t
                    print("Capturando…", flush=True)
                last_t = t
                roll, pitch = accel_angles(accel_signs * acc)
                tilt.append((roll, pitch))
                if data.get("mag_ok"):
                    mag = np.asarray(data.get("mag"), dtype=float)
                    if mag.shape == (3,) and np.isfinite(mag).all() and mag.any():
                        headings.append(mag_heading(roll, pitch, mag, 0.0))
                if t - first_t >= args.seconds * 1e6 and len(tilt) >= 2:
                    break
            else:
                parser.exit(1, "No llegaron datos del puente durante 5 s.\n")
    except KeyboardInterrupt:
        parser.exit(130, "\nCaptura cancelada.\n")

    r_acc = np.var(np.unwrap(tilt, axis=0), axis=0, ddof=1)
    print(f"Captura: {(last_t - first_t) / 1e6:.2f} s · {len(tilt)} muestras de IMU "
          f"· {len(headings)} magnéticas")
    print(f"R6 = diag({r_acc[0]:.6g}, {r_acc[1]:.6g}) rad²  [roll, pitch]")
    if len(headings) >= 2:
        r_mag = np.var(np.unwrap(headings), ddof=1)
        print(f"R9 = diag({r_acc[0]:.6g}, {r_acc[1]:.6g}, {r_mag:.6g}) rad²  [roll, pitch, yaw]")
    else:
        print("R9 no disponible: faltan muestras magnéticas válidas.")


if __name__ == "__main__":
    main()

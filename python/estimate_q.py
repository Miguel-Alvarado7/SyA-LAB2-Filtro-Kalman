"""Captura imu/raw, estima Q en reposo y compara una candidata en movimiento."""

import argparse
from array import array
import json
from pathlib import Path

import numpy as np
import zmq

import bridge_kalman as bridge


def frames(path):
    last = None
    with path.open() as stream:
        for line_no, line in enumerate(stream, 1):
            try:
                frame = json.loads(line)
                t = frame["t_us"]
                if not isinstance(t, int) or (last is not None and t <= last):
                    raise ValueError("reloj no creciente")
                for key in ("gyr", "acc", "mag") if frame["mag_ok"] else ("gyr", "acc"):
                    v = np.asarray(frame[key], dtype=float)
                    if v.shape != (3,) or not np.all(np.isfinite(v)):
                        raise ValueError(f"{key} inválido")
            except (ValueError, KeyError, TypeError) as exc:
                raise ValueError(f"{path}, línea {line_no}: {exc}") from exc
            last = t
            yield frame


def capture(args):
    if not np.isfinite(args.seconds) or args.seconds <= 0:
        raise ValueError("la duración debe ser positiva y finita")
    first = last = None
    count = 0
    with zmq.Context() as ctx, ctx.socket(zmq.SUB) as sub, args.file.open("x") as out:
        sub.setsockopt_string(zmq.SUBSCRIBE, bridge.TOPIC_RAW)
        sub.connect(args.connect)
        print("Esperando imu/raw…", flush=True)
        while sub.poll(5000):
            topic, payload = sub.recv_multipart()
            if topic != bridge.TOPIC_RAW.encode():
                continue
            frame = json.loads(payload)
            t = frame["t_us"]
            if first is None:
                first = t
                print("Capturando…", flush=True)
            if last is not None and t <= last:
                raise ValueError("el reloj retrocedió o se repitió; captura interrumpida")
            last = t
            out.write(json.dumps(frame, separators=(",", ":")) + "\n")
            count += 1
            if (t - first) * 1e-6 >= args.seconds:
                print(f"{count} muestras guardadas en {args.file}")
                return
        raise ValueError("sin muestras durante 5 s; la captura quedó incompleta")


def allan(gyro, dt):
    """Allan solapada de velocidad angular; al menos diez bloques por escala."""
    integral = np.vstack((np.zeros(3), np.cumsum(gyro - gyro.mean(axis=0), axis=0)))
    sizes = np.unique(np.geomspace(1, len(gyro) // 10, 48).astype(int))
    deviations = []
    for m in sizes:
        differences = (integral[2*m:] - 2 * integral[m:-m] + integral[:-2*m]) / m
        deviations.append(np.sqrt(np.mean(differences**2, axis=0) / 2))
    return sizes * dt, np.asarray(deviations)


def estimate(args):
    samples = array("d")
    for frame in frames(args.file):
        samples.extend((frame["t_us"], *frame["gyr"]))
    data = np.frombuffer(samples).reshape(-1, 4)
    if len(data) < 10:
        raise ValueError("se necesitan al menos 10 muestras en reposo")
    dt = np.diff(data[:, 0]) * 1e-6
    period = np.median(dt)
    gyro = data[:, 1:]
    regular = np.abs(dt / period - 1) <= 0.2
    if regular.sum() < 3:
        raise ValueError("faltan intervalos regulares para estimar Q")
    steps = dt[regular]
    rates = gyro[1:][regular]
    increments = (rates - np.average(rates, axis=0, weights=steps)) * steps[:, None]
    angle = increments.var(axis=0, ddof=1) / steps.mean()
    print(f"{len(data)} muestras, {dt.sum():.2f} s, periodo mediano {period:.6g} s; "
          f"{len(dt) - len(steps)} intervalos irregulares excluidos")
    print("Q angular por paso nominal (rad²):", angle * period)
    print("Tasas angulares (rad²/s):", angle)
    bias = np.full(3, bridge.DEFAULT_Q_BIAS)
    if args.allan or args.fit:
        if not regular.all():
            raise ValueError("Allan requiere muestreo regular; hay saltos o jitter >20 %")
        tau, adev = allan(gyro, dt.mean())
        if args.allan:
            with args.allan.open("x") as out:
                np.savetxt(out, np.column_stack((tau, adev)), delimiter=",",
                           header="tau_s,roll_rad_s,pitch_rad_s,yaw_rad_s", comments="")
        if args.fit:
            lo, hi = args.fit
            region = (tau >= lo) & (tau <= hi)
            if region.sum() < 4 or np.ptp(np.log10(tau[region])) < 0.5:
                raise ValueError("selecciona ≥4 escalas de Allan que cubran al menos media década")
            for axis, name in enumerate(("roll", "pitch", "yaw")):
                dev = adev[region, axis]
                times = tau[region]
                slope = np.polyfit(np.log(times), np.log(dev), 1)[0] if np.all(dev > 0) else np.nan
                if 0.4 <= slope <= 0.6:
                    # Para un sesgo browniano: varianza de Allan = q_bias * tau / 3.
                    bias[axis] = np.median(3 * dev**2 / times)
                    print(f"{name}: pendiente {slope:.2f}; q_bias estimada {bias[axis]:.6g} rad²/s³")
                else:
                    print(f"{name}: pendiente {slope:.2f}; se conserva q_bias nominal")
    if not args.fit:
        print("Sin ajuste de Allan: se conservan las tasas nominales de sesgo.")
    print("Para comparar: --rates", " ".join(f"{x:.8g}" for x in np.r_[angle, bias]))


class Replay(bridge.Pipeline):
    def _publish(self, *args):
        pass  # Reproducción local sin publicar por ZeroMQ.


def compare(args):
    rates = np.asarray(args.rates)
    if not np.isfinite(rates).all() or (rates < 0).any():
        raise ValueError("las seis tasas deben ser finitas y no negativas")
    start, end, target = args.mark
    if not np.isfinite(args.mark).all() or not 0 <= start < end:
        raise ValueError("--mark requiere inicio y fin crecientes y un ángulo finito")
    if not np.isfinite(args.tolerance) or args.tolerance <= 0:
        raise ValueError("la tolerancia debe ser positiva y finita")
    config = bridge.build_parser().parse_args([])
    config.imu_z = args.imu_z
    config.declination = args.declination
    # imu/raw ya contiene el magnetómetro alineado y con el offset restado.
    config.mag_axis, config.mag_sign, config.mag_offset = "xyz", [1]*3, [0]*3
    baseline, candidate = Replay(config, None), Replay(config, None)
    for kf in (candidate.kf6, candidate.kf9):
        kf.q_rate = np.diag(rates)
    first = None
    elapsed = 0
    times, errors = [], []
    axis = ("roll", "pitch", "yaw").index(args.axis)
    for f in frames(args.file):
        if first is None:
            first = f["t_us"]
        elapsed = (f["t_us"] - first) * 1e-6
        if elapsed > end:
            break
        row = []
        for pipe in (baseline, candidate):
            pipe.process(f["t_us"], np.asarray(f["acc"]), np.asarray(f["gyr"]),
                         np.asarray(f["mag"]) if f["mag_ok"] else None, f["mag_ok"])
            if elapsed >= start:
                if not pipe.cal.done:
                    raise ValueError("la ventana de referencia empieza durante la calibración")
                for kf in (pipe.kf6, pipe.kf9):
                    error = (np.degrees(kf.euler[axis]) - target + 180) % 360 - 180
                    row.append(error)
        if row:
            errors.append(row)
            times.append(elapsed)
    if not errors or elapsed < end:
        raise ValueError("la captura no cubre la ventana solicitada")
    for label, err in zip(("actual 6D", "actual 9D", "candidata 6D", "candidata 9D"),
                          np.array(errors).T):
        outside = np.flatnonzero(np.abs(err) > args.tolerance)
        idx = outside[-1] + 1 if len(outside) else 0
        settling = f"{times[idx] - start:.3f} s" if idx < len(times) else "no alcanzado"
        print(f"{label}: RMSE {np.sqrt(np.mean(err**2)):.3f}°, "
              f"error final {err[-1]:+.3f}°, tiempo en entrar y permanecer en banda: {settling}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    rec = commands.add_parser("capture", help="guardar imu/raw en JSONL")
    rec.add_argument("file", type=Path)
    rec.add_argument("--seconds", type=float, default=60)
    rec.add_argument("--connect", default="tcp://127.0.0.1:5556")
    est = commands.add_parser("estimate", help="analizar una captura en reposo")
    est.add_argument("file", type=Path)
    est.add_argument("--allan", type=Path, help="exportar curva de Allan a un CSV nuevo")
    est.add_argument("--fit", type=float, nargs=2, metavar=("TAU_MIN", "TAU_MAX"),
                     help="ajustar caminata aleatoria en este tramo de Allan (s)")
    cmp = commands.add_parser("compare", help="comparar contra una pausa en un ángulo conocido")
    cmp.add_argument("file", type=Path)
    cmp.add_argument("--rates", type=float, nargs=6, required=True)
    cmp.add_argument("--axis", choices=("roll", "pitch", "yaw"), required=True)
    cmp.add_argument("--mark", type=float, nargs=3, required=True, metavar=("INICIO_S", "FIN_S", "GRADOS"))
    cmp.add_argument("--tolerance", type=float, default=2, help="semiancho de la banda (grados)")
    cmp.add_argument("--imu-z", choices=("up", "down"), default="up")
    cmp.add_argument("--declination", type=float, default=0)
    args = parser.parse_args()
    try:
        {"capture": capture, "estimate": estimate, "compare": compare}[args.command](args)
    except (ValueError, OSError, KeyError, zmq.ZMQError) as exc:
        parser.exit(1, f"Error: {exc}\n")
    except KeyboardInterrupt:
        parser.exit(130, "Interrumpido.\n")


if __name__ == "__main__":
    main()

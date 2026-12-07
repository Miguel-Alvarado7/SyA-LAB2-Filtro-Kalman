"""Compara un paso de Euler usando la matriz T completa o la identidad."""

import argparse
import math


def euler_rates(roll, pitch, gyro):
    """Convierte velocidades del cuerpo en tasas de Euler ZYX (rad/s)."""
    p, q, r = gyro
    sin_roll, cos_roll = math.sin(roll), math.cos(roll)
    cos_pitch = math.cos(pitch)
    if abs(cos_pitch) < 1e-8:
        raise ValueError("La matriz T es singular para pitch de ±90°.")
    coupled = sin_roll * q + cos_roll * r
    return (
        p + coupled * math.tan(pitch),
        cos_roll * q - sin_roll * r,
        coupled / cos_pitch,
    )


def compare(roll, pitch, gyro, dt):
    angles = math.radians(roll), math.radians(pitch)
    body_rates = tuple(map(math.radians, gyro))
    complete_rates = euler_rates(*angles, body_rates)
    identity = tuple(rate * dt for rate in body_rates)
    complete = tuple(rate * dt for rate in complete_rates)
    error = tuple(exact - approx for exact, approx in zip(complete, identity))
    return identity, complete, error


def format_degrees(values):
    return "(" + ", ".join(f"{math.degrees(value):+.4f}°" for value in values) + ")"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--roll", type=float, help="roll inicial en grados")
    parser.add_argument("--pitch", type=float, help="pitch inicial en grados")
    parser.add_argument("--gyro", type=float, nargs=3, default=(0, 0, 60),
                        metavar=("P", "Q", "R"), help="giro del cuerpo, sin sesgo, en °/s")
    parser.add_argument("--dt", type=float, default=0.01, help="paso en segundos (por defecto: 0.01)")
    args = parser.parse_args()
    if not math.isfinite(args.dt) or args.dt <= 0:
        parser.error("--dt debe ser positivo y finito")
    if not all(map(math.isfinite, args.gyro)):
        parser.error("--gyro debe contener valores finitos")

    if args.roll is None and args.pitch is None:
        cases = [(0, 0), (10, 0), (20, 0)]
    else:
        cases = [(args.roll or 0, args.pitch or 0)]

    print(f"Giro del cuerpo: {tuple(args.gyro)} °/s | Δt = {args.dt:g} s")
    print("Incrementos por paso, en orden (roll, pitch, yaw)")
    for roll, pitch in cases:
        if not math.isfinite(roll) or not -90 < pitch < 90:
            parser.error("roll debe ser finito y pitch debe estar entre -90° y 90°")
        try:
            identity, complete, error = compare(roll, pitch, args.gyro, args.dt)
        except ValueError as exc:
            parser.error(str(exc))
        print(f"\nOrientación inicial: roll={roll:g}°, pitch={pitch:g}°")
        print(f"  Con T = I:      {format_degrees(identity)}")
        print(f"  Con T completa: {format_degrees(complete)}")
        print(f"  Diferencia:     {format_degrees(error)}")


if __name__ == "__main__":
    main()

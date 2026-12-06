"""Visor 3D de las cinco estimaciones publicadas por bridge_kalman.py.  python3 python/view_attitudes.py --flip-roll --flip-pitch"""

import argparse
import json
import time

import numpy as np
import pyqtgraph as pg
import pyqtgraph.opengl as gl
from pyqtgraph.Qt import QtCore, QtGui, QtWidgets
import zmq

from bridge_kalman import (
    TOPIC_6DOF, TOPIC_9DOF, TOPIC_ACC, TOPIC_GYRO, TOPIC_MAG, TOPIC_RAW, rotation_matrix,
)

PANELS = [
    (TOPIC_ACC, "01   Acelerómetro", "#53d9c1"),
    (TOPIC_GYRO, "02   Giroscopio", "#70b9ff"),
    (TOPIC_MAG, "03   Magnetómetro", "#e6ad65"),
    (TOPIC_6DOF, "04   Kalman 6 DoF", "#b8a2ff"),
    (TOPIC_9DOF, "05   Kalman 9 DoF", "#ff99ad"),
]

# Avión en ejes BMI: morro +X, ala izquierda +Y, deriva hacia +Z.
VERTICES = np.array([
    [1, 0, 0], [-.8, -.12, 0], [-.8, .12, 0], [.18, 0, .21],
    [.25, 0, 0], [-.48, -.92, 0], [-.32, 0, 0], [-.48, .92, 0],
    [-.42, 0, 0], [-.8, 0, .38], [-.8, 0, 0],
])
TRIANGLES = np.array([[0, 1, 3], [0, 3, 2], [1, 2, 3], [0, 2, 1],
                      [4, 5, 6], [4, 6, 7], [8, 9, 10]])


def pose(topic, data, reference=None, flip=None):
    if topic == TOPIC_MAG:
        angles = [None, None, data["yaw"]]
        if angles[2] is None:
            return None, "Sin muestra magnética"
    else:
        angles = list(data["euler"])
        if len(angles) != 3:
            raise ValueError("Se esperaban tres ángulos")
        if topic == TOPIC_ACC:
            angles[2] = None

    values = np.array([0 if a is None else float(a) for a in angles])
    if not np.isfinite(values).all():
        raise ValueError("Ángulo no finito")
    if flip:
        if flip.get("roll"):
            values[0] = -values[0]
        if flip.get("pitch"):
            values[1] = -values[1]
        if flip.get("yaw"):
            values[2] = -values[2]
    rotation = rotation_matrix(*np.radians(values))
    if reference is not None:
        rotation = reference.T @ rotation
        # Extraer los ángulos ZYX de la misma rotación que muestra el avión.
        horizontal = np.hypot(rotation[0, 0], rotation[1, 0])
        pitch = np.arctan2(-rotation[2, 0], horizontal)
        if horizontal < 1e-8:
            roll, yaw = np.arctan2(-rotation[1, 2], rotation[1, 1]), 0.
        else:
            roll = np.arctan2(rotation[2, 1], rotation[2, 2])
            yaw = np.arctan2(rotation[1, 0], rotation[0, 0])
        if topic == TOPIC_ACC:
            # Solo inclinación: no mostrar rumbo aparente por la composición.
            yaw = 0.
            rotation = rotation_matrix(roll, pitch, yaw)
        values = np.degrees([roll, pitch, yaw])
        values[np.abs(values) < .5] = 0  # evitar "-0°"
    label = "  ".join(f"{k} {v:.0f}°" for k, v, a in zip("RPY", values, angles)
                      if a is not None)
    if data.get("calibrating"):
        label += " · calibrando"
    elif topic == TOPIC_9DOF and not data.get("mag_used"):
        label += " · sin mag"
    return rotation, label


def make_panel(title, accent):
    card = QtWidgets.QFrame()
    card.setObjectName("card")
    layout = QtWidgets.QVBoxLayout(card)
    heading = QtWidgets.QLabel(title)
    heading.setStyleSheet(f"color: {accent}; font-size: 17px; font-weight: bold")
    layout.addWidget(heading)
    view = gl.GLViewWidget()
    view.setBackgroundColor("#101e2b")
    view.setCameraPosition(distance=4.5, elevation=24, azimuth=-144)
    grid = gl.GLGridItem()
    grid.setSize(2.6, 2.6)
    grid.setSpacing(.325, .325)
    grid.setColor((86, 126, 150, 110))
    grid.translate(0, 0, -.43)
    view.addItem(grid)
    for text, position in [("N", (1.32, 0, -.4)), ("E", (0, -1.32, -.4))]:
        view.addItem(gl.GLTextItem(pos=position, text=text, color="#b1c8d8"))
    colors = ["#e1ecf2", "#9ab1c2", "#728795", "#8398aa", accent, accent, "#ffc675"]
    plane = gl.GLMeshItem(vertexes=VERTICES, faces=TRIANGLES,
                          faceColors=np.array([pg.glColor(c) for c in colors]),
                          smooth=False, computeNormals=False, drawEdges=True,
                          edgeColor=pg.glColor("#263b4c"))
    view.addItem(plane)
    plane.hide()
    layout.addWidget(view, 1)
    status = QtWidgets.QLabel("Esperando datos")
    status.setStyleSheet("color: #cfdeea; font-family: monospace; padding: 3px")
    layout.addWidget(status)
    return card, plane, status


def show(sub, flip=None):
    app = pg.mkQApp("Orientación en vivo")
    window = QtWidgets.QWidget()
    window.setWindowTitle("Orientación en vivo · Laboratorio Kalman")
    window.setStyleSheet("""
        QWidget { background: #09131d; color: #e1ecf2; }
        QFrame#card { background: #132435; border: 1px solid #294052; border-radius: 9px; }
        QLabel { background: transparent; }
    """)
    layout = QtWidgets.QVBoxLayout(window)
    title = QtWidgets.QLabel("Orientación en vivo")
    title.setStyleSheet("font-size: 24px; font-weight: bold")
    toolbar = QtWidgets.QHBoxLayout()
    toolbar.addWidget(title, 1)
    zero = QtWidgets.QPushButton("Fijar cero")
    restore = QtWidgets.QPushButton("Restaurar referencia absoluta")
    for button in (zero, restore):
        button.setEnabled(False)
        toolbar.addWidget(button)
    calibrate = QtWidgets.QPushButton("Calibrar magnetómetro")
    calibrate.setCheckable(True)
    toolbar.addWidget(calibrate)
    layout.addLayout(toolbar)
    calibration_status = QtWidgets.QLabel()
    calibration_status.setTextInteractionFlags(QtCore.Qt.TextInteractionFlag.TextSelectableByMouse)
    calibration_status.hide()
    layout.addWidget(calibration_status)
    low = np.full(3, np.inf)
    high = np.full(3, -np.inf)
    sample_count = 0

    def toggle_calibration(active):
        nonlocal sample_count
        calibration_status.show()
        if active:
            sample_count = 0
            low.fill(np.inf)
            high.fill(-np.inf)
            calibrate.setText("Finalizar calibración")
            calibration_status.setText("Usa --mag-offset=0,0,0 en el puente. "
                                       "Gira la placa en todas las orientaciones. Esperando muestras…")
            return
        calibrate.setText("Calibrar magnetómetro")
        if not sample_count:
            calibration_status.setText("No se recibieron muestras magnéticas válidas.")
        elif np.any(low == high):
            calibration_status.setText("Falta movimiento en algún eje. Repite la calibración.")
        else:
            offset = ",".join(f"{v:.2f}" for v in (low + high) / 2)
            calibration_status.setText(f"Mín. {low} · Máx. {high} µT\n"
                                       f"Para aplicar, reinicia el puente con --mag-offset={offset}")

    calibrate.toggled.connect(toggle_calibration)
    layout.addWidget(QtWidgets.QLabel("BMI: FRENTE · IZQUIERDA · ARRIBA     /     Arrastrar para orbitar · Rueda para acercar"))
    panels = QtWidgets.QGridLayout()
    layout.addLayout(panels, 1)
    artists = {}
    latest = {}
    references = {}
    window.setStyleSheet(window.styleSheet() + """
        QPushButton { background: #20405a; border-radius: 5px; padding: 7px 12px; }
        QPushButton:hover { background: #305674; }
        QPushButton:disabled { color: #738596; background: #192b39; }
    """)
    for i, (topic, title, accent) in enumerate(PANELS):
        card, plane, status = make_panel(title, accent)
        row, column, span = (0, 2*i, 2) if i < 3 else (1, 3*(i-3), 3)
        panels.addWidget(card, row, column, 1, span)
        artists[topic] = plane, status
    for column in range(6):
        panels.setColumnStretch(column, 1)
    for row in range(2):
        panels.setRowStretch(row, 1)

    def set_reference():
        now = time.monotonic()
        references.clear()
        for topic, (data, arrived) in latest.items():
            rotation, _ = pose(topic, data)
            if rotation is not None and now - arrived < 1:
                references[topic] = rotation
        render()

    def render():
        now = time.monotonic()
        can_zero = False
        for topic, (data, arrived) in list(latest.items()):
            plane, status = artists[topic]
            if now - arrived >= 1:
                plane.hide()
                status.setText("Sin datos")
                del latest[topic]
                continue
            rotation, label = pose(topic, data, references.get(topic), flip)
            plane.setVisible(rotation is not None)
            if rotation is not None:
                can_zero = True
                matrix = np.eye(4)
                matrix[:3, :3] = rotation
                plane.setTransform(QtGui.QMatrix4x4(*matrix.ravel()))
            if references:
                label += " · relativo" if topic in references else " · sin referencia"
            status.setText(label)
        zero.setEnabled(can_zero)
        restore.setEnabled(bool(references))

    def clear_reference():
        references.clear()
        render()

    zero.clicked.connect(set_reference)
    restore.clicked.connect(clear_reference)

    def update():
        nonlocal sample_count
        now = time.monotonic()
        pending = {}
        last_mag = None
        # Límite por refresco para que una ráfaga no bloquee la interfaz.
        for _ in range(1000):
            try:
                parts = sub.recv_multipart(zmq.NOBLOCK)
            except zmq.Again:
                break
            try:
                name, payload = parts
                topic = name.decode("ascii")
                if topic == TOPIC_RAW and calibrate.isChecked():
                    data = json.loads(payload)
                    if not isinstance(data, dict) or not data.get("mag_ok"):
                        continue
                    mag = np.asarray(data.get("mag"), dtype=float)
                    if mag.shape != (3,) or not np.isfinite(mag).all():
                        continue
                    np.minimum(low, mag, out=low)
                    np.maximum(high, mag, out=high)
                    sample_count += 1
                    last_mag = mag
                elif topic in artists:
                    data = json.loads(payload)
                    pose(topic, data, flip=flip)
                    pending[topic] = data, now
            except (ValueError, KeyError, TypeError):
                continue
        if last_mag is not None:
            xyz = "   ".join(f"{axis} {v:.2f}" for axis, v in zip("XYZ", last_mag))
            calibration_status.setText(f"{xyz} µT   ·   {sample_count} muestras   ·   "
                                       "Gira la placa con el puente en --mag-offset=0,0,0")
        latest.update(pending)
        render()

    timer = QtCore.QTimer(window)
    timer.timeout.connect(update)
    timer.start(33)
    window.resize(1160, 770)
    window.show()
    app.exec()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--connect", default="tcp://127.0.0.1:5556")
    parser.add_argument("--flip-roll", action="store_true", help="invertir el rollo visual")
    parser.add_argument("--flip-pitch", action="store_true", help="invertir el cabeceo visual")
    parser.add_argument("--flip-yaw", action="store_true", help="invertir el rumbo visual")
    args = parser.parse_args()
    flip = {
        "roll": bool(args.flip_roll),
        "pitch": bool(args.flip_pitch),
        "yaw": bool(args.flip_yaw),
    }
    with zmq.Context() as ctx, ctx.socket(zmq.SUB) as sub:
        sub.setsockopt_string(zmq.SUBSCRIBE, TOPIC_RAW)
        for topic, _, _ in PANELS:
            sub.setsockopt_string(zmq.SUBSCRIBE, topic)
        sub.connect(args.connect)
        show(sub, flip)


if __name__ == "__main__":
    main()

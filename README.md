# Laboratorio Kalman · BMI160

Lectura del IMU **BMI160** (ESP32) y visualización 3D en el navegador de un
avión que sigue la orientación del sensor.

```
 ESP32            USB serie          ZMQ PUB            SSE             navegador
┌─────────┐     ┌──────────────┐   ┌────────────┐   ┌─────────────┐   ┌───────────┐
│ main.cpp│────▶│ zmq_bridge.py│──▶│ tcp://:5555│──▶│plane_viewer │──▶│ Three.js  │
│ BMI160  │     │ 6×float32    │   │  24 bytes  │   │  + Mahony   │   │ avión 3D  │
└─────────┘     └──────────────┘   └────────────┘   └─────────────┘   └───────────┘
```

- **`src/main.cpp`**: inicializa el BMI160 y publica las 6 señales por serial
  en formato Teleplot (`>acc_x:...`).
- **`zmq_bridge.py`**: lee el puerto serie y publica un único mensaje binario
  de 24 bytes en ZMQ: `float32[6] = [acc_x, acc_y, acc_z, gyr_x, gyr_y, gyr_z]`
  (m/s² y rad/s).
- **`plane_viewer.py`**: se suscribe a ZMQ, estima la actitud con un filtro de
  Mahony, integra una posición amortiguada y sirve el visor web por HTTP/SSE.
- **`viewer/`**: escena Three.js con un avión procedural, HUD y estela.
  Three.js está incluido en local, no necesita internet.

![Vista del visor](docs/preview.png)

## Requisitos

```bash
pip install -r requirements.txt     # pyzmq (visor en vivo) + pyserial (bridge)
```

`plane_viewer.py --demo` funciona sin `pyzmq` ni hardware.
Three.js r160 (MIT) se distribuye en `viewer/three.module.min.js`, así que el
visor también funciona sin conexión a internet.

## Uso

```bash
# 1) Puente serie -> ZMQ  (con la ESP32 conectada)
python3 zmq_bridge.py --port /dev/ttyUSB0

# 2) Visor 3D
python3 plane_viewer.py
# abrir http://127.0.0.1:8000
```

Sin hardware, para ver el visor en movimiento:

```bash
python3 plane_viewer.py --demo
```

Opciones útiles del visor:

| Opción | Descripción |
| --- | --- |
| `--connect tcp://host:5555` | endpoint ZMQ del bridge (default `tcp://127.0.0.1:5555`) |
| `--http-host 0.0.0.0` | accesible desde otros equipos de la red |
| `--http-port 8000` | puerto del visor web |
| `--calib-seconds 1.5` | calibración inicial del bias del giroscopio (`0` = off) |
| `--no-position` | no integra la aceleración para mover el avión |
| `--demo` | movimiento sintético, sin sensor |

## Controles

- **Ratón**: arrastrar para orbitar, rueda para zoom, doble clic para reiniciar
  la vista (la cámara sigue al avión).
- **R** · recentrar actitud y posición.
- **C** · recalibrar el giroscopio (mantener el sensor quieto ~1.5 s).
- **P** · activar/desactivar el movimiento por integración de aceleración.
- **A** · mostrar los ejes del sensor (X rojo, Y verde, Z azul).

## Convención de ejes

La escena asume el marco del sensor con **X = morro, Y = izquierda, Z = arriba**
(marco derecho, el habitual si la placa está horizontal con el chip hacia
arriba). En el HUD, `pitch` positivo es morro abajo, como en la convención
aeronáutica ZYX.

## Notas

- **Yaw**: el acelerómetro no observa el rumbo; el yaw se integra del
  giroscopio y deriva lentamente. Se corrige con *Recentrar* o recalibrando.
  Para un rumbo absoluto haría falta un magnetómetro (BMM150 del propio BMI160).
- **Posición**: la doble integración de la aceleración deriva muchísimo en la
  práctica; por eso el visor la amortigua y la limita a un radio de 3 m. Es una
  ayuda visual, no una estimación de navegación.
- **Calibración**: el visor promedia el giroscopio durante `--calib-seconds`
  para estimar el bias. Si el sensor se mueve durante ese tiempo, conviene
  pulsar **C** y dejarlo quieto.
- La implementación del filtro está en `plane_viewer.py` (`MahonyFilter`); se
  puede sustituir por un Kalman sin tocar el navegador: solo hay que seguir
  enviando el cuaternión `q` y la posición `p`.

## Solución de problemas

- **Sin datos**: comprobar que el bridge está publicando
  (`python3 zmq_bridge.py`) y que el ESP32 envía líneas `>canal:valor` por
  serial. El visor se conecta a `tcp://127.0.0.1:5555` por defecto.
- **Puerto ocupado**: usar `--http-port 8001` o cerrar el proceso anterior.
- **WebGL**: el visor necesita un navegador con WebGL2 (Chrome/Firefox/Edge
  actuales). Si falla, se muestra un aviso en pantalla.
- **Orientación invertida**: revisar la convención de ejes de la placa; el
  visor muestra los ejes con **A** para diagnosticar.

#set document(title: "Filtro Kalman como estimador de orientación")
#set page(paper: "a4", margin: (x: 24mm, y: 22mm), numbering: "1")
#set text(lang: "es", size: 11pt)
#set heading(numbering: "1.")
#let azul = rgb("#194b64")
#show heading: it => text(fill: azul, it)
#let nota(body) = block(width: 100%, inset: 10pt, fill: rgb("#edf4f6"), body)

#text(fill: azul, weight: "bold")[SENSORES Y ACTUADORES · LABORATORIO 2 · MYOKI]
#v(6pt)
#text(size: 23pt, weight: "bold")[Filtro Kalman como estimador de orientación]

Memoria de diseño · Universidad Nacional de Colombia · 2026-II

*Integrantes:* #h(1em) __________________________

= Objetivos

- Plantear un modelo discreto de orientación con estimación de sesgo y justificar sus matrices F, G, H, *Q* y *R*.
- Relacionar las mediciones de la IMU con los ángulos de orientación y reconocer los límites de validez de las aproximaciones usadas.
- Comunicar sensores con un microcontrolador mediante un bus de hardware (I2C) y distribuir datos entre aplicaciones mediante un protocolo de red (ZeroMQ).
- Implementar el filtro en software y comparar su desempeño con estimaciones basadas en los sensores individuales.



= Adquisición y marcos de referencia
La ESP32 lee la BMI160 (`0x68`) y el magnetómetro QMC5883L del módulo GY-270 (`0x0D`) por el mismo bus I²C de 400 kHz. El firmware tiene un ciclo de 10 ms y transmite una línea CSV por USB/UART a 921600 baudios:

` t_us,ax,ay,az,gx,gy,gz,mx,my,mz,mag_ok `

Las unidades son µs, m/s², rad/s y µT. La última columna indica si hay una nueva muestra magnética. Para la integración se usan las diferencias temporales del ESP32 y no las del computador.

#nota[*Recorrido de una muestra:* sensores → ESP32 → UART → puente Python (Ejecuta ambos filtros) → ZeroMQ → visor 3D (pyqtgraph)]

En este caso como se realizo el montaje en protoboard la IMU y el magnetómetro utilizan diferentes sistemas coordenados. Para unificarlos, se utilizaran los ejes impresos de la IMU. Se transforma el vector del magnetómetro al marco de la BMI como $(m_y, -m_x, m_z)$. Con la placa nivelada en reposo, la fuerza específica medida apunta hacia arriba y $a_z approx +9.81$ m/s². El marco de referencia es norte–oeste–arriba: un giro a la izquierda aumenta el yaw y levantar la nariz produce pitch negativo.

El puente publica las medidas en `imu/raw` y las estimaciones en `est/gyro`, `est/acc`, `est/mag`, `est/6dof` y `est/9dof`. Todos los mensajes de una misma muestra comparten `t_us`. *Fijar cero* cambia la referencia visual; no reinicia el estado ni la covarianza del filtro.

#pagebreak()
= Elección de las matrices
Se usan ángulos de Euler en secuencia ZYX. Sea $eta = (phi, theta, psi)^T$ el vector de roll, pitch y yaw, $b$ el vector de sesgos del giróscopo y $u=(p,q,r)^T$ el vector de velocidades angulares medidas en el cuerpo. Se define el estado como:

$ x_k := mat(eta_k; b_k). $

El estado tiene *seis componentes en ambos filtros*. Las denominaciones 6 y 9 DoF cuentan canales de medida. Al aplicar *Euler hacia adelante*, $x_(k+1) approx x_k + Delta t dot(x)_k$, y añadir el ruido de proceso, se obtiene la ecuación de estado discreta:

$ x_(k+1) = mat(eta_k + (u_k-b_k) Delta t; b_k) + mat(w_(eta,k); w_(b,k))
  = F x_k + G u_k + w_k. $

El incremento $w_(b,k)$ hace que el sesgo evolucione como caminata aleatoria. Al agrupar los coeficientes se obtienen la matriz de transición $F$ y la matriz de entrada $G$. Cada bloque es de $3 times 3$:

$ F = mat(I, -Delta t I; 0, I), quad G = mat(Delta t I; 0). $
$ hat(x)_(k+1)^- = F hat(x)_k^+ + G u_k. $

El término negativo en $F$ resta la parte de la velocidad atribuible al sesgo. La aproximación deja de representar bien las rotaciones aasociadas a inclinaciones grandes; convertir después el resultado a cuaternión para visualizarlo no elimina esa limitación.

== Qué observa cada sensor
En condiciones  casi estaticas, la proyección de la vertical sobre el acelerómetro permite calcular *roll* y *pitch*:

$ phi_a = op("atan2")(a_y,a_z), quad theta_a = op("atan2")(-a_x,sqrt(a_y^2+a_z^2)). $

Una rotación alrededor de la vertical deja esta observación inalterada, por lo que el acelerómetro no puede observar el *Yaw*. Para obtenerlo, el filtro de 9 DoF proyecta el campo magnético, ya alineado y calibrado, sobre el plano horizontal usando su inclinación estimada:

$ X_h = m_x cos theta + m_y sin phi sin theta + m_z cos phi sin theta, $
$ Y_h = m_y cos phi - m_z sin phi, quad psi_m = op("atan2")(-Y_h,X_h) - delta. $

La declinación $delta$ es positiva hacia el este; de ahí el signo negativo con yaw positivo hacia el oeste. Con $delta=0$ la referencia es el norte magnético.

$ H_6 = mat(1,0,0,0,0,0; 0,1,0,0,0,0), quad H_9 = mat(1,0,0,0,0,0; 0,1,0,0,0,0; 0,0,1,0,0,0). $

 Si hay rumbo magnético al inicializar, ambos pueden partir de él; después, el de 6 DoF no vuelve a corregir el yaw con el magnetómetro.

#pagebreak()
= Incertidumbre, calibración y corrección

*Ruido de medición ($R$).* Con la placa en reposo, `python/estimate_r.py` estimó las varianzas muestrales de roll, pitch y rumbo magnético compensado por inclinación:

$ R_"reposo,6" = op("diag")(3.63118 times 10^(-6), 1.6364 times 10^(-6)) "rad"^2, $
$ R_"reposo,9" = op("diag")(3.63118 times 10^(-6), 1.6364 times 10^(-6), 4.16422 times 10^(-5)) "rad"^2. $

*Ajuste fino de $R$.* Estas varianzas caracterizan la dispersión en reposo. Durante el uso, la aceleración lineal altera la estimación de inclinación y las perturbaciones magnéticas pueden afectar el rumbo. Al comparar visualmente ambas configuraciones, la estimación se vio más estable con una $R$ mayor. Por eso el puente usa como valores iniciales $(2°)^2$ para roll y pitch y $(5°)^2$ para yaw (convertidos a rad²). Son valores de ajuste manual, no varianzas medidas: reducen el peso de las correcciones de los sensores. En la calibración inicial también actúan como mínimos por eje.

== Elección del ruido de proceso ($Q$)

La predicción de covarianza es $P^- = F P^+ F^T + Q$. La matriz $Q$ representa la incertidumbre que añade el modelo en cada paso. Se usa una diagonal como aproximación: se ajusta la varianza de cada componente del estado sin introducir correlaciones entre los incrementos de ruido.

+ *Yaw.* Con el valor nominal de roll y pitch, la predicción de yaw tenía poca incertidumbre adicional por paso. Se aumentó $Q_(psi psi)$ para dar más peso a la corrección magnética de la deriva en el filtro de 9 DoF. Como punto de partida se tomó un cuarto de la varianza de rumbo medida en reposo, $0.25 times 4.16422 times 10^(-5) = 1.041055 times 10^(-5)$ rad², y se redondeó a $10^(-5)$ rad² por paso de 10 ms. Ese cociente fue un criterio inicial de ajuste; no se impone con la $R$ final.
+ *Aproximar $T$ por $I_3$.* Esta simplificación omite el acoplamiento entre ejes cuando la placa se inclina. En la prueba con 40° de roll, 10° de pitch y un giro de 60°/s sobre $Z$, `python/compare_kinematics.py` mostró diferencias de +0,0811°, −0,3857° y −0,1333° por paso de 10 ms. Pitch fue el más afectado. Son errores de una maniobra, no varianzas; por eso se conserva el ajuste nominal de roll y pitch.
+ *Paso de integración.* Euler hacia adelante supone que la tasa angular se mantiene durante el paso. Comparar un paso de 20 ms con dos de 10 ms usando la misma $T$ permite aislar este error. No se añadió un término separado a $Q$ sin medirlo.
+ *Sesgo del giróscopo.* El sesgo puede variar lentamente. Se conservó su término nominal de caminata aleatoria porque las pruebas de giros no miden esa variación.

*Conclusión: matriz $Q$ propuesta a 100 Hz.* En el orden $(phi,theta,psi,b_phi,b_theta,b_psi)$, la matriz discreta queda:

$ Q = op("diag")(10^(-6), 10^(-6), 10^(-5),
  10^(-8), 10^(-8), 10^(-8)). $

Las unidades son rad² para los ángulos y (rad/s)² para los sesgos. El puente usa esta matriz por defecto a 100 Hz. Al modelar los incrementos como independientes en el tiempo y con tasas de varianza constantes, cada entrada se multiplica por $Delta t \/ (10 "ms")$ para el intervalo real de cada muestra.

*Calibración magnética.* En el visor se inicia la captura con el puente en `--mag-offset=0,0,0`. Tras rotar el conjunto por todas sus orientaciones, se estima para cada eje $i$ el desplazamiento $(max(m_i)+min(m_i))/2$. El puente resta este vector al arrancar con los offsets obtenidos. El procedimiento corrige hierro duro; no corrige una deformación elipsoidal por hierro suave.

*Fuentes:* A. M. Morales Martínez, _Lab 2: MYOKI – Make Your Own Kalman Implementation_, Universidad Nacional de Colombia, 2026, §§ 4–8 (`lab2-myoki.pdf`).

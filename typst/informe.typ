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

*Ruido de medición ($R$).* En una captura en reposo de 60,01 s (6002 muestras de IMU y 6002 magnéticas), `python/estimate_r.py` estimó las varianzas muestrales de roll, pitch y rumbo magnético compensado por inclinación:

$ R_6 = op("diag")(1.4272 times 10^(-6), 1.50089 times 10^(-6)) "rad"^2, $
$ R_9 = op("diag")(1.4272 times 10^(-6), 1.50089 times 10^(-6), 5.42153 times 10^(-5)) "rad"^2. $

El puente usa estas matrices por defecto y las mantiene fijas durante la ejecución. La calibración al arrancar o reconectar la placa solo estima el sesgo inicial del giróscopo. Las varianzas caracterizan la dispersión en reposo; durante el movimiento, la aceleración lineal y las perturbaciones magnéticas pueden introducir errores adicionales.

== Elección del ruido de proceso ($Q$)

*Medición de la varianza angular.* Se registraron 6001 lecturas del giróscopo en 60,00 s con la placa inmóvil. Si el intervalo $Delta t$ es constante y $sigma_omega$ es la desviación estándar de la velocidad angular en un eje (rad/s), la varianza del ángulo integrado en un paso es:

$ Q_"ángulo" = op("Var")(omega Delta t) = sigma_omega^2 (Delta t)^2. $

Como los intervalos reales varían ligeramente, `python/estimate_q.py` calculó cada incremento $(omega_k - overline(omega)) Delta t_k$, restando la velocidad media ponderada por tiempo. La varianza muestral de esos incrementos está en rad² por paso. Al dividirla por el intervalo medio se obtuvieron las tasas de roll, pitch y yaw: $(1.04564181 times 10^(-8), 7.49478431 times 10^(-9), 6.57486973 times 10^(-9))$ rad²/s. El término de yaw proviene del giróscopo; la dispersión del rumbo magnético está en $R_9$.

*Matriz aplicada por el puente.* Ambos filtros multiplican cada tasa por $Delta t_k$ una sola vez para obtener la varianza del paso. Por ejemplo, para roll a 100 Hz, $1.04564181 times 10^(-8)$ rad²/s por 0,01 s da $1.04564181 times 10^(-10)$ rad². Para los sesgos se usa por separado la tasa nominal de caminata aleatoria de $10^(-6)$ rad²/s³. La matriz que se suma en la predicción de covarianza a 100 Hz, en el orden $(phi,theta,psi,b_phi,b_theta,b_psi)$, es:

$ Q = op("diag")(1.04564181 times 10^(-10), 7.49478431 times 10^(-11), 6.57486973 times 10^(-11),
  10^(-8), 10^(-8), 10^(-8)). $

Las tres primeras entradas están en rad² y las tres últimas en (rad/s)². Al usar una matriz diagonal se omiten las correlaciones entre los incrementos de ruido.

*Calibración magnética.* En el visor se inicia la captura con el puente en `--mag-offset=0,0,0`. Tras rotar el conjunto por todas sus orientaciones, se estima para cada eje $i$ el desplazamiento $(max(m_i)+min(m_i))/2$. El puente resta este vector al arrancar con los offsets obtenidos. El procedimiento corrige hierro duro; no corrige una deformación elipsoidal por hierro suave.

= Conclusiones

Con los valores elegidos de $Q$ y $R$, la orientación estimada se mantuvo estable y siguió bien los movimientos observados en el visor. Esta valoración es cualitativa: las mediciones en reposo no caracterizan los errores por aceleración lineal ni por perturbaciones magnéticas durante el movimiento, y la variación del sesgo del giróscopo se modeló con un valor nominal.

*Fuentes:* A. M. Morales Martínez, _Lab 2: MYOKI – Make Your Own Kalman Implementation_, Universidad Nacional de Colombia, 2026, §§ 4–8 (`lab2-myoki.pdf`).

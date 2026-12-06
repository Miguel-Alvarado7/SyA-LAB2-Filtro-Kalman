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
- Comunicar sensores con un microcontrolador mediante un bus de hardware (I2C) y distribuir datos entre aplicaciones mediante un
protocolo de red (ZeroMQ).
- Implementar el filtro en hardware y comparar su desempeño con estimaciones basadas en los sensores individuales.



= Adquisición y marcos de referencia
La ESP32 lee la BMI160 (`0x68`) y el magnetómetro QMC5883L del módulo GY-270 (`0x0D`) por el mismo bus I²C de 400 kHz. El firmware tiene un ciclo de 10 ms y transmite una línea CSV por USB/UART a 921600 baudios:

` t_us,ax,ay,az,gx,gy,gz,mx,my,mz,mag_ok `

Las unidades son µs, m/s², rad/s y µT. La última columna indica si hay una nueva muestra magnética. Para la integración se usan las diferencias temporales del ESP32 y no las del computador.

#nota[*Recorrido de una muestra:* sensores → ESP32 → UART → puente Python (Ejecuta ambos filtros) → ZeroMQ → visor 3D (pyqtgraph)]

En este caso como se realizo el montaje en protoboard la IMU y el magnetómetro utilizan diferentes sistemas coordenados. Para unificarlos, se utilizaran los ejes impresos de la IMU. Se transforma el vector del magnetómetro al marco de la BMI como $(m_y, -m_x, m_z)$. Con la placa nivelada en reposo, la fuerza específica medida apunta hacia arriba y $a_z approx +9.81$ m/s². El marco de referencia es norte–oeste–arriba: un giro a la izquierda aumenta el yaw y levantar la nariz produce pitch negativo.

El puente publica las medidas en `imu/raw` y las estimaciones en `est/gyro`, `est/acc`, `est/mag`, `est/6dof` y `est/9dof`. Todos los mensajes de una misma muestra comparten `t_us`. *Fijar cero* cambia la referencia visual; no reinicia el estado ni la covarianza del filtro.

#pagebreak()
= Del modelo físico a las matrices
Se usan ángulos de Euler en secuencia ZYX. Sean $eta = (phi, theta, psi)^T$ los ángulos de roll, pitch y yaw, $b$ los tres sesgos del giróscopo, y $u=(p,q,r)^T$ las velocidades angulares medidas en el cuerpo. El estado $x=(eta^T,b^T)^T$ tiene *seis componentes en ambos filtros*. Las denominaciones 6 y 9 DoF cuentan canales de medida, no estados.

Para roll y pitch pequeños se aproxima la matriz que transforma velocidades del cuerpo en tasas de Euler por la identidad. Integrando durante $Delta t$ y modelando el sesgo como caminata aleatoria:

$ eta_(k+1) = eta_k + (u_k-b_k) Delta t + w_eta, quad b_(k+1) = b_k + w_b. $

Al agrupar los coeficientes de $x_k$ y $u_k$, se obtienen la matriz de transición $F$ y la de entrada $B$. Cada bloque es de $3 times 3$:

$ F = mat(I, -Delta t I; 0, I), quad B = mat(Delta t I; 0). $
$ hat(x)^- = F hat(x) + B u, quad P^- = F P F^T + Q. $

El término negativo en $F$ resta la parte de la velocidad atribuible al sesgo. La aproximación deja de representar bien las rotaciones acopladas a inclinaciones grandes; convertir después el resultado a cuaternión para visualizarlo no elimina esa limitación.

== Qué observa cada sensor
En condiciones cuasiestáticas, la proyección de la vertical sobre el acelerómetro permite calcular:

$ phi_a = op("atan2")(a_y,a_z), quad theta_a = op("atan2")(-a_x,sqrt(a_y^2+a_z^2)). $

Una rotación alrededor de la vertical deja esta observación inalterada. Para obtener el rumbo, el filtro de 9 DoF proyecta el campo magnético, ya alineado y calibrado, sobre el plano horizontal usando su inclinación estimada:

$ X_h = m_x cos theta + m_y sin phi sin theta + m_z cos phi sin theta, $
$ Y_h = m_y cos phi - m_z sin phi, quad psi_m = op("atan2")(-Y_h,X_h) - delta. $

La declinación $delta$ es positiva hacia el este; de ahí el signo negativo con yaw positivo hacia el oeste. Con $delta=0$ la referencia es el norte magnético.

$ H_6 = mat(1,0,0,0,0,0; 0,1,0,0,0,0), quad H_9 = mat(1,0,0,0,0,0; 0,1,0,0,0,0; 0,0,1,0,0,0). $

La medida es $z_6=(phi_a,theta_a)^T$ o $z_9=(phi_a,theta_a,psi_m)^T$. Si `mag_ok=0`, el segundo filtro usa $H_6$ y solo las dos primeras observaciones. Si hay rumbo magnético al inicializar, ambos pueden partir de él; después, el de 6 DoF no vuelve a corregir el yaw con el magnetómetro.

#pagebreak()
= Incertidumbre, calibración y corrección
*Ruido de proceso.* La implementación usa la aproximación diagonal
$ Q = Delta t op("diag")(q_a,q_a,q_a,q_b,q_b,q_b). $
Los parámetros nominales son $q_a=10^(-4)$ rad²/s y $q_b=10^(-6)$ rad²/s³. El primero representa incertidumbre en la propagación angular; el segundo permite que la velocidad de sesgo cambie lentamente. La estructura diagonal supone ruidos independientes y la misma intensidad para los tres ejes. Para un paso de 0,01 s, las entradas diagonales son respectivamente $10^(-6)$ rad² y $10^(-8)$ (rad/s)². Son valores de ajuste iniciales, no mediciones del ruido de esta placa.

*Ruido de medición.* Se usa $R_6=op("diag")(r_phi,r_theta)$; $R_9$ agrega $r_psi$ a la diagonal. Por defecto, el puente recoge 2 s en reposo: inicializa el sesgo con la media del giróscopo y calcula las varianzas de los ángulos observados. Cada varianza queda limitada *por abajo*: para roll y pitch el mínimo es $(2 pi/180)^2 approx 0.00122$ rad²; para yaw es $(5 pi/180)^2 approx 0.00762$ rad². El umbral mayor de yaw da menos peso al rumbo magnético, sensible al entorno. Estos umbrales tampoco son especificaciones del fabricante.

Para justificar el ajuste con datos físicos, conviene comparar las varianzas en reposo durante 60 s con esos mínimos y registrar cuáles se aplicaron. Una captura quieta no cuantifica aceleraciones de traslación ni interferencias magnéticas. El código calcula varianza ordinaria: para caracterizar el ruido de yaw conviene evitar una orientación que cruce el salto entre −180° y +180°.

*Corrección.* En cada paso se calcula la ganancia a partir de la incertidumbre predicha y del ruido de medición:

$ S = H P^- H^T + R, quad K=P^- H^T S^(-1), $
$ hat(x)^+ = hat(x)^- + K op("wrap")(z-H hat(x)^-). $

La innovación angular se reduce al intervalo $[-pi,pi)$ antes de corregir. Con $A=I-K H$, la covarianza se actualiza en forma de Joseph: $P^+=A P^- A^T + K R K^T$. Una $R$ mayor reduce el peso de la observación correspondiente. Aumentar $Q$ expresa mayor incertidumbre en la predicción, pero no hace observable el yaw si falta una referencia de rumbo.

*Calibración magnética.* En el visor se inicia la captura con el puente en `--mag-offset=0,0,0`. Tras rotar el conjunto por todas sus orientaciones, se estima para cada eje $i$ el desplazamiento $(max(m_i)+min(m_i))/2$. El puente resta este vector al arrancar con los offsets obtenidos. El procedimiento corrige hierro duro; no corrige una deformación elipsoidal por hierro suave.

#pagebreak()
= Verificación y contraste experimental
== Prueba numérica reproducible
Se ejercitó la clase `EulerKF` con actitud verdadera constante, estado inicial nulo, covarianza inicial de `reset` y parámetros nominales. En 6000 pasos de 0,01 s se inyectó un sesgo constante de +0,5°/s en el giróscopo Z *después* de inicializar el filtro. Roll y pitch observados se fijaron en 0°; para el segundo filtro se suministró además yaw magnético de 0°. No se añadió ruido. Este ensayo aísla la observabilidad; no mide la precisión del hardware.

#table(columns: (1fr, 1fr, 1fr), inset: 7pt,
  table.header([*Filtro*], [*Yaw a los 60 s*], [*Sesgo Z estimado*]),
  [6 DoF], [30,00°], [0,00000°/s],
  [9 DoF], [0,00023°], [0,49974°/s],
)

Sin observación de yaw, el resultado coincide con la integral del error: 0,5°/s × 60 s = 30°. Con la referencia magnética ideal, el segundo filtro atribuye casi toda la discrepancia al sesgo. Esto explica por qué el filtro de seis ejes *puede* derivar, sin exigir que la deriva sea visible en un giro corto con el giróscopo bien calibrado.

== Ensayos de banco
En las pruebas de uso se observó cualitativamente que el estimador de seis ejes parecía mantener el rumbo. No se dispone aquí de una serie temporal ni de una referencia angular registrada para cuantificar esa observación. Para completar la validación física:

#table(columns: (1fr, 2fr, 2fr), inset: 6pt,
  table.header([*Ensayo*], [*Referencia independiente*], [*Métrica que registrar*]),
  [Reposo], [Placa inmóvil durante varios minutos.], [Cambio de yaw entre inicio y fin, y deriva en °/min.],
  [Giro lento], [Marcas físicas de 0° y 90°; ida y regreso sin volver a fijar cero.], [Error angular en cada marca para ambos filtros.],
  [Traslación], [Desplazar la placa manteniendo la inclinación fija.], [Desviación máxima de roll/pitch y recuperación al detenerse.],
)

Para la figura experimental, superponer yaw de `est/6dof` y `est/9dof` con el tiempo de la ESP32 y las marcas de referencia. Desenvolver los ángulos antes de calcular deriva. Para estudiar convergencia, `P_diag` contiene las diagonales de la covarianza; pese a su nombre, `K_diag` publica las *normas por fila* de la ganancia, no la matriz completa.

= Conclusión
La diferencia de diseño está en la observación disponible: ambos estimadores propagan la misma dinámica, pero solo el de nueve ejes puede contrastar el yaw integrado con una dirección externa durante la marcha. La prueba numérica verifica ese mecanismo. Su ventaja práctica depende de la alineación y calibración del magnetómetro; su magnitud en esta placa requiere las mediciones de banco.

R6 = diag(3.63118e-06, 1.6364e-06) rad²  [roll, pitch]
R9 = diag(3.63118e-06, 1.6364e-06, 4.16422e-05) rad²  [roll, pitch, yaw]


*Fuentes:* A. M. Morales Martínez, _Lab 2: MYOKI – Make Your Own Kalman Implementation_, Universidad Nacional de Colombia, 2026, §§ 4–8 (`lab2-myoki.pdf`). Implementación del laboratorio: `src/main.cpp`, `python/bridge_kalman.py` y `python/view_attitudes.py`.

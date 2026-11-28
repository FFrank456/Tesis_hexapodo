# Matemática de la cinemática y de las secuencias de paso · Pata 1 (Unidad 2)

Este reporte describe la matemática que usa el dashboard (`kinematics.py`, `trajectories.py`,
`figura_secuencia_paso.py` y `web/pata_ik_3d.html`, que repite las mismas fórmulas en JavaScript):

1. el marco de referencia;
2. la cinemática directa e inversa;
3. las singularidades y el jacobiano;
4. la generación de la secuencia de ciclo de paso por puntos;
5. cómo se ejecuta la secuencia en la pata;
6. las métricas.

Todas las longitudes están en mm y los ángulos en rad, salvo que se indique otra unidad. Los números salen de la geometría leída de Fusion (`fusion/geometria_pata1_v2.json`, ensamble `ROBOT_ESAMBLE_alfred_mejorado 2`).

---

## 1. Marco de referencia y geometría

**Marco de la pata** $\{O; \hat x, \hat y, \hat z\}$:

- $O$: punto del eje de la coxa (J0), a la altura de su joint en Fusion.
- $\hat z$: eje de la coxa, hacia arriba.
- $\hat x$: horizontal, a lo largo de la pata estirada (de la coxa hacia el pie).
- $\hat y = \hat z \times \hat x$: paralelo a los ejes de J1 (coxa–fémur) y J2 (fémur–tibia).

**Pose cero (home)** $q = (q_0, q_1, q_2) = (0,0,0)$: la pata estirada, tal como está el ensamble. En esa pose:

| Elemento | Valor en el marco de la pata [mm] |
|---|---|
| J0 (eje de la coxa) | $p_0 = (0,\ 0,\ 0)$ |
| J1 (eje físico del buje) | $p_1 = (49.995,\ 0,\ 6.05)$ |
| J2 (eje físico del buje) | $p_2 = (109.995,\ 0,\ 6.05)$ |
| Centro de la esfera del pie | $p_c = (206.096,\ 0.075,\ -20.558)$, radio $r = 10.39$ |
| Efector final (punta del pie) | $p_f = (216.111,\ 0.075,\ -23.330)$ |

**Vectores de eslabón** (constantes, en la pose cero):

$$
\mathbf c = p_1 - p_0,\qquad \mathbf f = p_2 - p_1,\qquad \mathbf t = p_f - p_2 .
$$

**Efector final.** Es el punto de la esfera del pie más alejado del eje de J2, en el plano de flexión:

$$
p_f = p_c + r\,\frac{\mathbf d}{\lVert \mathbf d\rVert},\qquad \mathbf d = (p_c - p_2)\ \text{con su componente } y \text{ anulada}.
$$

El contacto con el suelo es el punto más bajo de la esfera, $z_{contacto} = z_c - r$.

**Ejes y sentidos positivos**, iguales a los ángulos de mando de Fusion:

| Articulación | Eje de giro $\hat a_i$ | Sentido positivo |
|---|---|---|
| Coxa $q_0$ | $\hat a_0 = -\hat z$ | horario visto desde arriba (el pie va hacia $-y$) |
| Fémur $q_1$ | $\hat a_1 = -\hat y$ | sube el fémur |
| Tibia $q_2$ | $\hat a_2 = +\hat y$ | baja el pie |

**Relación con el encoder del firmware**, por articulación:

$$
q_{CAD,i} = s_i\, q_{enc,i} + o_i,\qquad s = (+1,\,-1,\,+1),\quad o = (0,0,0).
$$

El offset es cero porque la pata arranca estirada; el fémur tiene signo −1 porque su encoder es positivo hacia abajo.

**Límites articulares** (CAD, rangos probados): $q_0 \in [-28.6°, 85.9°]$, $q_1 \in [-59.6°, 59.6°]$, $q_2 \in [-80.2°, 80.2°]$.

---

## 2. Cinemática directa

### 2.1 Forma general (giros de Rodrigues)

Giro de ángulo $\theta$ alrededor del eje unitario $\hat a$:

$$
R(\hat a,\theta) = I + \sin\theta\,[\hat a]_\times + (1-\cos\theta)\,[\hat a]_\times^2,
\qquad
[\hat a]_\times = \begin{pmatrix} 0 & -a_z & a_y\\ a_z & 0 & -a_x\\ -a_y & a_x & 0\end{pmatrix}.
$$

Con $R_0 = R(\hat a_0, q_0)$, $R_{01} = R_0 R(\hat a_1, q_1)$ y $R_{012} = R_{01} R(\hat a_2, q_2)$:

$$
\boxed{\;
J_1 = p_0 + R_0\,\mathbf c,\qquad
J_2 = J_1 + R_{01}\,\mathbf f,\qquad
p(q) = J_2 + R_{012}\,\mathbf t
\;}
$$

Es la misma convención de `01-mecanica/cinematica-directa-pata/cinematica_pata1_u2.m`, validado contra Fusion con 0.35 mm de error. Cada eslabón $k$ de la malla 3D se mueve con la transformación rígida $v' = R_k\,(v - J_k(0)) + J_k(q)$.

### 2.2 Forma cerrada en el plano de flexión

Como J1 y J2 son paralelos a $\hat y$, el fémur y la tibia forman un mecanismo 2R plano en el plano vertical que contiene a la pata. Cada vector se descompone en una componente axial (a lo largo de $\hat y$), una radial ($\hat x$ en la pose cero) y una vertical ($\hat z$):

$$
\mathbf c = (c_{ax}, c_r, c_z),\quad \mathbf f = (f_{ax}, f_r, f_z),\quad \mathbf t = (t_{ax}, t_r, t_z),
\qquad d_{ax} = c_{ax}+f_{ax}+t_{ax} = 0.075\ \text{mm}.
$$

Longitudes y ángulos fijos de cada eslabón en el plano:

$$
L_1 = \sqrt{f_r^2+f_z^2} = 60.00\ \text{mm},\quad \alpha_1 = \operatorname{atan2}(f_z,f_r) = 0°,
$$

$$
L_2 = \sqrt{t_r^2+t_z^2} = 110.11\ \text{mm},\quad \alpha_2 = \operatorname{atan2}(t_z,t_r) = -15.48°.
$$

El fémur gira alrededor de $-\hat y$, así que un $q_1$ positivo lo lleva de $\hat x$ hacia $+\hat z$. La tibia gira alrededor de $+\hat y$, en el sentido contrario. Las direcciones en el plano son:

$$
\theta_f = \alpha_1 + q_1,\qquad \theta_t = \alpha_2 + q_1 - q_2 .
$$

Con eso, la posición radial $\rho$ y la altura $z$ del pie son:

$$
\rho = c_r + L_1\cos\theta_f + L_2\cos\theta_t,\qquad
z = c_z + L_1\sin\theta_f + L_2\sin\theta_t .
$$

El giro de la coxa lleva $(\rho, d_{ax})$ al plano horizontal. Como su eje es $-\hat z$, el giro equivale a $-q_0$ alrededor de $+\hat z$:

$$
x = \rho\cos q_0 + d_{ax}\sin q_0,\qquad
y = -\rho\sin q_0 + d_{ax}\cos q_0 .
$$

---

## 3. Cinemática inversa analítica

Dado el objetivo $p = (x, y, z)$ en el marco de la pata:

**1. Coxa.** La componente axial $d_{ax}$ no cambia con $q_1$ ni $q_2$. Por eso la distancia horizontal al eje de la coxa fija $\rho$:

$$
\rho = \sigma\sqrt{x^2+y^2-d_{ax}^2},\qquad \sigma = \pm 1,
$$

$$
q_0 = \frac{\operatorname{atan2}(y,x) - \operatorname{atan2}(w_y, w_x)}{s_0},\qquad
\mathbf w = d_{ax}\,\hat u + \rho\,\hat r_0,\quad s_0 = \hat a_0\cdot\hat z = -1 .
$$

Aquí $\hat u = \hat y$ es el eje de J1 y $\hat r_0 = \hat u \times \hat z = \hat x$ es la dirección radial en $q_0 = 0$. La rama $\sigma = +1$ deja el pie delante del eje de la coxa; $\sigma = -1$ corresponde a la pata muy plegada.

**2. Plano de flexión.** El objetivo relativo a J1 es:

$$
X = \rho - c_r,\qquad Y = z - c_z .
$$

**3. Ángulo relativo fémur–tibia**, por la ley del coseno:

$$
D = \frac{X^2+Y^2-L_1^2-L_2^2}{2L_1L_2},\qquad \varphi = \pm\arccos D\quad (|D|\le 1),
$$

donde $\varphi = \theta_t - \theta_f$. Se usa la rama $\varphi<0$ (codo −), que es la de la pose cero.

**4. Ángulos articulares:**

$$
\boxed{\;
q_2 = \alpha_2 - \alpha_1 - \varphi,\qquad
q_1 = \operatorname{atan2}(Y,X) - \operatorname{atan2}\!\big(L_2\sin\varphi,\ L_1+L_2\cos\varphi\big) - \alpha_1
\;}
$$

**Elección de la solución.** Hay hasta 4 soluciones (coxa $\sigma=\pm1$ × codo $\pm$). Se descartan las que salen de los límites articulares y aquellas en que la esfera del pie atravesaría el suelo ($z_c - r < z_{suelo}$). Entre las que quedan, se toma la más cercana a la postura anterior, $\min\lVert q - q_{prev}\rVert$. Así la pata no salta de rama a mitad de una secuencia.

**Puntos sin solución:**
- $|D|>1$: fuera del alcance geométrico;
- $x^2+y^2 < d_{ax}^2$: dentro del cilindro de la coxa;
- todas las ramas fuera de los límites o bajo el suelo.

**Verificación.** $\max\lVert FK(IK(p)) - p\rVert = 5.8\times10^{-16}$ m en 29 791 poses que cubren todo el espacio de trabajo. Los tests piden menos de $10^{-6}$ m. La página web compara su FK/IK con vectores de prueba de Python al cargar ("modelo = Python ✓").

---

## 4. Jacobiano y singularidades

El determinante del jacobiano $J = \partial p/\partial q$ (comprobado numéricamente, con razón 1.000000) es:

$$
\det J = -\,L_1\,L_2\,\rho\,\sin\varphi .
$$

$J$ pierde rango en dos casos:

| Singularidad | Condición | ¿Dentro de los límites? |
|---|---|---|
| Pata estirada (fémur y tibia alineados) | $\varphi = 0 \Rightarrow q_2 = \alpha_2-\alpha_1 = -15.5°$ | **Sí** |
| Pata plegada | $\varphi = \pi$ | No |
| Pie sobre el eje de la coxa | $\rho = 0$: $q_0$ queda indeterminado | Sí, solo en el plegado extremo |

Cerca de $\varphi = 0$, una velocidad finita del pie exige velocidades articulares muy grandes. La página avisa cuando $|\sin\varphi| < 0.1$. Las secuencias de prueba trabajan con $q_2$ entre 36° y 60°, lejos de esa zona.

---

## 5. Secuencia de ciclo de paso por puntos

### 5.1 Marco local del paso

La secuencia se define alrededor de la **postura central** $q_c = (0.5,\ 0.25,\ 0.8)$ rad, cuyo pie está en $c = FK(q_c) = (160.8,\ -87.8,\ -59.6)$ mm. Los ejes locales son:

$$
\hat e_0 = R(\hat a_0, q_{c,0})\,\hat u\ \ \text{(avance)},\qquad
\hat e_1 = R(\hat a_0, q_{c,0})\,\hat r_0\ \ \text{(lateral, hacia afuera)},\qquad
\hat e_2 = \hat z\ \ \text{(vertical)} .
$$

El avance es tangente al giro de la coxa, que es la dirección en que el pie empuja al cuerpo. Cada punto se da en coordenadas locales $d = (d_0, d_1, d_2)$ y se lleva al marco de la pata con:

$$
p = c + d_0\,\hat e_0 + d_1\,\hat e_1 + d_2\,\hat e_2 .
$$

### 5.2 Parámetros del ciclo

| Parámetro | Símbolo | Paso grande (por defecto) |
|---|---|---|
| Largo del paso | $L$ | 100 mm |
| Altura de vuelo | $H$ | 30 mm |
| Factor de apoyo (fracción del ciclo con el pie en el suelo) | $\beta$ | 0.5 (marcha trípode) |
| Puntos por ciclo | $N$ | 16 |
| Ciclos | $C$ | 3 |

Puntos por fase: $N_s = \operatorname{round}(\beta N)$ en apoyo y $N_v = N - N_s$ en vuelo. En total hay $C\cdot N + 1$ puntos: 49 con los valores por defecto.

### 5.3 Fase de apoyo: recta

El pie empuja hacia atrás a velocidad constante:

$$
d_0(k) = \frac{L}{2} - L\,\frac{k}{N_s},\qquad d_2(k) = 0,\qquad k = 0,\dots,N_s-1 .
$$

### 5.4 Fase de vuelo: cicloide

Con la fase normalizada $s = k/N_v \in [0,1)$:

$$
\boxed{\;
d_0(s) = -\frac{L}{2} + L\left(s - \frac{\sin 2\pi s}{2\pi}\right),\qquad
d_2(s) = \frac{H}{2}\,\big(1-\cos 2\pi s\big)
\;}
$$

La cicloide se elige por sus derivadas:

$$
\frac{d\,d_0}{ds} = L\,(1-\cos 2\pi s),\qquad \frac{d\,d_2}{ds} = \pi H\sin 2\pi s .
$$

Las dos son nulas en $s=0$ y en $s=1$. El pie despega y aterriza sin velocidad: sin arrastre horizontal al levantarse y sin impacto vertical al apoyarse.
- La altura máxima $H$ se alcanza en $s = 1/2$, justo sobre el centro del paso ($d_0 = 0$).
- La separación entre puntos es menor cerca del despegue y del aterrizaje, y mayor en el centro.

Al final se agrega el punto $d_0 = L/2$, $d_2 = 0$, que cierra el último ciclo.

### 5.5 Cinemática inversa encadenada

Cada punto se resuelve con la IK de la sección 3, partiendo de la solución del punto anterior. La vista previa reporta:
- los puntos sin solución (en rojo);
- el rango de cada articulación en toda la secuencia;
- el salto angular máximo entre puntos consecutivos.

Con el paso grande, los 49 puntos tienen solución, con coxa 13…44°, fémur 9…36°, tibia 36…60° y un salto máximo de 9.5°.

![Secuencia de paso](../figures/secuencia_paso/s01_secuencia_paso.png)

*Figura: puntos del ciclo de paso sobre la pata de Fusion, perfil avance–altura y ángulos de la IK por punto (`python figura_secuencia_paso.py`).*

---

## 6. Ejecución en la pata

La página manda cada punto como un objetivo articular por USB:

$$
q_{enc,i} = \frac{q_{CAD,i} - o_i}{s_i}\ \Rightarrow\ \texttt{M}i\texttt{,PREF,}q_{enc,i}\quad(+\ \texttt{MODE,POSITION}\ \text{si hace falta}).
$$

Pasa al punto siguiente cuando las tres articulaciones están en HOLD o ARRIVING durante el tiempo de espera, o cuando pasan 8 s.

Cada articulación sigue su objetivo con la cascada del firmware: posición (P) a 50 Hz → velocidad (PI) a 100 Hz → corriente (PI) a 1 kHz. El lazo de posición limita la velocidad pedida con una envolvente de frenado:

$$
v_{max}(e) = \min\!\left(v_{max},\ \frac{2a\,D}{\sqrt{(a\lambda)^2 + 2aD} + a\lambda}\right),\qquad D = \max(0, |e| - \text{tol}),\quad \lambda = 40\ \text{ms},
$$

y la rampa por aceleración $a$. Por eso, con objetivos punto a punto, el pie recorre cada tramo entre puntos con una trayectoria articular trapezoidal, no en línea recta cartesiana.

**El gemelo digital** recibe los mismos objetivos y simula esa cascada (`gemelo.js` y `cascade_control.py`) con la planta identificada, en unidades de corriente sensada:

$$
J_{eq}\,\ddot\theta = I - I_c\operatorname{sign}(\dot\theta) - b\,\dot\theta - \sum_k G_k\cos(\theta + c_k\theta_{m_k} + \theta_{0,k}),
$$

con fricción estática (Karnopp: la articulación sigue pegada mientras $|I - I_{grav}| \le I_s$) y un encoder de 2800 cuentas por vuelta con ventana de velocidad de 20 ms.

---

## 7. Métricas

| Métrica | Definición |
|---|---|
| Error del pie respecto al objetivo | $e(t) = \lVert FK(q_{real}(t)) - p_{obj}\rVert$ |
| RMSE de llegada de una secuencia | $\sqrt{\tfrac{1}{M}\sum_{j=1}^{M} e_j^2}$, con $e_j$ el error al pasar al punto siguiente |
| Error real–gemelo | $\lVert FK(q_{real}) - FK(q_{gemelo})\rVert$ y RMSE angular por articulación |
| Par articular estimado | $\tau \approx K_t\,I_{sens}/d$, con $K_t = 0.17$ N·m/A (catálogo) y $d$ el ciclo de trabajo (solo con $|d| \ge 25\,\%$) |

---

## Archivos

| Qué | Dónde |
|---|---|
| FK, IK, jacobiano y singularidades | `kinematics.py` (Python) · `web/pata_ik_3d.html` (JavaScript, mismas fórmulas) |
| Generación del ciclo de paso | `buildSeq()` en `web/pata_ik_3d.html` · `gait_plan()` en `figura_secuencia_paso.py` |
| Trayectorias continuas en el tiempo (simulación) | `trajectories.py`: el ciclo de paso usa la misma cicloide; la línea, una quíntica $10\tau^3-15\tau^4+6\tau^5$ |
| Geometría desde Fusion | `fusion/actualizar_desde_fusion.py` → `fusion/geometria_pata1_v2.json` |
| Verificación | `tests/test_kinematics.py` (FK(IK) < $10^{-6}$ m, signos, marco) |

# Sintonización de la cascada por asignación de polos · Pata 1 (Unidad 2)

Fuente: `03-control/pata_MOD_DRV/dashboard/pata_dashboard.html`, función `TUNE.design()` (panel *Sintonía de la cascada por asignación de polos*), y `03-control/pata_MOD_DRV/docs/reporte_control_cascada.md`. Este documento describe ese cálculo; no cambia nada.

## 1. Planta identificada (por articulación)

Se identificó con `matlab/identificar_articulacion.m` sobre los ensayos de rampa y vaivén. Las corrientes están en A equivalentes del sensado (corriente real × ciclo de trabajo):

$$I = J_{eq}\,\ddot\theta + I_c\,\mathrm{sign}(\dot\theta) + b\,\dot\theta + G\cos(\theta+\theta_0)$$

- **Lazo de corriente:** ganancia PWM → corriente sensada $a$ [A/%], con un polo eléctrico $\tau_e = 0.2$ ms.
- **Lazo de velocidad:** la planta es $1/(J_{eq}s + b)$ [rad/s por A].
- **Fricción y gravedad:** no entran en el diseño lineal; se compensan aparte en la referencia de corriente (FRICI, FRICB y GRAV).

## 2. Retardos que se modelan

| Lazo | Muestreo | Retardo modelado |
|---|---|---|
| Corriente | $T_i = 1$ ms | $\tau_i = 1.5\,T_i$ (bloque ADC + PWM) |
| Velocidad | $T_w = 10$ ms | $\tau_w = T_w/2 + T_{ventana}/2 + t_{s,i}/4$, con ventana del encoder de 20 ms (≈ 19 ms en total) |
| Posición | $T_p = 20$ ms | $\tau_p$ = primer momento del lazo de velocidad cerrado + $T_p/2$ |

Cada retardo se aproxima por un polo $1/(\tau s + 1)$. Por eso hay que asignar 2 polos dominantes, y el tercero lo fija la planta.

## 3. Lazo de corriente (PI discreto, 1 kHz)

Objetivo: primer orden con tiempo de establecimiento $t_{s,i}$, es decir, un polo discreto exacto en $p_z = e^{-4T_i/t_{s,i}}$ con una muestra de retardo. $K_p$ cancela el polo eléctrico:

$$K_{i,i} = \frac{1 - e^{-4T_i/t_{s,i}}}{a\,T_i},\qquad K_{p,i} = K_{i,i}\,\tau_e$$

Si $p_z < 0.5$, el diseño avisa: con 1 kHz el límite práctico es $t_{s,i} \approx 6$ ms. El diseño vigente usa $t_{s,i} = 15$ ms (cruce ≈ 37 Hz).

## 4. Lazo de velocidad (PI, 100 Hz)

Especificación: $t_{s,w}$ y sobrepaso $M_{p,w}$. De ahí salen el amortiguamiento y la frecuencia natural:

$$\zeta = \frac{-\ln(M_p/100)}{\sqrt{\pi^2+\ln^2(M_p/100)}},\qquad \sigma = \frac{4}{t_{s,w}},\qquad \omega_n = \frac{\sigma}{\zeta}$$

Con el retardo como polo, el polinomio característico se iguala al deseado:

$$J\tau_w s^3 + (J + b\tau_w)s^2 + (b + K_p)s + K_i = J\tau_w\,(s^2 + 2\zeta\omega_n s + \omega_n^2)(s + p_3)$$

Igualando coeficientes:

$$p_3 = \frac{1}{\tau_w} + \frac{b}{J} - 2\sigma,\qquad K_{p,w} = J\tau_w(\omega_n^2 + 2\sigma p_3) - b,\qquad K_{i,w} = J\tau_w\,\omega_n^2\,p_3$$

**Condición de alcanzabilidad:** $p_3 \ge 3\sigma$; es decir, el tercer polo debe quedar al menos 3 veces más rápido que el par dominante. El mínimo es

$$t_{s,w,min} = \frac{4\,(2+3)}{1/\tau_w + b/J},$$

que con el retardo de ≈ 19 ms da 0.31–0.35 s. El diseño vigente usa $t_{s,w} = 0.4$ s, sin sobrepaso.

## 5. Lazo de posición (solo P, 50 Hz)

Sobre el lazo de velocidad ya cerrado, que se ve como un retardo equivalente $\tau_p$:

$$\tau_p s^2 + s + K_p = 0,\qquad K_{p,p} = \sigma_p - \tau_p\,\sigma_p^2,\quad \sigma_p = \frac{4}{t_{s,p}}$$

El más rápido sin oscilar es $t_{s,p} \approx 8\tau_p$. Si se pide menos, se fija $K_p = 1/(4\tau_p)$.

La versión PI, opcional, iguala $\tau_p s^3 + s^2 + K_p s + K_i = \tau_p(s^2 + 2\zeta\omega_n s + \omega_n^2)(s + p_3)$. El diseño vigente es solo P, con $t_{s,p} = 1.0$–1.3 s.

## 6. Verificación del diseño

- **Márgenes:** el panel barre la respuesta en frecuencia de cada lazo (continua, con los retardos puros $e^{-s\tau}$) y calcula cruce, margen de fase, margen de ganancia y ancho de banda.
- **Polos discretos:** calcula los polos exactos de los lazos de corriente y velocidad (Durand–Kerner).
- **Simulación:** simula la cascada con fricción, gravedad, zona muerta y cuantización del encoder.
- **Requisitos:**
  - cada lazo al menos 4 veces más rápido que el exterior;
  - cruce ≤ 1/10 del muestreo (100 / 5 / 2.5 Hz);
  - margen de fase ≥ 45°.

## 7. Resultado (reporte del 14-nov)

| Lazo | Coxa | Fémur | Tibia |
|---|---|---|---|
| Corriente PID (Kp / Ki) | 16.03 / 80162 | 17.47 / 87340 | 14.72 / 73607 |
| Velocidad SPI (Kp / Ki) | 0.00547 / 0.0480 | 0.0185 / 0.1072 | 0.00956 / 0.1044 |
| Posición PPI (Kp) | 2.084 | 2.971 | 1.772 |
| Cruce corriente / velocidad / posición | 37 / 1.4 / 0.32 Hz | 37 / 2.0 / 0.43 Hz | 37 / 1.2 / 0.28 Hz |
| Separación corriente/velocidad · velocidad/posición | 26× · 4.6× | 18× · 4.7× | 31× · 4.4× |

El margen de fase del diseño queda entre 68° y 81°. Con la planta reidentificada el 19-nov, `loop_analysis.py` del dashboard da un margen de fase de velocidad más bajo en la coxa (29°) y en la tibia (32°) con estas mismas ganancias. Conviene recalcular SPI y PPI con la planta nueva en el mismo panel.

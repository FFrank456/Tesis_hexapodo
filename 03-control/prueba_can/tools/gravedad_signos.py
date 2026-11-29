"""Corrige la compensacion de gravedad (GRAV, GRAV2) de las patas cuyo encoder lee al revés.

La gravedad se calibro en la pata 1. En una pata donde una articulacion lee al revés
(theta' = -theta, ver comun/robot.c k_inv_def) el mismo par de gravedad, escrito en SU
encoder, es:
    GRAV  G, t0           ->  G, pi - t0                    (si esa articulacion esta invertida)
    GRAV2 G, t0, otra, c  ->  G, t0' , otra, c * s_esta * s_otra
                              con t0' = pi - t0 si esta articulacion esta invertida
Se deduce de tau'(theta') = s * tau(s * theta') con tau(theta) = G cos(theta + t0)
(la corriente positiva empuja hacia el encoder positivo en cada pata).

Uso, con UNA placa conectada por USB y la pata desarmada:
  python gravedad_signos.py referencia COM6     lee la pata 1 y guarda gravedad_pata1.json
  python gravedad_signos.py ver COM17 2         muestra la actual y la que corresponde a la pata 2
  python gravedad_signos.py aplicar COM17 2     la envia, la comprueba y la guarda (NVS,SAVE)
"""
import json
import math
import os
import sys
import time

import serial

AQUI = os.path.dirname(os.path.abspath(__file__))
REF = os.path.join(AQUI, "gravedad_pata1.json")
# Mismo orden y valores que k_inv_def en comun/robot.c: coxa, femur, tibia
SIGNOS = {1: [1, 1, 1], 2: [-1, 1, -1], 3: [1, -1, -1], 4: [1, -1, -1], 5: [1, 1, -1], 6: [1, -1, 1]}
NOMBRE = ["coxa", "femur", "tibia"]


def abrir(puerto):
    p = serial.Serial()
    p.port, p.baudrate, p.timeout = puerto, 460800, 0.2
    p.dtr = p.rts = False          # no reiniciar la placa al abrir
    p.open()
    return p


def orden(p, linea, espera=0.4):
    p.reset_input_buffer()
    p.write((linea + "\n").encode())
    time.sleep(espera)
    return p.read(p.in_waiting or 1).decode(errors="replace")


def leer_cfg(p):
    """Gravedad de los 3 motores desde las lineas CFG (modo TEL,MULTI)."""
    orden(p, "TEL,MULTI", 0.3)
    cfg, buf, t0 = {}, "", time.time()
    while len(cfg) < 3 and time.time() - t0 < 4:
        buf += p.read(p.in_waiting or 1).decode(errors="replace")
        *lineas, buf = buf.split("\n")
        for l in lineas:
            f = l.strip().split(",")
            if f[0] == "CFG" and len(f) >= 32 and f[1] in ("M1", "M2", "M3"):
                cfg[int(f[1][1]) - 1] = {"grav": [float(f[18]), float(f[19])],
                                         "grav2": [float(f[24]), float(f[25]), int(f[26]), float(f[27])]}
    if len(cfg) < 3:
        sys.exit("No llegaron las lineas CFG de los 3 motores: ¿es una MOD_DRV con pata_MOD_DRV y el puerto correcto?")
    return [cfg[i] for i in range(3)]


def envolver(a):
    return math.atan2(math.sin(a), math.cos(a))


def transformar(ref, s):
    out = []
    for j in range(3):
        g, t0 = ref[j]["grav"]
        g2, t02, otra, c = ref[j]["grav2"]
        if s[j] < 0:
            t0 = envolver(math.pi - t0) if g else t0
            t02 = envolver(math.pi - t02) if g2 else t02
        if otra >= 1:
            c = c * s[j] * s[otra - 1]
        out.append({"grav": [g, round(t0, 4)], "grav2": [g2, round(t02, 4), otra, round(c, 2)]})
    return out


def igual(a, b):
    return all(abs(x - y) < 2e-3 for j in range(3) for k in ("grav", "grav2") for x, y in zip(a[j][k], b[j][k]))


def mostrar(titulo, cfg):
    print(titulo)
    for j, m in enumerate(cfg):
        g, t0 = m["grav"]
        g2, t02, otra, c = m["grav2"]
        print(f"  M{j+1} {NOMBRE[j]:5}  GRAV {g:+.4f} {t0:+.4f}   GRAV2 {g2:+.4f} {t02:+.4f} motor {otra} c {c:+.2f}")


def no_armada(p):
    r = orden(p, "CAN,STATUS", 0.5)
    if "armed=1" in r:
        sys.exit("La pata esta armada por CAN: desarmala ('d todas' en la maestra) antes de cambiar la gravedad.")


def main():
    if len(sys.argv) < 3 or sys.argv[1] not in ("referencia", "ver", "aplicar"):
        sys.exit(__doc__)
    accion, puerto = sys.argv[1], sys.argv[2]
    p = abrir(puerto)
    try:
        import re
        m = re.search(r"CAN,ID,\d+", orden(p, "CAN,ID", 0.5))
        ident = m.group(0) if m else "sin respuesta a CAN,ID"
        actual = leer_cfg(p)
        if accion == "referencia":
            if "CAN,ID,1" not in ident:
                sys.exit(f"Esta placa no es la pata 1 ({ident.strip()}): la referencia tiene que ser la pata 1.")
            json.dump(actual, open(REF, "w"), indent=1)
            mostrar("Referencia (pata 1) guardada en gravedad_pata1.json:", actual)
            return
        pata = int(sys.argv[3])
        if f"CAN,ID,{pata}" not in ident:
            sys.exit(f"La placa de {puerto} no dice ser la pata {pata}: respondio '{ident.strip()}'.")
        if not os.path.exists(REF):
            sys.exit("Falta la referencia: conecta la pata 1 y corre 'referencia' primero.")
        ref = json.load(open(REF))
        objetivo = transformar(ref, SIGNOS[pata])
        mostrar(f"Pata {pata}, signos {SIGNOS[pata]} respecto de la pata 1", [])
        mostrar(" Actual:", actual)
        mostrar(" Corresponde:", objetivo)
        if igual(actual, objetivo):
            print("YA ESTA BIEN: no hay nada que cambiar.")
            return
        if not igual(actual, ref):
            print("AVISO: la actual no es ni la de la pata 1 ni la corregida: la calibraron aparte o ya se toco.")
            if accion == "aplicar" and "--forzar" not in sys.argv:
                sys.exit("No la cambio. Si igual quieres la corregida desde la pata 1, agrega --forzar.")
        if accion == "ver":
            print("Para enviarla y guardarla: aplicar", puerto, pata)
            return
        no_armada(p)
        for j, m in enumerate(objetivo):
            g, t0 = m["grav"]
            g2, t02, otra, c = m["grav2"]
            for cmd in (f"M{j+1},GRAV,{g:.4f},{t0:.4f}", f"M{j+1},GRAV2,{g2:.4f},{t02:.4f},{otra},{c:.2f}"):
                r = orden(p, cmd)
                if "ACK" not in r:
                    sys.exit(f"La pata no acepto '{cmd}': {r.strip()[:200]}")
        nueva = leer_cfg(p)
        if not igual(nueva, objetivo):
            mostrar(" Quedo:", nueva)
            sys.exit("La gravedad no quedo como se pidio: no la guardo.")
        r = orden(p, "NVS,SAVE", 1.5)
        if "ERR" in r or "SAVE" not in r:
            sys.exit(f"NVS,SAVE fallo: {r.strip()[:200]}  (los 3 motores tienen que estar en STOP)")
        print("LISTO: gravedad corregida y guardada en la placa (NVS,SAVE).")
    finally:
        p.close()


if __name__ == "__main__":
    main()

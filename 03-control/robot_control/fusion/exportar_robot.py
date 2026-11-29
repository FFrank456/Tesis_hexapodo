"""Exporta el robot de Fusion ("segundo robot diseño") para el gemelo digital de robot_control.

Solo lectura: usa scripts readOnly del MCP local de Fusion (no modifica el diseño).
Genera robot_control/gemelo_robot.js con:
  - el marco del cuerpo: origen en el centro de las 6 coxas, a la altura de J0;
    x = -X de Fusion (frente: lado de la camara, patas 3 y 4 de Fusion), y = -Y de Fusion
    (izquierda del robot), z arriba. Es Fusion girado 180 grados alrededor de z;
  - la posicion de J0 y la direccion de cada pata;
  - mallas simplificadas del chasis, la electronica y las patas inoperativas (2 y 5 de
    Fusion) tal como estan en el diseño. Las 4 patas activas NO se exportan aqui: la pagina
    las dibuja con mallas_pata1.js movidas por los angulos reales.

Asignacion (29-nov, corregida por el usuario: el frente es -X de Fusion): ID 1 = Fusion 3,
ID 2 = Fusion 4, ID 3 = Fusion 1, ID 4 = Fusion 6. Fusion 2 y 5 (centro) inoperativas:
ID 5 = Fusion 2 (media, lado de 1 y 3), ID 6 = Fusion 5.

    python 03-control/robot_control/fusion/exportar_robot.py [--url http://127.0.0.1:53157/mcp] [--celda 1.2]
"""
import argparse
import datetime
import json
import math
import sys
import tempfile
from pathlib import Path

import numpy as np

AQUI = Path(__file__).resolve().parent
DASH = AQUI.parent.parent / "dashboard_ik_pata1"
sys.path.insert(0, str(DASH))
sys.path.insert(0, str(DASH / "fusion"))
from fusion_mcp import FusionMCP  # noqa: E402
from mesh_utils import simplify  # noqa: E402

DOCUMENTO = "segundo robot diseño"
ID_A_FUSION = {1: 3, 2: 4, 3: 1, 4: 6}          # pata fisica -> "Pata n" de Fusion
INOPERATIVAS = {5: 2, 6: 5}                     # ID de la pagina -> pata de Fusion (centro)
GIRO = np.diag([-1.0, -1.0, 1.0])               # Fusion -> cuerpo: 180 grados alrededor de z (frente = -X)

SCRIPT_JUNTAS = r'''
import adsk.core, adsk.fusion, json
def run(_context: str):
    app = adsk.core.Application.get()
    root = adsk.fusion.Design.cast(app.activeProduct).rootComponent
    out = {"doc": app.activeDocument.name, "j": {}}
    for j in root.allAsBuiltJoints:
        try:
            o = j.geometry.origin
            out["j"][j.name] = [o.x * 10, o.y * 10, o.z * 10]
        except Exception:
            pass
    print(json.dumps(out))
'''

SCRIPT_MALLAS = r'''
import adsk.core, adsk.fusion, json
OUT = r"__OUT__"
def run(_context: str):
    app = adsk.core.Application.get()
    root = adsk.fusion.Design.cast(app.activeProduct).rootComponent
    out = []
    for o in root.allOccurrences:
        if not o.isLightBulbOn:
            continue
        top = o.fullPathName.split("+")[0]
        for b in o.bRepBodies:
            if not b.isVisible:
                continue
            calc = b.meshManager.createMeshCalculator()
            calc.setQuality(adsk.fusion.TriangleMeshQualityOptions.LowQualityTriangleMesh)
            m = calc.calculate()
            out.append({"top": top, "occ": o.fullPathName, "v": [round(x * 10, 3) for x in m.nodeCoordinatesAsDouble],
                        "f": list(m.nodeIndices)})
    with open(OUT, "w") as fh:
        json.dump(out, fh)
    print(len(out))
'''


def grupo(top):
    """Grupo de malla segun la ocurrencia de primer nivel; None = pata activa (no se exporta)."""
    n = top.split(":")[0]
    if n.startswith("Pata "):
        k = int(n.split()[1])
        if k in ID_A_FUSION.values():
            return None
        return "inactivas"
    if n.startswith("Chasis") or n.startswith("Soporte_Montaje"):
        return "chasis"
    return "electronica"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--url", default="http://127.0.0.1:53157/mcp")
    ap.add_argument("--celda", type=float, default=1.2, help="celda para simplificar las mallas (mm)")
    args = ap.parse_args()
    f = FusionMCP(args.url)
    doc = f.active_document()
    if not doc or doc["name"] != DOCUMENTO:
        raise SystemExit(f"El documento activo de Fusion es '{doc and doc['name']}': activa '{DOCUMENTO}'.")
    g = json.loads(f.run_readonly(SCRIPT_JUNTAS))["j"]

    # J0 de cada pata de Fusion (la 1 no tiene geometria de junta legible: simetrica de la 4)
    j0 = {n: np.array(g[f"join_coxa_{n}_J0"]) for n in range(2, 7) if f"join_coxa_{n}_J0" in g}
    c = np.array([(j0[3][0] + j0[6][0]) / 2, (j0[2][1] + j0[5][1]) / 2, j0[3][2]])
    if 1 not in j0:
        j0[1] = np.array([2 * c[0] - j0[4][0], 2 * c[1] - j0[4][1], j0[4][2]])
    # direccion de la pata en planta (marco del cuerpo): de la coxa hacia fuera, redondeada a 45 grados
    def direccion(n):
        v = GIRO @ (j0[n] - c)
        return round(math.atan2(v[1], v[0]) / (math.pi / 4)) * (math.pi / 4)
    patas = {}
    for pid, fn in list(ID_A_FUSION.items()) + list(INOPERATIVAS.items()):
        p = GIRO @ (j0[fn] - c)
        patas[pid] = {"fusion": fn, "j0": [round(p[0], 3), round(p[1], 3), 0.0], "dir": round(direccion(fn), 6),
                      "activa": pid in ID_A_FUSION}
        print(f"  ID {pid} = Fusion {fn}: J0 ({p[0]:7.2f}, {p[1]:7.2f}) mm, direccion {math.degrees(patas[pid]['dir']):6.1f} grados")

    tmp = Path(tempfile.gettempdir()) / "robot_mallas_fusion.json"
    print("Calculando mallas en Fusion (puede tardar)...")
    f.run_readonly(SCRIPT_MALLAS.replace("__OUT__", str(tmp)))
    cuerpos = json.loads(tmp.read_text())
    tmp.unlink()
    por = {"chasis": [], "electronica": [], "inactivas": []}
    for b in cuerpos:
        k = grupo(b["top"])
        if k is None:
            continue
        v = (np.array(b["v"]).reshape(-1, 3) - c) @ GIRO.T
        por[k].append(v[np.array(b["f"]).reshape(-1, 3)])
    mallas = {}
    for k, tris in por.items():
        if not tris:
            continue
        V, F = simplify(np.vstack(tris), args.celda)
        mallas[k] = {"v": np.round(V, 2).ravel().tolist(), "f": F.ravel().tolist()}
        print(f"  malla {k:11s}: {len(F):6d} triangulos")

    datos = {
        "fuente": f"Fusion '{DOCUMENTO}' via MCP (solo lectura), {datetime.date.today().isoformat()}",
        "marco": "cuerpo: origen en el centro de las coxas a la altura de J0; x = -X de Fusion (frente, lado de la camara, "
                 "patas 1 y 2), y = -Y de Fusion (izquierda del robot, patas 1 y 3), z arriba; mm",
        "centro_en_fusion_mm": np.round(c, 3).tolist(),
        "patas": patas,
        "mallas": mallas,
    }
    destino = AQUI.parent / "gemelo_robot.js"
    destino.write_text("// Generado por fusion/exportar_robot.py. No editar a mano.\nwindow.GEMELO_ROBOT = "
                       + json.dumps(datos, separators=(",", ":")) + ";\n", encoding="utf-8")
    print(f"Escrito {destino} ({destino.stat().st_size / 1024:.0f} kB)")


if __name__ == "__main__":
    main()

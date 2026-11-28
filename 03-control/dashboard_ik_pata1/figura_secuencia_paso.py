"""Secuencia de ciclo de paso por puntos (la misma que genera web/pata_ik_3d.html) y su figura.

    python figura_secuencia_paso.py [--largo 100 --altura 30 --apoyo 0.5 --ciclos 3 --puntos 16]

Genera figures/secuencia_paso/s01_secuencia_paso.(png|svg) y puntos_secuencia.csv:
pata de Fusion en la postura central con los puntos numerados, perfil avance–altura y ángulos IK.
"""
import argparse
import csv

import numpy as np

import export_figures as ef
import trajectories as tr
from common import ROOT, load_config
from kinematics import LegKinematics

plt, C = ef.plt, ef.C


def gait_plan(L, H, beta, cycles, n):
    """Puntos (avance, lateral, vertical) en mm y su fase. Ns = round(β·N) en apoyo, Nv = N − Ns en vuelo."""
    ns = max(2, round(beta * n))
    nw = max(2, n - ns)
    out = []
    for c in range(cycles):
        for k in range(ns):
            out.append(((L / 2 - L * k / ns, 0.0, 0.0), "apoyo", c + 1))
        for k in range(nw):
            s = k / nw
            out.append(((-L / 2 + L * (s - np.sin(2 * np.pi * s) / (2 * np.pi)), 0.0, H * 0.5 * (1 - np.cos(2 * np.pi * s))), "vuelo", c + 1))
    out.append(((L / 2, 0.0, 0.0), "apoyo", cycles))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--largo", type=float, default=100)
    ap.add_argument("--altura", type=float, default=30)
    ap.add_argument("--apoyo", type=float, default=0.5)
    ap.add_argument("--ciclos", type=int, default=3)
    ap.add_argument("--puntos", type=int, default=16)
    a = ap.parse_args()
    cfg = load_config()
    kin = LegKinematics(cfg)
    qc = np.array(cfg["trayectorias"]["postura_central_cad_rad"], float)
    E = tr.local_axes(kin, qc)
    c = kin.fk(qc)
    plan = gait_plan(a.largo, a.altura, a.apoyo, a.ciclos, a.puntos)
    P, Q, ok = [], [], []
    qprev = qc
    for d, _, _ in plan:
        p = c + np.array(d) @ E / 1000
        q, st = kin.ik_best(p, qprev)
        P.append(p)
        Q.append(q)
        ok.append(st == 0)
        if st == 0:
            qprev = q
    P, Q = np.array(P), np.array(Q)
    out = ROOT / "figures" / "secuencia_paso"
    out.mkdir(parents=True, exist_ok=True)
    with open(out / "puntos_secuencia.csv", "w", newline="", encoding="utf-8-sig") as fh:
        w = csv.writer(fh)
        w.writerow(["indice", "fase", "ciclo", "avance_mm", "lateral_mm", "vertical_mm", "x_mm", "y_mm", "z_mm",
                    "q0_deg", "q1_deg", "q2_deg", "con_solucion"])
        for k, ((d, f, cy), p, q, o) in enumerate(zip(plan, P, Q, ok)):
            w.writerow([k, f, cy, *np.round(d, 3), *np.round(p * 1000, 3), *np.round(np.degrees(q), 3), o])
    E_ = ef.Exporter(cfg)
    E_.dir = out
    fig = plt.figure(figsize=(12, 7.5))
    gs = fig.add_gridspec(2, 2, width_ratios=[1.25, 1], height_ratios=[1, 1])
    ax = fig.add_subplot(gs[:, 0], projection="3d")
    pts = ef.draw_leg_mesh(ax, cfg, kin, qc, alpha=0.6)
    Pm = P * 1000
    ph = [f for _, f, _ in plan]
    for k in range(1, len(Pm)):
        col = C["femur"] if "vuelo" in (ph[k], ph[k - 1]) else C["coxa"]
        ax.plot(*Pm[k - 1:k + 1].T, color=col, lw=1.8)
    ax.scatter(*Pm.T, c=[C["femur"] if f == "vuelo" else C["coxa"] for f in ph], s=10, depthshade=False)
    for k in range(0, len(Pm), max(1, len(Pm) // 16)):
        ax.text(*Pm[k], f" {k}", fontsize=6.5, color=C["ink"])
    ef.style3d(ax)
    ef.set_equal_3d(ax, np.vstack(pts + [Pm]))
    ax.view_init(elev=18, azim=-30)   # mirando perpendicular al avance, para ver el perfil del paso
    ax.set_title("Puntos del ciclo de paso sobre la pata (postura central)", fontsize=9)
    # perfil
    ax2 = fig.add_subplot(gs[0, 1])
    D = np.array([d for d, _, _ in plan])
    for k in range(1, len(D)):
        col = C["femur"] if "vuelo" in (ph[k], ph[k - 1]) else C["coxa"]
        ax2.plot(D[k - 1:k + 1, 0], D[k - 1:k + 1, 2], color=col, lw=1.6)
    ax2.scatter(D[:, 0], D[:, 2], c=[C["femur"] if f == "vuelo" else C["coxa"] for f in ph], s=14, zorder=3)
    for k in range(a.puntos + 1):
        ax2.annotate(str(k), (D[k, 0], D[k, 2]), textcoords="offset points", xytext=(3, 4), fontsize=7)
    ax2.plot([], [], color=C["coxa"], label="apoyo (recta)")
    ax2.plot([], [], color=C["femur"], label="vuelo (cicloide)")
    ax2.set_xlabel("avance [mm]")
    ax2.set_ylabel("altura [mm]")
    ax2.set_aspect("equal", adjustable="datalim")
    ax2.legend(fontsize=7, loc="upper right")
    ax2.set_title(f"Perfil: L = {a.largo:.0f} mm, H = {a.altura:.0f} mm, β = {a.apoyo}, {a.puntos} puntos/ciclo", fontsize=9)
    # ángulos
    ax3 = fig.add_subplot(gs[1, 1])
    for i, (n, col) in enumerate(zip(["Coxa q0", "Fémur q1", "Tibia q2"], ef.JC)):
        ax3.plot(np.degrees(Q[:, i]), "-o", ms=2.5, color=col, label=n)
    for cy in range(1, a.ciclos):
        ax3.axvline(cy * a.puntos, color=C["muted"], ls=":", lw=0.8)
    ax3.set_xlabel("punto de la secuencia")
    ax3.set_ylabel("ángulo IK [°]")
    ax3.legend(fontsize=7, ncol=3)
    ax3.set_title(f"Ángulos de la cinemática inversa · {len(plan)} puntos, {a.ciclos} ciclos", fontsize=9)
    fig.tight_layout()
    E_.save(fig, "s01_secuencia_paso")
    print(f"{len(plan)} puntos, {sum(ok)} con solución; figuras y CSV en {out}")


if __name__ == "__main__":
    main()

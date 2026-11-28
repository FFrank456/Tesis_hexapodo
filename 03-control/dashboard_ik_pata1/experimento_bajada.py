"""Experimento: caída al bajar con la gravedad a favor (fémur y tibia).

Compara la réplica fiel del firmware con dos propuestas (NO están en el firmware):
  empujon_neto si la gravedad empuja en el sentido pedido, Ic e Is del empujón se reducen en |gravedad|
               (con gravedad fuerte no queda empujón y el lazo de velocidad regula la bajada)
  sostener     si la gravedad ayuda, la corriente nunca cruza a "empujar hacia abajo" ni queda en 0:
               sostiene al menos GRAVITY_HOLD_MIN_A y la bajada se regula quitando sostén
  ambas        las dos

Ensayos: la secuencia real del fémur del 20-nov (mismos objetivos que la pata) y escalones del fémur y la
tibia. Para cada movimiento: tiempo con el motor suelto, sobrevelocidad, sobrepaso, llegada y error.

    python experimento_bajada.py      ->  figures/bajada/ (PNG + SVG + tabla CSV/LaTeX)
"""
import copy
from pathlib import Path

import numpy as np

import export_figures as ef
import real_data as rd
from cascade_control import TRACK, simulate
from common import ROOT, load_config, resolve

plt, C = ef.plt, ef.C
VARIANTS = ["firmware", "empujon_neto", "sostener"]
LABEL = {"firmware": "firmware actual", "empujon_neto": "A: empujón − gravedad", "sostener": "B: sostener"}
COLOR = {"firmware": C["crit"], "empujon_neto": C["tibia"], "sostener": C["violeta"]}


def cfg_variant(cfg, v):
    c = copy.deepcopy(cfg)
    c["control"]["variante_bajada"] = v
    return c


def moves(t, ref, j_lo=0.5):
    """Índices de inicio de cada movimiento (cambio de referencia)."""
    ch = np.flatnonzero(np.abs(np.diff(ref)) > 1e-6) + 1
    return [i for i in ch if t[i] > j_lo]


def move_metrics(res, j, i0, i1, tol, ref_prev):
    t, q, w, wr = res.t, res["q"][:, j], res["w"][:, j], res["w_ref"][:, j]
    ref, pwm, st, g = res["q_ref"][i0, j], res["pwm"][:, j], res["state"][:, j], res["grav"][:, j]
    d = np.sign(ref - ref_prev)
    s = slice(i0, i1)
    assists = g[i0] * d < 0
    loose = np.sum((np.abs(pwm[s]) < 1e-9) & (st[s] == TRACK)) * 1e-3
    over_spd = float(np.max(d * w[s] - np.abs(wr[s])))
    overshoot = float(max(0.0, np.max(d * (q[s] - ref))))
    inside = np.abs(q[s] - ref) <= tol
    k = np.flatnonzero(~inside)
    t_arr = (t[s][k[-1] + 1] - t[i0]) if len(k) and k[-1] + 1 < len(inside) else (0.0 if not len(k) else np.nan)
    return {"gravedad_a_favor": bool(assists), "suelto_s": loose, "sobrevelocidad": over_spd,
            "sobrepaso_rad": overshoot, "llegada_s": t_arr, "error_final_rad": float(abs(q[i1 - 1] - ref))}


def run_steps(cfg, j, steps, q0, dwell=4.0):
    T = dwell * len(steps)
    def target(t):
        r = list(q0)
        r[j] = steps[min(int(t / dwell), len(steps) - 1)]
        return r
    return simulate(cfg, T, q0, ref=target, joints=(j,)), dwell


def summarize(rows):
    out = {}
    for v in VARIANTS:
        for kind in (True, False):
            rs = [r for r in rows if r["variante"] == v and r["gravedad_a_favor"] == kind]
            if not rs:
                continue
            arr = lambda k: np.array([r[k] for r in rs], float)
            out[(v, kind)] = {"n": len(rs), "suelto_ms": 1000 * arr("suelto_s").mean(),
                              "sobrevel_max": arr("sobrevelocidad").max(), "sobrepaso_max_mrad": 1000 * arr("sobrepaso_rad").max(),
                              "llegada_media_s": np.nanmean(arr("llegada_s")), "no_llegan": int(np.isnan(arr("llegada_s")).sum()),
                              "error_final_max_mrad": 1000 * arr("error_final_rad").max()}
    return out


def main():
    cfg = load_config()
    out = ROOT / "figures" / "bajada"
    out.mkdir(parents=True, exist_ok=True)
    E = ef.Exporter(cfg)
    E.dir = out
    rows, runs = [], {}
    # 1) Secuencia real del fémur (mismos objetivos que la pata real del 20-nov)
    data = rd.active_window(rd.load_csv(resolve(cfg, cfg["datos_reales"]["csv"])), 1)
    for v in VARIANTS:
        res = rd.simulate_like(cfg_variant(cfg, v), data, 1)
        runs[("real", v)] = res
        ref = res["q_ref"][:, 1]
        ms = moves(res.t, ref)
        for a, b in zip(ms, ms[1:] + [len(res.t)]):
            rows.append({"ensayo": "fémur 20-nov", "variante": v, **move_metrics(res, 1, a, b, cfg["control"]["tolerancia_rad"][1], ref[a - 1])})
    # 2) Escalones del fémur (tibia en 0) y de la tibia (fémur en 0.3)
    for j, steps, q0, name in [(1, [0.5, 0.0, -0.5, 0.0, 1.0, -0.8, 0.0], [0, 0, 0], "fémur escalones"),
                               (2, [0.8, 0.0, -0.8, 0.0, 1.2, -1.0, 0.0], [0, 0.3, 0], "tibia escalones")]:
        for v in VARIANTS:
            res, dw = run_steps(cfg_variant(cfg, v), j, steps, q0)
            runs[(name, v)] = res
            ref = res["q_ref"][:, j]
            ms = [0] + [int(k * dw * 1000) for k in range(1, len(steps))]
            prev = [q0[j]] + steps[:-1]
            for k, a in enumerate(ms):
                b = ms[k + 1] if k + 1 < len(ms) else len(res.t)
                rows.append({"ensayo": name, "variante": v, **move_metrics(res, j, a, b, cfg["control"]["tolerancia_rad"][j], prev[k])})

    S = summarize(rows)
    print(f"{'variante':14s} {'grav.':6s} {'n':>3s} {'suelto ms':>10s} {'sobrevel':>9s} {'sobrepaso mrad':>15s} {'llegada s':>10s} {'no llegan':>9s} {'err máx mrad':>12s}")
    for (v, kind), m in S.items():
        print(f"{v:14s} {'favor' if kind else 'contra':6s} {m['n']:3d} {m['suelto_ms']:10.1f} {m['sobrevel_max']:9.2f} {m['sobrepaso_max_mrad']:15.1f} {m['llegada_media_s']:10.2f} {m['no_llegan']:9d} {m['error_final_max_mrad']:12.1f}")

    # --- Figura 1: la secuencia del fémur, real vs variantes ---------------------------------
    t_real = data["t"]
    fig, axs = plt.subplots(3, 1, figsize=(11, 7.5), sharex=True)
    axs[0].plot(t_real, data["position_ref_rad"][:, 1], ":", color=C["ref"], label="referencia")
    axs[0].plot(t_real, data["position_rad"][:, 1], color=C["coxa"], lw=1.6, label="pata real (20-nov)")
    for v in VARIANTS:
        r = runs[("real", v)]
        axs[0].plot(r.t, r["q"][:, 1], color=COLOR[v], lw=1.1, ls="--" if v != "firmware" else "-", label=f"gemelo: {LABEL[v]}")
        axs[1].plot(r.t, r["w"][:, 1], color=COLOR[v], lw=0.9, label=LABEL[v])
        axs[2].plot(r.t, r["pwm"][:, 1], color=COLOR[v], lw=0.7, label=LABEL[v])
    axs[1].plot(runs[("real", "firmware")].t, runs[("real", "firmware")]["w_ref"][:, 1], ":", color=C["ref"], label="ref. (firmware)")
    axs[0].set_ylabel("fémur [rad enc]")
    axs[1].set_ylabel("velocidad [rad/s]")
    axs[2].set_ylabel("PWM [%]")
    axs[2].set_xlabel("tiempo [s]")
    axs[0].legend(ncol=3, fontsize=7, loc="upper left")
    axs[1].legend(ncol=5, fontsize=7, loc="upper left")
    fig.suptitle("Fémur, secuencia del 20-nov: firmware actual vs propuestas para la bajada", y=1.0)
    fig.tight_layout()
    E.save(fig, "b01_secuencia_femur")

    # --- Figura 2: zoom a una bajada (fémur escalón 0 -> 0.5) ---------------------------------
    fig, axs = plt.subplots(3, 2, figsize=(11, 7), sharex="col")
    # Con el encoder positivo el fémur BAJA: 0 → 0.5 y 0 → 1.0 son bajadas con la gravedad a favor.
    for c, (name, j, t0, t1, tit) in enumerate([("fémur escalones", 1, 0.0, 2.0, "Fémur: bajada 0 → 0.5 rad enc"),
                                                 ("fémur escalones", 1, 16.0, 18.0, "Fémur: bajada 0 → 1.0 rad enc")]):
        for v in VARIANTS:
            r = runs[(name, v)]
            m = (r.t >= t0) & (r.t <= t1)
            tt = r.t[m] - max(t0, 0)
            axs[0, c].plot(tt, r["q"][m, j], color=COLOR[v], lw=1.3, label=LABEL[v])
            axs[1, c].plot(tt, r["w"][m, j], color=COLOR[v], lw=1.0)
            axs[2, c].plot(tt, r["pwm"][m, j], color=COLOR[v], lw=0.8)
        r = runs[(name, "firmware")]
        m = (r.t >= t0) & (r.t <= t1)
        axs[0, c].plot(r.t[m] - max(t0, 0), r["q_ref"][m, j], ":", color=C["ref"], label="referencia")
        axs[1, c].plot(r.t[m] - max(t0, 0), r["w_ref"][m, j], ":", color=C["ref"])
        axs[0, c].set_title(tit, fontsize=9)
        axs[2, c].set_xlabel("tiempo [s]")
    axs[0, 0].set_ylabel("posición [rad enc]")
    axs[1, 0].set_ylabel("velocidad [rad/s]")
    axs[2, 0].set_ylabel("PWM [%]")
    axs[0, 0].legend(fontsize=7)
    fig.suptitle("Detalle de un movimiento con la gravedad a favor", y=1.0)
    fig.tight_layout()
    E.save(fig, "b02_detalle_bajada")

    # --- Tabla --------------------------------------------------------------------------------
    trows = []
    for (v, kind), m in S.items():
        g = "Movimientos con la gravedad a favor" if kind else "Movimientos contra la gravedad"
        for k, u in [("suelto_ms", "ms"), ("sobrevel_max", "rad/s"), ("sobrepaso_max_mrad", "mrad"),
                     ("llegada_media_s", "s"), ("no_llegan", ""), ("error_final_max_mrad", "mrad")]:
            trows.append({"grupo": g, "elemento": LABEL[v], "metrica": k.replace("_", " "), "valor": float(m[k]), "unidad": u})
    ef.write_tables(E, trows)
    for ext in ("csv", "tex"):
        (out / f"tabla_metricas.{ext}").replace(out / f"tabla_bajada.{ext}")
    print("Figuras en", out)


if __name__ == "__main__":
    main()

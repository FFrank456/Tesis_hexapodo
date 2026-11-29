/*
 * Gemelo digital 3D del robot (robot_control.html). Usa el visor WebGL de dashboard_ik_pata1
 * (sin librerias, funciona sin internet).
 *   - Chasis, electronica y patas inoperativas: mallas de Fusion (gemelo_robot.js), fijas.
 *   - Patas activas: mallas de la pata (mallas_pata1.js, marco de la pata, pose cero) movidas
 *     con la cinematica CAD (cinematica_cad.js) y colocadas en su J0 del cuerpo.
 * Marco del cuerpo (mm): x al frente (patas 1 y 2, -X de Fusion), y a la izquierda del robot
 * (patas 1 y 3), z arriba.
 */
"use strict";
(function (global) {
  const { Visor, M4 } = global.Visor3D;
  const mul3 = (A, B) => A.map((r) => [0, 1, 2].map((j) => r[0] * B[0][j] + r[1] * B[1][j] + r[2] * B[2][j]));
  const mv = (R, v) => [0, 1, 2].map((i) => R[i][0] * v[0] + R[i][1] * v[1] + R[i][2] * v[2]);
  const rotZ = (a) => [[Math.cos(a), -Math.sin(a), 0], [Math.sin(a), Math.cos(a), 0], [0, 0, 1]];
  const ID3 = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
  const COL = {
    chasis: [0.42, 0.47, 0.54], electronica: [0.2, 0.55, 0.4], inactivas: [0.62, 0.64, 0.68],
    base: [0.5, 0.53, 0.58], eslabon: [0.78, 0.8, 0.84], sel: [0.12, 0.5, 0.88], fantasma: [0.12, 0.5, 0.88], suelo: [0.84, 0.86, 0.89],
  };
  const ESL = ["base", "coxa", "femur", "tibia"];

  class GemeloRobot {
    /* o: {gemelo, mallas, geometria, cad, sg: () => signos, alElegir(id)} */
    constructor(canvas, overlay, o) {
      Object.assign(this, o);
      this.v = new Visor(canvas, overlay);
      this.v.bg = [0.985, 0.987, 0.99];
      this.v.cam = { target: [0, 0, -35], yaw: -2.45, pitch: 0.5, dist: 720, fov: 0.6 };
      this.v.home = JSON.parse(JSON.stringify(this.v.cam));
      this.v.onchange = () => { this.sucio = true; };
      /* rotulos con contorno blanco sobre fondo claro */
      this.v.text = function (p, t, color = "#1b2330", dx = 6, dy = -6, bold = false) {
        const q = this.project(p); if (q[2] <= 0) return; const c = this.ctx, d = this.dpr;
        c.font = `${bold ? "600 " : ""}${12 * d}px system-ui, Segoe UI, sans-serif`;
        c.lineWidth = 3 * d; c.strokeStyle = "rgba(255,255,255,0.92)"; c.strokeText(t, q[0] + dx * d, q[1] + dy * d);
        c.fillStyle = color; c.fillText(t, q[0] + dx * d, q[1] + dy * d);
      };
      for (const [k, m] of Object.entries(o.gemelo.mallas)) this.v.setMesh(k, m.v, m.f);
      for (const k of ESL) this.v.setMesh("pata_" + k, o.mallas[k].v, o.mallas[k].f);
      this.sueloZ = null;
      this.opciones = { fantasma: true, ejes: true, suelo: true, rotulos: true };
      overlay.addEventListener("click", (e) => this.clic(e));
    }
    vista(nombre) {
      const c = this.v.cam;
      const v = { iso: [-2.45, 0.5], superior: [-Math.PI / 2, 1.5], frente: [0, 0.12], lado: [-Math.PI / 2, 0.12] }[nombre];
      if (v) { c.yaw = v[0]; c.pitch = v[1]; c.target = [0, 0, -35]; this.sucio = true; }
    }
    /* Transformaciones de los 4 eslabones de la pata pos con angulos de su encoder q. */
    eslabones(pos, q) {
      const sg = this.sg(), G = this.geometria;
      const qm = q.map((v, j) => v * sg[pos][j]), qc = qm.map((v, j) => v * G.signo[j] + G.offset[j]);
      const fr = this.cad.frames(qc), p = this.gemelo.patas[pos + 1], Rb = rotZ(p.dir), j0 = p.j0;
      const piezas = [[ID3, [0, 0, 0], [0, 0, 0]], [fr.R[0], G.p0, fr.pts[0]], [fr.R[1], G.p1, fr.pts[1]], [fr.R[2], G.p2, fr.pts[2]]];
      const M = piezas.map(([R, pl, J]) => {
        const Rt = mul3(Rb, R), Rp = mv(R, pl), t = mv(Rb, [J[0] - Rp[0], J[1] - Rp[1], J[2] - Rp[2]]);
        return M4.fromRT(Rt, [t[0] + j0[0], t[1] + j0[1], t[2] + j0[2]]);
      });
      const aCuerpo = (pt) => { const r = mv(Rb, pt); return [r[0] + j0[0], r[1] + j0[1], r[2] + j0[2]]; };
      return { M, puntos: fr.pts.map(aCuerpo), Rb, j0 };
    }
    clic(e) {
      if (!this.ultimo) return;
      const r = this.v.ov.getBoundingClientRect(), d = this.v.dpr || 1, x = (e.clientX - r.left) * d, y = (e.clientY - r.top) * d;
      let mejor = null, dm = 60 * d;
      for (const [id, pts] of Object.entries(this.ultimo)) for (const p of pts) {
        const s = this.v.project(p); if (s[2] <= 0) continue;
        const dd = Math.hypot(s[0] - x, s[1] - y); if (dd < dm) { dm = dd; mejor = +id; }
      }
      if (mejor && this.alElegir) this.alElegir(mejor);
    }
    /* patas: {id: {q, consigna, activa, estado:'ok'|'warn'|'err'|''}}, sel: id elegido */
    dibujar(patas, sel) {
      this._ult = [patas, sel];
      const lista = [];
      lista.push({ mesh: "chasis", col: COL.chasis, alpha: 1 }, { mesh: "electronica", col: COL.electronica, alpha: 1 },
        { mesh: "inactivas", col: COL.inactivas, alpha: 0.35 });
      const puntos = {}, pies = [];
      for (const [sid, p] of Object.entries(patas)) {
        const id = +sid, pos = id - 1;
        if (!p.activa) continue;
        const elegida = id === sel;
        if (p.q) {
          const e = this.eslabones(pos, p.q);
          e.M.forEach((M, k) => lista.push({ mesh: "pata_" + ESL[k], M, col: k === 0 ? COL.base : elegida ? COL.sel : COL.eslabon, alpha: 1 }));
          puntos[id] = e.puntos; pies.push(e.puntos[3]);
          p._e = e;
        } else p._e = null;
        if (this.opciones.fantasma && p.consigna) {
          const e = this.eslabones(pos, p.consigna);
          e.M.slice(1).forEach((M, k) => lista.push({ mesh: "pata_" + ESL[k + 1], M, col: COL.fantasma, alpha: 0.22 }));
          p._c = e;
        } else p._c = null;
      }
      this.ultimo = puntos;
      /* suelo: a la altura del pie mas bajo (o 80 mm bajo la coxa si no hay lectura) */
      const zs = pies.length ? Math.min(...pies.map((x) => x[2])) : -80;
      if (this.opciones.suelo && this.sueloZ !== Math.round(zs)) {
        this.sueloZ = Math.round(zs); const L = [], R = 300, s = 25;
        for (let k = -R; k <= R; k += s) L.push(k, -R, zs, k, R, zs, -R, k, zs, R, k, zs);
        this.v.setLines("suelo", L);
      }
      if (this.opciones.suelo) lista.push({ mesh: "suelo", col: COL.suelo, alpha: 1 });
      this.v.draw(lista);
      /* capa 2D */
      const v = this.v;
      if (this.opciones.ejes) {
        v.arrow([0, 0, 0], [70, 0, 0], "#d23f3f", "x frente"); v.arrow([0, 0, 0], [0, 70, 0], "#1e9a57", "y"); v.arrow([0, 0, 0], [0, 0, 70], "#0b6bcb", "z");
        const p = patas[sel];
        if (p && p._e) {
          const { Rb, j0 } = p._e, ex = mv(Rb, [45, 0, 0]), ey = mv(Rb, [0, 45, 0]);
          v.arrow(j0, ex, "#e07a7a", "xₚ"); v.arrow(j0, ey, "#5cbf8a", "yₚ"); v.arrow(j0, [0, 0, 45], "#5a9fe0", "zₚ");
        }
      }
      if (this.opciones.rotulos) {
        for (const [sid, p] of Object.entries(patas)) {
          const id = +sid, g = this.gemelo.patas[id], o = [g.j0[0] + 30 * Math.cos(g.dir), g.j0[1] + 30 * Math.sin(g.dir), 30];
          v.text(o, p.activa ? String(id) : `⊗ ${id}`, p.activa ? (id === sel ? "#0b6bcb" : "#1b2330") : "#8a93a0", 0, 0, true);
        }
      }
      for (const [sid, p] of Object.entries(patas)) {
        const id = +sid; if (!p._e) continue;
        const col = { ok: "#1e9a57", warn: "#c7860a", err: "#d23f3f" }[p.estado] || "#8a93a0";
        v.dot(p._e.puntos[3], col, id === sel ? 5 : 3.5);
        if (p._c) { v.line([p._c.puntos[3], p._e.puntos[3]], "#0b6bcb", 1.2, [4, 3]); v.dot(p._c.puntos[3], "#0b6bcb", 3); }
        if (id === sel) { const f = p._e.puntos[3]; v.text(f, `pie (${f[0].toFixed(0)}, ${f[1].toFixed(0)}, ${f[2].toFixed(0)}) mm`, "#1b2330", 8, 14); }
      }
      this.sucio = false;
    }
    /* PNG con la escena y los rotulos (para la presentacion) */
    imagen() {
      if (this._ult) this.dibujar(...this._ult);   /* misma tarea: el lienzo WebGL aun tiene la escena */
      const a = this.v.cv, b = this.v.ov, c = document.createElement("canvas");
      c.width = a.width; c.height = a.height;
      const g = c.getContext("2d"); g.drawImage(a, 0, 0); g.drawImage(b, 0, 0);
      return c.toDataURL("image/png");
    }
  }
  global.GemeloRobot = GemeloRobot;
})(window);

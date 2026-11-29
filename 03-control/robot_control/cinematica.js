/*
 * Cinematica del hexapodo (Unidad 2) para robot_control.html. Calculo puro, sin E/S.
 * Es la misma matematica de 03-control/prueba_can/comun/robot.c y secuencia.c (la prueba
 * tests/test_cinematica.js la compara con el C), mas las secuencias por pata.
 *
 * Unidades: mm, rad, s. Angulos q = los del ENCODER de cada pata (los que se le mandan):
 * q_pata = signo[pos][j] * q_modelo, con el modelo = convencion de la pata 1.
 * Marco de la pata (J0): x hacia fuera de la pata, y lateral, z arriba.
 * Marco del cuerpo: origen en el centro, a la altura de J0; x al frente (patas 1 y 2 en la
 * configuracion de 4 patas; 1 y 6 en la de 6),
 * y hacia el lado 1-2-3, z arriba. Posicion pos = 0..5 = patas 1..6 (ID n = posicion n).
 */
(function (raiz) {
  "use strict";
  /* montaje (opcional, 28-nov): {x:[6], y:[6], dir:[6]} por posicion (ID-1), del gemelo de Fusion;
   * si se da, reemplaza a la tabla de robot.c reordenada con 'orden'. */
  function modelo(orden = [0, 1, 2, 3, 4, 5], activas = [0, 1, 2, 3, 4, 5], cad = null, montaje = null) {
    const L1 = 50.0, H1 = 6.05, DLAT = -0.071, L2 = 60.0, L3 = 104.4199, GAMMA = 0.355623;
    const BX = montaje ? montaje.x.slice() : [61.51, 5.0, -61.51, -61.51, 5.0, 61.51].map((_, i, valores) => valores[orden[i]]);
    const BY = montaje ? montaje.y.slice() : [46.66, 62.94, 46.66, -46.66, -62.94, -46.66].map((_, i, valores) => valores[orden[i]]);
    const DIR = montaje ? montaje.dir.slice() : [0.785398, 1.570796, 2.356194, -2.356194, -1.570796, -0.785398].map((_, i, valores) => valores[orden[i]]);
    /* Orden antihorario (vista desde arriba) de las 6 posiciones: para poligonos de apoyo. */
    const angulo = BX.map((x, i) => Math.atan2(BY[i], x));
    const rangoCCW = [0, 1, 2, 3, 4, 5].sort((a, b) => angulo[a] - angulo[b]).reduce((r, p, k) => { r[p] = k; return r; }, []);
    const pares = activas.length === 6 ? activas.map((i) => [i, (i + 1) % 6])
      : activas.flatMap((i) => activas.filter((j) => j > i).map((j) => [i, j]));
    const SIGNO_MOD = [1, -1, 1];                  /* encoder de la pata 1 -> angulo geometrico */
    const LIM_MIN = [-0.5, -1.0, -1.0], LIM_MAX = [0.6, 1.0, 0.7];     /* modelo (robot.c) */
    const CAN_MIN = [-0.5, -1.8, -2.0], CAN_MAX = [1.5, 1.8, 2.0];     /* encoder de cada pata (can_protocol.h; fémur ±1,8 y tibia ±2,0 desde el 29-nov) */
    /* Signo de cada pata respecto de la pata 1, medido el 27-nov (robot.c k_inv_def).
     * 29-nov: coxa de la pata 4 invertida (el gemelo la movia al reves que la pata real). */
    const SIGNOS_DEF = [[1, 1, 1], [-1, 1, -1], [1, -1, -1], [-1, -1, -1], [1, 1, -1], [1, -1, 1]];
    const SEP_MIN = 25, HZ = 50, VMAX = 1.0, VINI = 0.35, TINI_MIN = 2.0, GRADO = Math.PI / 180;
    const OK = 0, INALC = 1, LIM_C = 2, LIM_F = 3, LIM_T = 4, INEST = 5, PARAM = 6, CHOQUE = 7, VEL = 8, VACIA = 9;
    const MOTIVO = ["OK", "inalcanzable", "limite de la coxa", "limite del femur", "limite de la tibia", "inestable",
      "parametros fuera de rango", "choque entre patas vecinas", "velocidad articular > 1 rad/s", "sin puntos"];

    const aCad = (q) => q.map((v, j) => v * cad.geometria.signo[j] + cad.geometria.offset[j]);
    const desdeCad = (q) => q.map((v, j) => (v - cad.geometria.offset[j]) / cad.geometria.signo[j]);

    function inversaCAD(pos, p, sg, referencia, rama) {
      const { geometria: G, ik, fk, norm, sub } = cad;
      const soluciones = [];
      for (const coxa of [1, -1]) for (const codo of [G.rama_codo, -G.rama_codo]) {
        const idRama = coxa === 1 ? codo : 2 * codo;
        if (rama !== undefined && rama !== idRama) continue;
        const qc = ik(p, codo, coxa);
        if (!qc || norm(sub(fk(qc), p)) > 1e-3) continue;
        const qBase = desdeCad(qc);
        const q = qBase.map((v, j) => v * sg[pos][j]);
        const fuera = q.findIndex((v, j) => v < CAN_MIN[j] || v > CAN_MAX[j] ||
          qBase[j] < G.lim_enc[j][0] || qBase[j] > G.lim_enc[j][1]);
        soluciones.push({ r: fuera < 0 ? OK : LIM_C + fuera, q, rama: idRama });
      }
      if (!soluciones.length) return { r: INALC, q: null };
      soluciones.sort((a, b) => Number(a.r !== OK) - Number(b.r !== OK) ||
        norm(sub(a.q, referencia)) - norm(sub(b.q, referencia)));
      return soluciones[0];
    }

    /* ---------- una pata ---------- */
    function directa(q) {                 /* encoder (convencion pata 1) -> pie, marco J0 */
      if (cad) return cad.fk(aCad(q));
      const th0 = SIGNO_MOD[0] * q[0], th1 = SIGNO_MOD[1] * q[1], th2 = SIGNO_MOD[2] * q[2];
      const phi = th1 - th2 - GAMMA, r = L1 + L2 * Math.cos(th1) + L3 * Math.cos(phi);
      return [r * Math.cos(th0) - DLAT * Math.sin(th0), r * Math.sin(th0) + DLAT * Math.cos(th0), H1 + L2 * Math.sin(th1) + L3 * Math.sin(phi)];
    }
    const envolver = (a) => Math.atan2(Math.sin(a), Math.cos(a));
    function inversa(p) {                 /* pie, marco J0 -> {r, q} (convencion pata 1) */
      if (cad) return inversaCAD(0, p, SIGNOS_DEF, [0, 0, 0]);
      const x = p[0], y = p[1], rho2 = x * x + y * y;
      if (!(rho2 >= DLAT * DLAT)) return { r: INALC, q: null };
      let r = Math.sqrt(rho2 - DLAT * DLAT);
      let th0 = envolver(Math.atan2(y, x) - Math.atan2(DLAT, r));
      if (Math.abs(th0) > Math.PI / 2) { r = -r; th0 = envolver(Math.atan2(y, x) - Math.atan2(DLAT, r)); }
      const a = r - L1, b = p[2] - H1;
      let c = (a * a + b * b - L2 * L2 - L3 * L3) / (2 * L2 * L3);
      if (!(Math.abs(c) <= 1.000001)) return { r: INALC, q: null };
      c = Math.max(-1, Math.min(1, c));
      const beta = -Math.acos(c);
      const th1 = envolver(Math.atan2(b, a) - Math.atan2(L3 * Math.sin(beta), L2 + L3 * Math.cos(beta)));
      const th2 = -beta - GAMMA;
      const q = [th0 * SIGNO_MOD[0], th1 * SIGNO_MOD[1], th2 * SIGNO_MOD[2]];
      for (let j = 0; j < 3; j++) if (q[j] < LIM_MIN[j] || q[j] > LIM_MAX[j]) return { r: LIM_C + j, q };
      return { r: OK, q };
    }
    function directaPata(pos, q, sg) { return directa(q.map((v, j) => v * sg[pos][j])); }
    /* Inversa para la pata pos: angulos de SU encoder; exige tambien el rango CAN en ese encoder. */
    function inversaPata(pos, p, sg, referencia = [0, 0, 0], rama) {
      if (cad) return inversaCAD(pos, p, sg, referencia, rama);
      const s = inversa(p);
      if (!s.q) return s;
      const q = s.q.map((v, j) => v * sg[pos][j]);
      if (s.r !== OK) return { r: s.r, q };
      for (let j = 0; j < 3; j++) if (q[j] < CAN_MIN[j] || q[j] > CAN_MAX[j]) return { r: LIM_C + j, q };
      return { r: OK, q };
    }
    function j0ACuerpo(pos, p) {
      const c = Math.cos(DIR[pos]), s = Math.sin(DIR[pos]);
      return [BX[pos] + c * p[0] - s * p[1], BY[pos] + s * p[0] + c * p[1], p[2]];
    }
    function cuerpoAJ0(pos, p) {
      const c = Math.cos(DIR[pos]), s = Math.sin(DIR[pos]), x = p[0] - BX[pos], y = p[1] - BY[pos];
      return [c * x + s * y, -s * x + c * y, p[2]];
    }
    /* Puntos J0, J1, J2 y pie de la pata pos en el marco del cuerpo (para dibujar). */
    function puntosPata(pos, q, sg) {
      if (cad) {
        const qc = aCad(q.map((v, j) => v * sg[pos][j]));
        const giro = cad.geometria.s0 * qc[0];
        return cad.points(qc).map((p) => {
          const [x, y, z] = j0ACuerpo(pos, p);
          return { x, y, z, r: p[0] * Math.cos(giro) + p[1] * Math.sin(giro) };
        });
      }
      const t = q.map((v, k) => v * sg[pos][k] * SIGNO_MOD[k]), ph = t[1] - t[2] - GAMMA;
      const r2 = L1 + L2 * Math.cos(t[1]), z2 = H1 + L2 * Math.sin(t[1]);
      return [[0, 0], [L1, H1], [r2, z2], [r2 + L3 * Math.cos(ph), z2 + L3 * Math.sin(ph)]]
        .map(([r, z]) => { const l = [r * Math.cos(t[0]) - DLAT * Math.sin(t[0]), r * Math.sin(t[0]) + DLAT * Math.cos(t[0]), z]; const b = j0ACuerpo(pos, l); return { x: b[0], y: b[1], z: b[2], r }; });
    }

    /* ---------- varias patas ---------- */
    function puntoSeg(px, py, ax, ay, bx, by) {
      const dx = bx - ax, dy = by - ay, l2 = dx * dx + dy * dy;
      let u = l2 > 0.001 ? ((px - ax) * dx + (py - ay) * dy) / l2 : 0;
      u = Math.max(0, Math.min(1, u));
      return Math.hypot(px - ax - u * dx, py - ay - u * dy);
    }
    /* Separacion en planta entre las patas i y j, como segmentos J0 -> pie (robot.c). */
    function separacion(pies, i, j) {
      const ax = BX[i], ay = BY[i], bx = pies[i][0], by = pies[i][1], cx = BX[j], cy = BY[j], dx = pies[j][0], dy = pies[j][1];
      const o1 = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax), o2 = (bx - ax) * (dy - ay) - (by - ay) * (dx - ax);
      const o3 = (dx - cx) * (ay - cy) - (dy - cy) * (ax - cx), o4 = (dx - cx) * (by - cy) - (dy - cy) * (bx - cx);
      if (o1 * o2 < 0 && o3 * o4 < 0) return 0;
      return Math.min(puntoSeg(bx, by, cx, cy, dx, dy), puntoSeg(dx, dy, ax, ay, bx, by), puntoSeg(ax, ay, cx, cy, dx, dy), puntoSeg(cx, cy, ax, ay, bx, by));
    }
    /* Margen de estabilidad (mm) con todos los pies dados apoyados, centro de masa en el origen. */
    function margen(pies) {
      let m = 1e9;
      for (let k = 0; k < pies.length; k++) {
        const a = pies[k], b = pies[(k + 1) % pies.length], dx = b[0] - a[0], dy = b[1] - a[1], len = Math.hypot(dx, dy);
        if (len < 1) continue;
        m = Math.min(m, (dy * a[0] - dx * a[1]) / len);
      }
      return m;
    }
    const suave = (u) => (u <= 0 ? 0 : u >= 1 ? 1 : u * u * u * (10 + u * (-15 + 6 * u)));

    /* ---------- secuencia de posturas del cuerpo (secuencia.c) ---------- */
    /* poses: [{t, x, y, alt, roll, pitch, yaw}] con angulos en GRADOS (como los escribe el usuario). */
    function pieCuerpo(radio, b, pos) {
      const f = j0ACuerpo(pos, [radio, 0, 0]);
      const d0 = f[0] - b.x, d1 = f[1] - b.y, d2 = -b.alt;
      const cr = Math.cos(b.roll), sr = Math.sin(b.roll), cp = Math.cos(b.pitch), sp = Math.sin(b.pitch), cy = Math.cos(b.yaw), sy = Math.sin(b.yaw);
      return [cy * cp * d0 + sy * cp * d1 - sp * d2,
        (cy * sp * sr - sy * cr) * d0 + (sy * sp * sr + cy * cr) * d1 + cp * sr * d2,
        (cy * sp * cr + sy * sr) * d0 + (sy * sp * cr - cy * sr) * d1 + cp * cr * d2];
    }
    function planCuerpo(poses, radio, qIni, sg) {
      const k = poses.map((p) => ({ t: p.t, x: p.x, y: p.y, alt: p.alt, roll: p.roll * GRADO, pitch: p.pitch * GRADO, yaw: p.yaw * GRADO }));
      const plan = { tipo: "cuerpo", n: k.length, k, radio, sg, patas: activas };
      if (!k.length) return Object.assign(plan, { r: VACIA });
      const qk0 = [];
      for (let i = 0; i < 6; i++) {
        if (!activas.includes(i)) { qk0.push(null); continue; }
        const s = inversaPata(i, cuerpoAJ0(i, pieCuerpo(radio, k[0], i)), sg, qIni[i] || undefined);
        if (s.r !== OK) return Object.assign(plan, { r: s.r, pos: i, t: 0 });
        qk0.push(s.q);
      }
      plan.qIni = qIni.map((q, i) => (qk0[i] ? (q ? recortarCan(q) : qk0[i].slice()) : null));
      plan.qK0 = qk0;
      let dmax = 0;
      for (const i of activas) for (let j = 0; j < 3; j++) dmax = Math.max(dmax, Math.abs(qk0[i][j] - plan.qIni[i][j]));
      plan.tIni = Math.max(TINI_MIN, k[0].t || 0, 1.875 * dmax / VINI);
      plan.dur = plan.tIni + k.slice(1).reduce((a, p) => a + p.t, 0);
      plan.at = (t) => evalCuerpo(plan, t);
      plan.r = OK;
      return plan;
    }
    function poseEn(plan, t) {
      const k = plan.k;
      if (t <= plan.tIni) return k[0];
      let tau = t - plan.tIni, j = 1;
      while (j < k.length && tau > k[j].t) { tau -= k[j].t; j++; }
      if (j >= k.length) return k[k.length - 1];
      const a = k[j - 1], b = k[j], u = b.t > 0 ? suave(tau / b.t) : 1, m = (p) => a[p] + (b[p] - a[p]) * u;
      return { x: m("x"), y: m("y"), alt: m("alt"), roll: m("roll"), pitch: m("pitch"), yaw: m("yaw") };
    }
    function evalCuerpo(plan, t) {
      t = Math.max(0, Math.min(t, plan.dur));
      const q = [], pies = [];
      let r = OK, pos = -1;
      if (t < plan.tIni) {
        const u = suave(t / plan.tIni);
        for (let i = 0; i < 6; i++) {
          if (!activas.includes(i)) { q.push(null); pies.push(null); continue; }
          const qi = plan.qIni[i].map((v, j) => v + (plan.qK0[i][j] - v) * u);
          q.push(qi); pies.push(j0ACuerpo(i, directaPata(i, qi, plan.sg)));
        }
        return { r, pos, q, pies, apoyo: false };
      }
      const b = poseEn(plan, t);
      for (let i = 0; i < 6; i++) {
        if (!activas.includes(i)) { q.push(null); pies.push(null); continue; }
        const pc = pieCuerpo(plan.radio, b, i), s = inversaPata(i, cuerpoAJ0(i, pc), plan.sg, plan.qK0[i]);
        q.push(s.q || [0, 0, 0]); pies.push(pc);
        if (s.r !== OK && r === OK) { r = s.r; pos = i; }
      }
      return { r, pos, q, pies, apoyo: true };
    }

    /* ---------- secuencia por pata ---------- */
    /* lineas: [{pata (1..6), t, p:[x,y,z], marco:'P'|'C'}]. Cada pata recorre SUS puntos en orden,
     * todas a la vez desde t = 0. Primer tramo: articular, de la pose actual al primer punto
     * (como la secuencia del cuerpo); los siguientes: el pie en linea recta, jerk minimo.
     * Las patas sin puntos no reciben ordenes.
     * opciones.sincronizar: el primer tramo dura lo mismo en todas (el mas largo), para que
     * los puntos siguientes ocurran a la vez en todas las patas (marcha). */
    function planPatas(lineas, qAct, sg, opciones = {}) {
      const plan = { tipo: "patas", sg, patas: [], tramos: [], qAct };
      for (let i = 0; i < 6; i++) plan.tramos.push([]);
      for (const l of lineas) {
        const pos = l.pata - 1;
        if (!(pos >= 0 && pos < 6) || !(l.t >= 0.2 && l.t <= 120) || !l.p.every(Number.isFinite) || !"PC".includes(l.marco))
          return Object.assign(plan, { r: PARAM, pos, t: 0, linea: l });
        const pc = l.marco === "C" ? l.p.slice() : j0ACuerpo(pos, l.p);
        plan.tramos[pos].push({ t: l.t, pc });
      }
      plan.dur = 0;
      for (let i = 0; i < 6; i++) {
        const tr = plan.tramos[i];
        if (!tr.length) continue;
        if (!qAct[i]) return Object.assign(plan, { r: PARAM, pos: i, t: 0, sinLectura: true });
        plan.patas.push(i);
        const q0 = recortarCan(qAct[i]);
        let s = inversaPata(i, cuerpoAJ0(i, tr[0].pc), sg, q0);
        if (s.r !== OK) return Object.assign(plan, { r: s.r, pos: i, t: 0 });
        if (cad && tr.length > 1) {
          // El primer tramo es articular: puede preparar la rama que servirá en los tramos cartesianos.
          const opciones = [s.rama, ...[-1, 1, -2, 2].filter((rama) => rama !== s.rama)]
            .map((rama) => tr.map((x) => inversaPata(i, cuerpoAJ0(i, x.pc), sg, q0, rama)));
          const compatibles = opciones.filter((sols) => sols.every((sol) => sol.r === OK));
          compatibles.sort((a, b) => cad.norm(cad.sub(a[0].q, q0)) - cad.norm(cad.sub(b[0].q, q0)));
          if (!compatibles.length) {
            const j = opciones[0].findIndex((sol) => sol.r !== OK);
            return Object.assign(plan, { r: opciones[0][j].r, pos: i, t: tr.slice(0, j + 1).reduce((total, x) => total + x.t, 0) });
          }
          compatibles[0].forEach((sol, j) => { tr[j].q1 = sol.q; });
          s = compatibles[0][0];
        }
        tr[0].rama = s.rama;
        const dq = Math.max(...q0.map((v, j) => Math.abs(s.q[j] - v)));
        tr[0].t = Math.max(tr[0].t, 1.875 * dq / VINI, 0.5);
        tr[0].q0 = q0; tr[0].q1 = s.q;
      }
      if (!plan.patas.length) return Object.assign(plan, { r: VACIA });
      plan.tIni = Math.max(...plan.patas.map((i) => plan.tramos[i][0].t));
      if (opciones.sincronizar) for (const i of plan.patas) plan.tramos[i][0].t = plan.tIni;
      for (const i of plan.patas) plan.dur = Math.max(plan.dur, plan.tramos[i].reduce((d, x) => d + x.t, 0));
      plan.at = (t) => evalPatas(plan, t);
      plan.r = OK;
      return plan;
    }
    function evalPatas(plan, t) {
      const q = [], pies = [];
      let r = OK, pos = -1;
      for (let i = 0; i < 6; i++) {
        const tr = plan.tramos[i];
        if (!tr.length) {
          const qa = plan.qAct[i];
          q.push(null); pies.push(qa ? j0ACuerpo(i, directaPata(i, qa, plan.sg)) : null);
          continue;
        }
        let tau = Math.max(0, t), j = 0;
        while (j < tr.length - 1 && tau > tr[j].t) { tau -= tr[j].t; j++; }
        const u = suave(Math.min(1, tau / tr[j].t));
        if (j === 0) {
          const qi = tr[0].q0.map((v, k) => v + (tr[0].q1[k] - v) * u);
          q.push(qi); pies.push(j0ACuerpo(i, directaPata(i, qi, plan.sg)));
          continue;
        }
        const a = tr[j - 1].pc, b = tr[j].pc, pc = a.map((v, k) => v + (b[k] - v) * u);
      const s = inversaPata(i, cuerpoAJ0(i, pc), plan.sg, tr[j - 1].q1, tr[0].rama);
        q.push(s.q || [0, 0, 0]); pies.push(pc);
        if (s.r !== OK && r === OK) { r = s.r; pos = i; }
      }
      return { r, pos, q, pies, apoyo: false };
    }

    /* ---------- marcha estatica (una pata en el aire a la vez) ---------- */
    /* Antes de levantar cada pata, el cuerpo se desplaza (todos los pies apoyados) hasta que
     * el centro (centro de masa supuesto) quede a >= o.margen mm dentro del triangulo de las
     * otras patas. Luego la pata sube o.altura, avanza o.paso y baja; el cuerpo no se mueve.
     * El cuerpo avanza o.paso/n en cada desplazamiento. Todo en el marco del cuerpo, con los
     * pies apoyados fijos en el suelo (marco mundo, sin giro).
     * o: {base:[x,y,z] pie nominal en el marco de cada pata, paso, altura, margen, orden
     *     (posiciones en el orden de vuelo), ciclos, tCambio, tVuelo, tIni}. */
    function ccw(posiciones) { return posiciones.slice().sort((a, b) => rangoCCW[a] - rangoCCW[b]); }
    function distanciasBordes(px, py, pts) {     /* distancia (con signo, + = dentro) a cada lado */
      return pts.map((a, k) => {
        const b = pts[(k + 1) % pts.length], dx = b[0] - a[0], dy = b[1] - a[1], len = Math.hypot(dx, dy) || 1;
        return { d: (dx * (py - a[1]) - dy * (px - a[0])) / len, nx: -dy / len, ny: dx / len };
      });
    }
    function planMarcha(o, qAct, sg) {
      const sec = o.orden, n = sec.length, S = o.paso, zS = o.base[2];
      const nom = [], w = [];
      for (const i of activas) nom[i] = j0ACuerpo(i, o.base);
      sec.forEach((i, k) => { w[i] = [nom[i][0] - S / 2 + (k + 1) * S / n, nom[i][1]]; });
      const lineas = [];
      const punto = (i, b, dz, t) => lineas.push({ pata: i + 1, t, p: [w[i][0] - b[0], w[i][1] - b[1], zS + dz], marco: "C" });
      let fwd = 0, b = [0, 0];
      for (const i of activas) punto(i, b, 0, o.tIni);
      for (let c = 0; c < o.ciclos; c++) {
        for (const L of sec) {
          fwd += S / n;
          b = [fwd, 0];
          const apoyo = ccw(activas.filter((i) => i !== L)).map((i) => w[i]);
          for (let it = 0; it < 8; it++) {               /* lleva el centro dentro del triangulo */
            const ds = distanciasBordes(b[0], b[1], apoyo), m = ds.reduce((x, y) => (y.d < x.d ? y : x));
            if (m.d >= o.margen) break;
            b = [b[0] + m.nx * (o.margen - m.d + 0.01), b[1] + m.ny * (o.margen - m.d + 0.01)];
          }
          for (const i of activas) punto(i, b, 0, o.tCambio);
          const tv = o.tVuelo;
          for (const i of activas) punto(i, b, i === L ? o.altura : 0, tv * 0.25);
          w[L] = [w[L][0] + S, w[L][1]];
          for (const i of activas) punto(i, b, i === L ? o.altura : 0, tv * 0.5);
          for (const i of activas) punto(i, b, 0, tv * 0.25);
        }
      }
      b = [fwd, 0];
      for (const i of activas) punto(i, b, 0, o.tCambio);
      const plan = planPatas(lineas, qAct, sg, { sincronizar: true });
      return Object.assign(plan, { estabilidad: true, zSuelo: zS, margenMin: o.margen * 0.5, avance: fwd });
    }

    /* Una pata, de q0 a q1 (angulos de su encoder) en el espacio articular, jerk minimo.
     * T se alarga si hace falta para no pasar de VINI de pico. */
    function planArticular(pos, q0, q1, T, qAct, sg) {
      const plan = { tipo: "articular", sg, patas: [pos], qAct };
      if (!q0) return Object.assign(plan, { r: PARAM, pos, t: 0, sinLectura: true });
      if (!q1.every(Number.isFinite)) return Object.assign(plan, { r: PARAM, pos, t: 0 });
      for (let j = 0; j < 3; j++) if (q1[j] < CAN_MIN[j] || q1[j] > CAN_MAX[j]) return Object.assign(plan, { r: LIM_C + j, pos, t: 0 });
      const a = recortarCan(q0), dq = Math.max(...a.map((v, j) => Math.abs(q1[j] - v)));
      plan.dur = Math.max(T || 0, 1.875 * dq / VINI, 0.5);
      plan.at = (t) => {
        const u = suave(Math.min(1, Math.max(0, t) / plan.dur)), q = [], pies = [];
        for (let i = 0; i < 6; i++) {
          const qi = i === pos ? a.map((v, j) => v + (q1[j] - v) * u) : null;
          q.push(qi);
          const ref = qi || qAct[i];
          pies.push(ref ? j0ACuerpo(i, directaPata(i, ref, sg)) : null);
        }
        return { r: OK, pos: -1, q, pies, apoyo: false };
      };
      plan.r = OK;
      return plan;
    }

    function recortarCan(q) { return q.map((v, j) => Math.max(CAN_MIN[j] + 0.005, Math.min(CAN_MAX[j] - 0.005, v))); }

    /* Recorre el plan a HZ: alcance, limites, choques entre vecinas, estabilidad (solo en la
     * del cuerpo, tras el tramo inicial) y velocidad articular. qAct: pose actual de las patas
     * (para la separacion de las que no se mueven). */
    function validar(plan) {
      const v = { r: plan.r, pos: plan.pos ?? -1, t: plan.t ?? 0, dur: plan.dur || 0, vmax: 0, sep: 1e9, margen: 1e9 };
      if (plan.r !== OK) return v;
      const n = Math.ceil(plan.dur * HZ);
      let ant = null;
      for (let k = 0; k <= n; k++) {
        const t = Math.min(k / HZ, plan.dur), e = plan.at(t);
        if (e.r !== OK) return Object.assign(v, { r: e.r, pos: e.pos, t });
        for (const [i, j] of pares) {
          if (!e.pies[i] || !e.pies[j]) continue;
          const d = separacion(e.pies, i, j);
          v.sep = Math.min(v.sep, d);
          if (d < SEP_MIN) return Object.assign(v, { r: CHOQUE, pos: i, t });
        }
        if (plan.tipo === "cuerpo" && e.apoyo) {
          const m = margen(ccw([0, 1, 2, 3, 4, 5]).map((i) => e.pies[i]).filter(Boolean));
          v.margen = Math.min(v.margen, m);
          if (m < 0) return Object.assign(v, { r: INEST, t });
        }
        /* Marcha: tras el tramo inicial, solo cuentan los pies apoyados (a la altura del suelo). */
        if (plan.estabilidad && t >= plan.tIni) {
          const apoyo = ccw(activas.filter((i) => e.pies[i] && e.pies[i][2] <= plan.zSuelo + 0.5));
          const m = apoyo.length >= 3 ? margen(apoyo.map((i) => e.pies[i])) : -1e9;
          v.margen = Math.min(v.margen, m);
          if (m < plan.margenMin) return Object.assign(v, { r: INEST, pos: -1, t });
        }
        if (ant) for (let i = 0; i < 6; i++) {
          if (!e.q[i] || !ant[i]) continue;
          for (let j = 0; j < 3; j++) {
            const w = Math.abs(e.q[i][j] - ant[i][j]) * HZ;
            v.vmax = Math.max(v.vmax, w);
            if (w > VMAX) return Object.assign(v, { r: VEL, pos: i, t });
          }
        }
        ant = e.q;
      }
      v.r = OK;
      return v;
    }

    const Cin = { L1, H1, DLAT, L2, L3, GAMMA, BX, BY, DIR, SIGNO_MOD, LIM_MIN, LIM_MAX, CAN_MIN, CAN_MAX, SIGNOS_DEF, HZ, VMAX, MOTIVO, GRADO,
      OK, INALC, CHOQUE, VEL, PARAM, VACIA,
      directa, inversa, directaPata, inversaPata, j0ACuerpo, cuerpoAJ0, puntosPata, separacion, margen, suave, pieCuerpo,
      planCuerpo, planPatas, planMarcha, planArticular, validar, recortarCan };
    return Cin;
  }
  const Cin = modelo();
  /* gemelo (opcional): window.GEMELO_ROBOT de fusion/exportar_robot.py; da el montaje real. */
  Cin.cuadrupedo = (geometria, crearCAD, gemelo) => modelo([0, 5, 2, 3, 1, 4], [0, 1, 2, 3],
    geometria ? { geometria, ...crearCAD(geometria) } : null,
    gemelo ? { x: [1, 2, 3, 4, 5, 6].map((id) => gemelo.patas[id].j0[0]), y: [1, 2, 3, 4, 5, 6].map((id) => gemelo.patas[id].j0[1]),
      dir: [1, 2, 3, 4, 5, 6].map((id) => gemelo.patas[id].dir) } : null);
  if (typeof module !== "undefined" && module.exports) module.exports = Cin;
  else raiz.Cin = Cin;
})(this);

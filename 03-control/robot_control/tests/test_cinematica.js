// node 03-control/robot_control/tests/test_cinematica.js
// Compara cinematica.js (la de robot_control.html) con robot.c y secuencia.c (traducidos a JS
// por los tests de prueba_can) y prueba las secuencias por pata.
const path = require("path");
const fs = require("node:fs");
const vm = require("node:vm");
const C = require("../cinematica.js");
const R = require(path.join(__dirname, "../../prueba_can/tests/test_robot.js")).cargar();
const S = require(path.join(__dirname, "../../prueba_can/tests/test_secuencia.js")).cargar();
let fallas = 0;
const ok = (c, t) => { console.log((c ? "PASA  " : "FALLA ") + t); if (!c) fallas++; };
const rnd = (a, b) => a + (b - a) * Math.random();
const SG = C.SIGNOS_DEF;

// 1. Directa, inversa y por pata = robot.c
{
  let e = 0, er = 0;
  for (let k = 0; k < 20000; k++) {
    const q = [rnd(-0.5, 0.6), rnd(-1, 1), rnd(-0.34, 0.7)], a = C.directa(q), b = [0, 0, 0];
    R.robot_directa(q, b); e = Math.max(e, ...a.map((v, i) => Math.abs(v - b[i])));
    const p = [rnd(60, 220), rnd(-80, 80), rnd(-150, 80)], pos = k % 6, qc = [0, 0, 0];
    const rc = R.robot_inversa_pata(pos, p, qc), rj = C.inversaPata(pos, p, SG);
    if (rc !== rj.r) er++;
    else if (rc === 0) e = Math.max(e, ...rj.q.map((v, i) => Math.abs(v - qc[i])));
  }
  ok(e < 1e-9 && er === 0, `directa e inversa por pata = robot.c (20000 casos, ${er} motivos distintos, error ${e.toExponential(1)})`);
}

// 2. Secuencia del cuerpo = secuencia.c (demo, partiendo colgando)
{
  const s = { n: 0, k: Array.from({ length: 24 }, () => ({})), radio: 182, t_ini: 0, q_ini: [], q_k0: [], recorte: 0 };
  S.sec_demo(s, 75);
  const poses = s.k.slice(0, s.n).map((p) => ({ t: p.t, x: p.x, y: p.y, alt: p.alt, roll: p.roll / C.GRADO, pitch: p.pitch / C.GRADO, yaw: p.yaw / C.GRADO }));
  const q0 = []; for (let i = 0; i < 6; i++) q0.push(0, 1.0098, 0);
  S.sec_preparar(s, q0, 0b111111);
  const vc = {}; S.sec_validar(s, vc);
  const plan = C.planCuerpo(poses, 182, [0, 1, 2, 3, 4, 5].map(() => [0, 1.0098, 0]), SG), vj = C.validar(plan);
  ok(Math.abs(plan.tIni - s.t_ini) < 1e-6 && Math.abs(vj.dur - vc.dur) < 1e-6, `demo: misma duracion (${vj.dur.toFixed(2)} s, tramo inicial ${plan.tIni.toFixed(2)} s)`);
  let e = 0;
  for (let t = 0; t <= vj.dur; t += 0.037) {
    const qc = [], pc = []; S.sec_eval(s, t, qc, pc); const ej = plan.at(t);
    for (let i = 0; i < 6; i++) for (let j = 0; j < 3; j++) e = Math.max(e, Math.abs(ej.q[i][j] - qc[i * 3 + j]));
  }
  ok(e < 1e-9, `demo: mismos angulos que secuencia.c en toda la trayectoria (error ${e.toExponential(1)})`);
  ok(vj.r === vc.motivo && Math.abs(vj.vmax - vc.vmax) < 1e-9 && Math.abs(vj.sep - vc.sep) < 1e-6, `demo: misma validacion (${C.MOTIVO[vj.r]}, vmax ${vj.vmax.toFixed(3)} rad/s, separacion ${vj.sep.toFixed(0)} mm)`);
  const malo = C.validar(C.planCuerpo([{ t: 2, x: 0, y: 0, alt: 75, roll: 0, pitch: 0, yaw: 0 }, { t: 3, x: 0, y: 15, alt: 75, roll: 0, pitch: 0, yaw: 0 }], 182, Array(6).fill(null), SG));
  ok(malo.r !== C.OK, `15 mm de lado: rechazada (${C.MOTIVO[malo.r]})`);
}

// 3. Secuencia por pata
{
  const qAct = [0, 1, 2, 3, 4, 5].map(() => [0, 0.9, 0]);
  const pN = [182, 0, -75];                                   // pie de la postura normal, marco de la pata
  const lin = [{ pata: 1, t: 3, p: pN, marco: "P" }, { pata: 1, t: 4, p: [182, 20, -60], marco: "P" }, { pata: 1, t: 4, p: pN, marco: "P" },
    { pata: 3, t: 3, p: pN, marco: "P" }];
  const plan = C.planPatas(lin, qAct, SG), v = C.validar(plan);
  ok(plan.r === C.OK && v.r === C.OK && plan.patas.join() === "0,2", `por pata: valida, se mueven las patas 1 y 3 (dura ${v.dur.toFixed(1)} s, vmax ${v.vmax.toFixed(2)} rad/s)`);
  const e0 = plan.at(0);
  ok(e0.q[0].every((x, j) => Math.abs(x - qAct[0][j]) < 1e-12) && e0.q[1] === null, "empieza en la pose actual; las patas sin puntos no reciben ordenes");
  const t1 = plan.tramos[0][0].t, t2 = t1 + 4, e1 = plan.at(t1), e2 = plan.at(t2);
  const pie = (e, i) => C.cuerpoAJ0(i, e.pies[i]);
  const d1 = Math.hypot(...pie(e1, 0).map((x, k) => x - pN[k])), d2 = Math.hypot(...pie(e2, 0).map((x, k) => x - [182, 20, -60][k]));
  ok(d1 < 1e-6 && d2 < 1e-6, "pasa por cada punto (marco de la pata)");
  let recta = 0;
  for (let u = 0.1; u < 1; u += 0.1) {               // el tramo 1 -> 2 es una recta
    const p = pie(plan.at(t1 + 4 * u), 0), a = pN, b = [182, 20, -60], ab = b.map((x, k) => x - a[k]), ap = p.map((x, k) => x - a[k]);
    const cr = [ab[1] * ap[2] - ab[2] * ap[1], ab[2] * ap[0] - ab[0] * ap[2], ab[0] * ap[1] - ab[1] * ap[0]];
    recta = Math.max(recta, Math.hypot(...cr) / Math.hypot(...ab));
  }
  ok(recta < 1e-6, "entre dos puntos el pie va en linea recta");
  const pc = C.j0ACuerpo(0, [175, 10, -72]);
  const pl = C.planPatas([{ pata: 1, t: 3, p: pc, marco: "C" }], qAct, SG), ec = pl.at(pl.dur);
  ok(Math.hypot(...ec.pies[0].map((x, k) => x - pc[k])) < 1e-6, "un punto en el marco del cuerpo llega al mismo sitio");
  ok(C.validar(C.planPatas([{ pata: 2, t: 3, p: [300, 0, -50], marco: "P" }], qAct, SG)).r === C.INALC, "punto fuera de alcance: rechazado");
  ok(C.validar(C.planPatas([{ pata: 2, t: 3, p: pN, marco: "P" }, { pata: 2, t: 0.3, p: [120, 60, -40], marco: "P" }], qAct, SG)).r !== C.OK, "tramo demasiado rapido: rechazado");
  ok(C.planPatas([{ pata: 2, t: 3, p: pN, marco: "P" }], [null, null, null, null, null, null], SG).r === C.PARAM, "pata sin lectura de sus angulos: rechazada");
  const choque = C.validar(C.planPatas([{ pata: 1, t: 4, p: C.cuerpoAJ0(0, C.j0ACuerpo(1, [150, 0, -75])), marco: "P" }], qAct, SG));
  ok(choque.r !== C.OK, `pie de la pata 1 encima de la pata 2: rechazado (${C.MOTIVO[choque.r]})`);
}
// El dashboard de cuatro patas usa la misma punta del pie que el visor CAD.
{
  const web = path.join(__dirname, "../../dashboard_ik_pata1/web");
  const contexto = { window: {} };
  vm.runInNewContext(fs.readFileSync(path.join(web, "geometria_pata1.js"), "utf8"), contexto);
  const geometria = contexto.window.PATA1;
  const robot = C.cuadrupedo(geometria, require(path.join(web, "cinematica_cad.js")));
  const distancia = (a, b) => Math.hypot(...a.map((v, i) => v - b[i]));
  ok(distancia(robot.directa([0, 0, 0]), geometria.pf) < 1e-9, "CAD: el cero coincide con la punta del pie del gemelo");
  const punto = [216, 0, -24];
  ok([0, 1, 2, 3].every((i) => {
    const s = robot.inversaPata(i, punto, SG);
    return s.r === robot.OK && distancia(robot.directaPata(i, s.q, SG), punto) < 1e-3;
  }), "CAD: las cuatro patas resuelven el punto próximo a la postura estirada");
  const plan = robot.planPatas([{ pata: 1, t: 3, p: punto, marco: "P" }],
    [[0, 0, 0], null, null, null, null, null], SG);
  ok(robot.validar(plan).r === robot.OK, "CAD: Secuencias valida el punto de 216 mm");
  const dosTramos = robot.planPatas(
    [1, 2, 3, 4].map((pata) => ({ pata, t: 3, p: punto, marco: "P" }))
      .concat({ pata: 1, t: 3.1, p: [205, 0, -17], marco: "P" }),
    [[0, 0.2, -0.5], [0, 0, 0], [0, 0, 0], [0, 0, 0], null, null], SG);
  const validacion = robot.validar(dosTramos);
  ok(validacion.r === robot.OK && validacion.vmax < 0.35, "CAD: prepara una rama continua antes del tramo 216 → 205 mm");
  const fuera = robot.inversaPata(0, robot.directaPata(0, [0, 0, 2.1], SG), SG);   /* tibia 2,1 rad > 2,0 */
  ok(fuera.r !== robot.OK && fuera.q[2] > robot.CAN_MAX[2], "CAD: conserva el límite de tibia de la MOD_DRV");

  // Marcha estatica de 4 patas (la del boton "Simular marcha")
  const o = { base: [175, 0, -75], paso: 32, altura: 20, margen: 15, orden: [2, 0, 3, 1], ciclos: 2, tCambio: 4, tVuelo: 6, tIni: 4 };   /* valores por defecto de la pagina (29-nov) */
  const qb = [0, 1, 2, 3].map((i) => robot.inversaPata(i, o.base, SG).q).concat([null, null]);
  const marcha = robot.planMarcha(o, qb, SG), vMar = robot.validar(marcha);
  ok(vMar.r === robot.OK && vMar.margen >= o.margen - 1e-6 && vMar.vmax < 0.8, `marcha: valida, ${vMar.dur.toFixed(1)} s, margen min ${vMar.margen.toFixed(1)} mm, ${vMar.vmax.toFixed(2)} rad/s, avanza ${marcha.avance} mm`);
  // en cada instante: pies apoyados fijos en el suelo (solo se mueve el cuerpo) y como maximo una pata en el aire
  let enAire = 0, desliz = 0, ant = null, cuerpoAnt = null;
  for (let t = marcha.tIni; t <= vMar.dur; t += 0.02) {
    const e = marcha.at(t), aire = [0, 1, 2, 3].filter((i) => e.pies[i][2] > o.base[2] + 0.5);
    enAire = Math.max(enAire, aire.length);
    if (ant) {   // dos pies apoyados en ambos instantes: su separacion no cambia (no patinan entre si)
      const ap = [0, 1, 2, 3].filter((i) => !aire.includes(i) && !ant.aire.includes(i));
      for (let a = 0; a < ap.length; a++) for (let b = a + 1; b < ap.length; b++)
        desliz = Math.max(desliz, Math.abs(Math.hypot(e.pies[ap[a]][0] - e.pies[ap[b]][0], e.pies[ap[a]][1] - e.pies[ap[b]][1]) -
          Math.hypot(ant.pies[ap[a]][0] - ant.pies[ap[b]][0], ant.pies[ap[a]][1] - ant.pies[ap[b]][1])));
    }
    ant = { pies: e.pies.map((p) => p && p.slice()), aire };
  }
  ok(enAire === 1 && desliz < 1e-6, `marcha: nunca mas de una pata en el aire y los pies apoyados no se deslizan en planta (${desliz.toExponential(1)} mm)`);
  // Sin desplazar el cuerpo (margen 0) el centro queda en el borde del triangulo: con un minimo de 4 mm, inestable
  const o2 = { base: [180, 0, -85], paso: 6, altura: 6, margen: 0, orden: [2, 0, 3, 1], ciclos: 1, tCambio: 2.5, tVuelo: 4, tIni: 3 };
  const plano = robot.planMarcha(o2, [0, 1, 2, 3].map((i) => robot.inversaPata(i, o2.base, SG).q).concat([null, null]), SG);
  plano.margenMin = 4;
  const vPlano = robot.validar(plano);
  ok(vPlano.r === 5 && vPlano.margen < 1, `marcha sin desplazar el cuerpo: rechazada por inestable (margen ${vPlano.margen.toFixed(2)} mm)`);
}
console.log(fallas ? `\n${fallas} FALLAS` : "\nTODO PASA");
process.exit(fallas ? 1 : 0);

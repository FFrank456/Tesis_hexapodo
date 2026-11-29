// Prueba comun/secuencia.c en la PC: node tests/test_secuencia.js
// Igual que test_robot.js: traduce el C (sencillo a proposito) a JavaScript y ejecuta la
// misma logica en doble precision. robot.c se carga con el traductor de test_robot.js.
const fs = require("fs"), path = require("path");
const R = require("./test_robot.js").cargar();

function cargar() {
  const leer = (f) => fs.readFileSync(path.join(__dirname, "../comun/" + f), "utf8").replace(/\/\*[\s\S]*?\*\//g, "");
  const sinF = (t) => t.replace(/(\d\.\d*|\be[-+]?\d+)f\b/g, "$1").replace(/\b(\d+e[-+]?\d+)f\b/g, "$1");
  // constantes de secuencia.h
  let h = "";
  for (const [, n, v] of leer("secuencia.h").matchAll(/#define (\w+) ([^\s]+)/g)) h += `const ${n} = ${sinF(v)};`;
  const en = leer("secuencia.h").match(/enum \{ SEC_VELOCIDAD = ROBOT_CHOQUE \+ 1, SEC_VACIA \};/);
  if (!en) throw new Error("cambio el enum de secuencia.h: actualiza el test");
  h += "const SEC_VELOCIDAD = ROBOT_CHOQUE + 1, SEC_VACIA = ROBOT_CHOQUE + 2;";
  let s = leer("secuencia.c").replace(/#include.*/g, "");
  s = s.replace(/#define (\w+) (.+)/g, "const $1 = $2;");
  s = sinF(s);
  s = s.replace(/\b(sin|cos|sqrt|floor|ceil)f\(/g, "Math.$1(").replace(/\bfabsf\(/g, "Math.abs(");
  s = s.replace(/^(?:static )?(?:void|int|float) (sec_\w+)\(([^)]*)\)\s*\{/gm, (_, n, a) =>
    `function ${n}(${a.split(",").map((x) => x.trim().replace(/\[[^\]]*\]/g, "").split(/[\s*]+/).pop()).join(", ")}) {`);
  s = s.replace(/static const float (\w+)\[\d\] = \{([^}]*)\};/g, "const $1 = [$2];");
  s = s.replace(/static robot_pata_t (\w+)\[6\];/g, "const $1 = patas();");
  s = s.replace(/\bsec_pose_t (\w+);/g, "const $1 = {};");
  s = s.replace(/\b(?:float|int) (\w+)\[\d+\];/g, "const $1 = [];");
  s = s.replace(/\((?:float|int)\)/g, "").replace(/\b(?:float|int) (\w+)( =|;)/g, "let $1$2");
  s = s.replace(/->/g, ".").replace(/(?<![&\w)\]])&(?=[a-z_])/g, "");
  const cab = "const ROBOT_OK=0, ROBOT_INALCANZABLE=1, ROBOT_LIM_COXA=2, ROBOT_LIM_FEMUR=3, ROBOT_LIM_TIBIA=4, ROBOT_INESTABLE=5, ROBOT_CONFIG=6, ROBOT_CHOQUE=7, ROBOT_SEP_MIN=25;" +
    "const {robot_directa, robot_inversa, robot_directa_pata, robot_inversa_pata, robot_j0_a_cuerpo, robot_cuerpo_a_j0, robot_separacion, robot_margen, patas} = R;";
  return new Function("R", cab + h + s + ";return {sec_suave,sec_agregar,sec_demo,sec_duracion,sec_pose,sec_pie,sec_preparar,sec_eval,sec_validar,SEC_HZ,SEC_VMAX,SEC_VELOCIDAD,SEC_VACIA};")(R);
}
module.exports = { cargar };
if (require.main !== module) return;

const S = cargar();
let fallas = 0;
const ok = (c, t) => { console.log((c ? "PASA  " : "FALLA ") + t); if (!c) fallas++; };
const nueva = (radio = 182) => ({ n: 0, k: Array.from({ length: 24 }, () => ({})), radio, t_ini: 0, q_ini: [], q_k0: [], recorte: 0 });
const val = (s) => { const v = {}; S.sec_validar(s, v); return v; };
const nombres = ["OK", "inalcanzable", "limite coxa", "limite femur", "limite tibia", "inestable", "parametros", "choque", "velocidad", "vacia"];

// 1. Perfil de jerk minimo
{
  const d = (u, h = 1e-5) => (S.sec_suave(u + h) - S.sec_suave(u - h)) / (2 * h);
  const dd = (u, h = 5e-5) => (S.sec_suave(u + h) - 2 * S.sec_suave(u) + S.sec_suave(u - h)) / (h * h);
  ok(S.sec_suave(0) === 0 && S.sec_suave(1) === 1 && Math.abs(S.sec_suave(.5) - .5) < 1e-12, "jerk minimo: 0 -> 0, 1/2 -> 1/2, 1 -> 1");
  ok(Math.abs(d(1e-4)) < 1e-6 && Math.abs(d(1 - 1e-4)) < 1e-6 && Math.abs(dd(1e-4)) < 1e-2 && Math.abs(dd(1 - 1e-4)) < 1e-2, "jerk minimo: velocidad y aceleracion nulas en los extremos");
  ok(Math.abs(d(.5) - 1.875) < 1e-6, "jerk minimo: pico de velocidad 1.875 x promedio");
}

// 2. Demostracion desde la postura de robot.c (radio 182, altura 75), partiendo de la primera pose
const demo = nueva(); S.sec_demo(demo, 75);
const qcero = Array(18).fill(0);
ok(S.sec_preparar(demo, qcero, 0) === 0, `demo: ${demo.n} poses, la primera es alcanzable`);
const v = val(demo);
ok(v.motivo === 0, `demo valida: ${v.dur.toFixed(1)} s, velocidad max ${v.vmax.toFixed(3)} rad/s, separacion min ${v.sep.toFixed(0)} mm, margen min ${v.margen.toFixed(0)} mm` + (v.motivo ? ` -> ${nombres[v.motivo]} en pata ${v.pos + 1}, t=${v.t.toFixed(2)}` : ""));

// 3. Continuidad: a 1 kHz, sin saltos de angulo ni de velocidad
{
  const q = [], p = [], dt = 1e-3; let salto = 0, dv = 0, qa = null, va = null;
  for (let t = 0; t <= v.dur; t += dt) {
    S.sec_eval(demo, t, q, p);
    if (qa) {
      const w = q.map((x, i) => (x - qa[i]) / dt);
      salto = Math.max(salto, ...q.map((x, i) => Math.abs(x - qa[i])));
      if (va) dv = Math.max(dv, ...w.map((x, i) => Math.abs(x - va[i])));
      va = w;
    }
    qa = q.slice();
  }
  ok(salto < 2e-3, `trayectoria continua: salto max ${salto.toExponential(1)} rad en 1 ms`);
  ok(dv < 0.01, `velocidad continua: cambio max ${dv.toExponential(1)} rad/s en 1 ms (sin tirones)`);
}

// 4. Los pies quedan fijos en el suelo y el cuerpo pasa por cada pose clave
{
  const q = [], p = []; let e = 0, ek = 0;
  const mundo = (b, pc) => {   // R pc + T
    const [cr, sr, cp, sp, cy, sy] = [Math.cos(b.roll), Math.sin(b.roll), Math.cos(b.pitch), Math.sin(b.pitch), Math.cos(b.yaw), Math.sin(b.yaw)];
    const M = [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr], [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr], [-sp, cp * sr, cp * cr]];
    return M.map((r, i) => r[0] * pc[0] + r[1] * pc[1] + r[2] * pc[2] + [b.x, b.y, b.alt][i]);
  };
  for (let t = demo.t_ini; t <= v.dur; t += 0.01) {
    S.sec_eval(demo, t, q, p); const b = {}; S.sec_pose(demo, t, b);
    for (let i = 0; i < 6; i++) {
      const f = [0, 0, 0]; R.robot_j0_a_cuerpo(i, [182, 0, 0], f);
      const w = mundo(b, p.slice(i * 3, i * 3 + 3)); e = Math.max(e, Math.hypot(w[0] - f[0], w[1] - f[1], w[2]));
      const fk = [0, 0, 0], pc = [0, 0, 0]; R.robot_directa_pata(i, q.slice(i * 3, i * 3 + 3), fk); R.robot_j0_a_cuerpo(i, fk, pc);
      e = Math.max(e, Math.hypot(...pc.map((x, k) => x - p[i * 3 + k])));
    }
  }
  let t = demo.t_ini;
  for (let j = 1; j < demo.n; j++) { t += demo.k[j].t; const b = {}; S.sec_pose(demo, t, b); ek = Math.max(ek, Math.abs(b.alt - demo.k[j].alt), Math.abs(b.x - demo.k[j].x), Math.abs(b.yaw - demo.k[j].yaw)); }
  ok(e < 1e-6, `pies fijos en el suelo y directa = inversa (error max ${e.toExponential(1)} mm)`);
  ok(ek < 1e-9, "el cuerpo pasa exactamente por cada pose clave");
}

// 5. Tramo inicial desde la pose real: femur en +1.82, fuera del rango CAN (+-1.8 desde el 29-nov)
{
  const s = nueva(); S.sec_demo(s, 75);
  const q0 = []; for (let i = 0; i < 6; i++) q0.push(0, 1.82, 0);
  ok(S.sec_preparar(s, q0, 0b111111) === 0, "partida con las patas colgando: preparada");
  ok(Math.abs(s.recorte - 0.025) < 1e-3 && Math.abs(s.q_ini[1] - 1.795) < 1e-6, `femur recortado al rango del CAN: ${s.q_ini[1].toFixed(3)} rad (recorte ${s.recorte.toFixed(4)})`);
  const q = [], p = []; S.sec_eval(s, 0, q, p); const a = q.slice(); S.sec_eval(s, s.t_ini, q, p);
  ok(a.every((x, i) => Math.abs(x - s.q_ini[i]) < 1e-12) && q.every((x, i) => Math.abs(x - s.q_k0[i]) < 1e-9), `tramo inicial de ${s.t_ini.toFixed(1)} s: empieza en la pose actual y termina en la primera pose`);
  const w = val(s);
  ok(w.motivo === 0, `demo desde colgando: valida, ${w.dur.toFixed(1)} s, velocidad max ${w.vmax.toFixed(3)} rad/s` + (w.motivo ? ` -> ${nombres[w.motivo]} pata ${w.pos + 1} t=${w.t.toFixed(2)}` : ""));
  const solo = nueva(); S.sec_demo(solo, 75); const q1 = q0.slice(); q1[3 * 3 + 1] = 0.3;
  S.sec_preparar(solo, q1, 0b001000);
  ok(solo.q_ini[1] === solo.q_k0[1] && Math.abs(solo.q_ini[10] - 0.3) < 1e-12, "solo cuenta la pose real de las patas conocidas (las demas parten de la primera pose)");
}

// 6. Signos: alabeo + baja el lado 4-5-6, cabeceo + baja el frente, giro + antihorario
{
  const s = nueva(); s.n = 0; S.sec_agregar(s, 2, 0, 0, 75, 0, 0, 0); S.sec_preparar(s, qcero, 0);
  const pie = (b, i) => { const p = [0, 0, 0]; S.sec_pie(s, Object.assign({ x: 0, y: 0, alt: 75, roll: 0, pitch: 0, yaw: 0 }, b), i, p); return p; };
  const g = 0.1;
  ok(pie({ roll: g }, 4)[2] > pie({ roll: g }, 1)[2], "alabeo +: el lado 4-5-6 queda mas cerca del suelo");
  ok(pie({ pitch: g }, 0)[2] > pie({ pitch: g }, 2)[2], "cabeceo +: el frente queda mas cerca del suelo");
  const p0 = pie({}, 0), p1 = pie({ yaw: g }, 0);
  ok(Math.atan2(p1[1], p1[0]) < Math.atan2(p0[1], p0[0]), "giro + (antihorario): los pies se ven girar en sentido horario desde el cuerpo");
  const pa = pie({ alt: 85 }, 0);
  ok(Math.abs(pa[2] + 85) < 1e-9, "subir el cuerpo baja el pie en el marco del cuerpo");
}

// 7. Rechazos
const prueba = (poses, motivo, txt) => {
  const s = nueva(); s.n = 0; for (const k of poses) S.sec_agregar(s, ...k);
  const r = S.sec_preparar(s, qcero, 0); const w = r === 0 ? val(s) : { motivo: r, pos: -1, t: 0 };
  ok(w.motivo === motivo, `${txt}: ${nombres[w.motivo]}` + (w.pos >= 0 ? ` (pata ${w.pos + 1}, t=${w.t.toFixed(2)} s)` : ""));
};
prueba([], S.SEC_VACIA, "secuencia vacia");
prueba([[2, 0, 0, 75, 0, 0, 0], [2, 0, 0, 200, 0, 0, 0]], 6, "altura de 200 mm");
prueba([[2, 0, 0, 75, 0, 0, 0], [2, 0, 0, 75, 25, 0, 0]], 6, "alabeo de 25 grados");
prueba([[2, 0, 0, 75, 0, 0, 0], [0.1, 0, 0, 75, 0, 0, 0]], 6, "tramo de 0.1 s");
prueba([[2, 0, 0, 75, 0, 0, 0], [2, 0, 0, NaN, 0, 0, 0]], 6, "altura NaN");
prueba([[2, 0, 0, 75, 0, 0, 0], [0.3, 0, 0, 45, 0, 0, 15]], S.SEC_VELOCIDAD, "bajar 30 mm y girar 15 grados en 0.3 s");
{ const s = nueva(); S.sec_agregar(s, 2, 0, 0, 75, 0, 0, 0); S.sec_agregar(s, 3, 0, 0, 140, 0, 0, 0); S.sec_preparar(s, qcero, 0); const w = val(s);
  ok([1, 3, 4, S.SEC_VELOCIDAD].includes(w.motivo), `altura de 140 mm (fuera de alcance): ${nombres[w.motivo]} en t=${w.t.toFixed(2)} s (cerca de la pierna estirada la velocidad se dispara antes)`); }
{ const s = nueva(); S.sec_agregar(s, 2, 0, 0, 75, 0, 0, 0); S.sec_agregar(s, 3, 0, 15, 75, 0, 0, 0); S.sec_preparar(s, qcero, 0);
  ok(val(s).motivo !== 0, "15 mm de lado: rechazado (la pata media se estira de mas)"); }
{ let m = 0; for (let y = 1; y <= 30; y++) { const s = nueva(); S.sec_agregar(s, 2, 0, 0, 75, 0, 0, 0); S.sec_agregar(s, 3, 0, y, 75, 0, 0, 0); S.sec_agregar(s, 3, 0, -y, 75, 0, 0, 0); if (S.sec_preparar(s, qcero, 0) === 0 && val(s).motivo === 0) m = y; }
  let mx = 0; for (let x = 1; x <= 40; x++) { const s = nueva(); S.sec_agregar(s, 2, 0, 0, 75, 0, 0, 0); S.sec_agregar(s, 3, x, 0, 75, 0, 0, 0); S.sec_agregar(s, 3, -x, 0, 75, 0, 0, 0); if (S.sec_preparar(s, qcero, 0) === 0 && val(s).motivo === 0) mx = x; }
  console.log(`INFO  a altura 75: adelante/atras +-${mx} mm, de lado +-${m} mm`); }
{ let best = 0; for (let a = 20; a <= 160; a += 1) { const s = nueva(); S.sec_agregar(s, 2, 0, 0, 75, 0, 0, 0); S.sec_agregar(s, 4, 0, 0, a, 0, 0, 0); if (S.sec_preparar(s, qcero, 0) === 0 && val(s).motivo === 0) best = Math.max(best, a); }
  let low = 999; for (let a = 160; a >= 20; a -= 1) { const s = nueva(); S.sec_agregar(s, 2, 0, 0, 75, 0, 0, 0); S.sec_agregar(s, 4, 0, 0, a, 0, 0, 0); if (S.sec_preparar(s, qcero, 0) === 0 && val(s).motivo === 0) low = Math.min(low, a); }
  console.log(`INFO  con radio 182 mm la altura del cuerpo puede ir de ${low} a ${best} mm`); }
for (const ang of ["roll", "pitch", "yaw"]) { let m = 0; for (let g = 1; g <= 20; g++) { const s = nueva(); S.sec_agregar(s, 2, 0, 0, 75, 0, 0, 0); const a = [0, 0, 0]; a[["roll", "pitch", "yaw"].indexOf(ang)] = g; S.sec_agregar(s, 4, 0, 0, 75, ...a); S.sec_agregar(s, 4, 0, 0, 75, ...a.map((x) => -x)); if (S.sec_preparar(s, qcero, 0) === 0 && val(s).motivo === 0) m = g; }
  console.log(`INFO  ${ang} maximo a altura 75: +-${m} grados`); }
console.log(fallas ? `\n${fallas} FALLAS` : "\nTODO PASA");
process.exit(fallas ? 1 : 0);

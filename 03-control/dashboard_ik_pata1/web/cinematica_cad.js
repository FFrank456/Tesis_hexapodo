/* Cinemática de la geometría exportada de Fusion. Ángulos CAD en radianes. */
(function (raiz) {
  "use strict";
  function crear(G) {
    const sub = (a, b) => [a[0]-b[0], a[1]-b[1], a[2]-b[2]];
    const add = (a, b) => [a[0]+b[0], a[1]+b[1], a[2]+b[2]];
    const scl = (a, s) => [a[0]*s, a[1]*s, a[2]*s];
    const dot = (a, b) => a[0]*b[0] + a[1]*b[1] + a[2]*b[2];
    const norm = (a) => Math.hypot(a[0], a[1], a[2]);
    const wrap = (x) => { x = (x + Math.PI) % (2*Math.PI); if (x < 0) x += 2*Math.PI; return x - Math.PI; };
    function rotM(axis, ang) {           // matriz 3x3 (filas), Rodrigues
      const n = norm(axis), [x, y, z] = axis.map(v => v / n), c = Math.cos(ang), s = Math.sin(ang), C = 1 - c;
      return [[c + x*x*C, x*y*C - z*s, x*z*C + y*s], [y*x*C + z*s, c + y*y*C, y*z*C - x*s], [z*x*C - y*s, z*y*C + x*s, c + z*z*C]];
    }
    const mv = (R, v) => [dot(R[0], v), dot(R[1], v), dot(R[2], v)];
    const mm3 = (A, B) => A.map(r => [0, 1, 2].map(j => r[0]*B[0][j] + r[1]*B[1][j] + r[2]*B[2][j]));
    const C_ = sub(G.p1, G.p0), F_ = sub(G.p2, G.p1), T_ = sub(G.pf, G.p2);
    function frames(q) {
      const R0 = rotM(G.a0, q[0]), R01 = mm3(R0, rotM(G.a1, q[1])), R012 = mm3(R01, rotM(G.a2, q[2]));
      const J1 = add(G.p0, mv(R0, C_)), J2 = add(J1, mv(R01, F_)), P = add(J2, mv(R012, T_));
      return { R: [R0, R01, R012], pts: [G.p0, J1, J2, P] };
    }
    const points = (q) => frames(q).pts;
    /* El efector final (G.pf) es la punta del pie; el contacto con el suelo es el punto más bajo de la esfera. */
    const TC_ = sub(G.pc || G.pf, G.p2);
    const footCenter = (q) => { const fr = frames(q); return add(fr.pts[2], mv(fr.R[2], TC_)); };
    const contactZ = (q) => footCenter(q)[2] - (G.radio_pie || 0);
    const fk = (q) => points(q)[3];
    function ik(p, branch, coxa) {
      const v = sub(p, G.p0), h2 = v[0]*v[0] + v[1]*v[1];
      if (h2 < G.d_ax * G.d_ax) return null;
      const rho = coxa * Math.sqrt(h2 - G.d_ax * G.d_ax);
      const w = [G.d_ax * G.u[0] + rho * G.r0[0], G.d_ax * G.u[1] + rho * G.r0[1]];
      const q0 = wrap((Math.atan2(v[1], v[0]) - Math.atan2(w[1], w[0])) / G.s0);
      const X = rho - G.c_d[1], Y = v[2] - G.c_d[2];
      const D = (X*X + Y*Y - G.L1*G.L1 - G.L2*G.L2) / (2 * G.L1 * G.L2);
      if (Math.abs(D) > 1) return null;
      const phi = branch * Math.acos(D);
      const th1 = Math.atan2(Y, X) - Math.atan2(G.L2 * Math.sin(phi), G.L1 + G.L2 * Math.cos(phi));
      return [q0, wrap(th1 - G.alpha1), wrap(G.alpha2 - G.alpha1 - phi)];
    }
    return { sub, add, scl, norm, mv, frames, points, contactZ, fk, ik };
  }
  if (typeof module !== "undefined" && module.exports) module.exports = crear;
  else raiz.crearCinematicaCAD = crear;
})(this);

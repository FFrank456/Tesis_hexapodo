/*
 * Conexiones de robot_control.html con las patas. Las dos tienen la misma interfaz:
 *   armar(id), desarmar(id), cero(id, mask), irA(id, q), seguir(id, q, ms), paro(), cerrar(),
 *   enviar(texto) (consola), y avisan a la pagina con:
 *   cb.estado(id, {q, flags})   posicion (rad, encoder de esa pata) y flags (bit6 armada, bit3-5 nFAULT)
 *   cb.armada(id, si)           cb.log(texto, clase)          cb.cambio()  (algo de la conexion cambio)
 *
 * EnlaceUSB: un puerto por pata, 460800 baudios, firmware pata_MOD_DRV con LEG,... (28-nov).
 *   La pagina manda LEG,STATUS cada 100 ms (es tambien el latido: armada, la pata se suelta
 *   si pasan 0,5 s sin ordenes LEG).
 * EnlaceMaestra: la ESP32-S3 de prueba_can, 115200 baudios; ella reparte por CAN y manda el
 *   latido. Usa "s" (SEGUIR) y "q" (IR_A de las tres) del 28-nov, "pN a/d", "pN cero".
 */
(function (raiz) {
  "use strict";
  const MOTIVO_CAN = { 1: "formato", 2: "fuera de rango", 3: "nFAULT", 4: "no esta parada", 5: "ya armada o la mueve otro", 6: "el control no arranco o cambio el cero" };
  const enc = new TextEncoder();

  /* Puerto serie con lectura por lineas y escritura en orden. */
  class Puerto {
    constructor(port, baud, alLinea, alCerrar) { Object.assign(this, { port, baud, alLinea, alCerrar, abierto: false, cola: Promise.resolve() }); }
    async abrir() {
      await this.port.open({ baudRate: this.baud, bufferSize: 65536 });
      /* DTR/RTS sueltos: en la MOD_DRV mueven EN e IO0 (reinicio automatico). */
      try { await this.port.setSignals({ dataTerminalReady: false, requestToSend: false }); } catch (e) { /* algunos drivers no lo permiten */ }
      this.writer = this.port.writable.getWriter();
      this.abierto = true;
      this.leer();
    }
    escribir(linea) {
      if (!this.abierto) return this.cola;
      this.cola = this.cola.then(() => this.writer.write(enc.encode(linea + "\n"))).catch(() => {});
      return this.cola;
    }
    async leer() {
      const dec = new TextDecoder();
      let buf = "";
      while (this.abierto && this.port.readable) {
        this.reader = this.port.readable.getReader();
        try {
          for (;;) {
            const { value, done } = await this.reader.read();
            if (done) break;
            buf += dec.decode(value, { stream: true });
            const L = buf.split(/\r?\n/); buf = L.pop();
            for (const s of L) if (s.trim()) this.alLinea(s.trim());
          }
        } catch (e) { /* desconectado */ }
        finally { try { this.reader.releaseLock(); } catch (e) {} }
        if (this.abierto) break;
      }
      if (this.abierto) { this.abierto = false; this.alCerrar(); }
    }
    async cerrar() {
      this.abierto = false;
      try { if (this.reader) await this.reader.cancel(); } catch (e) {}
      try { if (this.writer) this.writer.releaseLock(); } catch (e) {}
      try { await this.port.close(); } catch (e) {}
    }
  }

  class EnlaceUSB {
    constructor(cb, telemetria = true) { this.cb = cb; this.tipo = "usb"; this.puertos = []; this.ultimoSeg = {}; this.telemetria = telemetria; this.timer = setInterval(() => this.latido(), 100); }
    async agregar() {
      const port = await navigator.serial.requestPort();
      if (this.puertos.some((p) => p.port === port)) { this.cb.log("Ese puerto ya esta conectado.", "l-warn"); return; }
      const ent = { id: null, proximaConsultaId: 0, n: 0 };
      ent.p = new Puerto(port, 460800, (s) => this.linea(ent, s), () => { this.cb.log(`Se perdio el USB de la pata ${ent.id || "?"}.`, "l-err"); this.quitar(ent); });
      ent.port = port;
      await ent.p.abrir();
      this.puertos.push(ent);
      this.consultarId(ent, performance.now());
      this.cb.cambio();
    }
    quitar(ent) { this.puertos = this.puertos.filter((x) => x !== ent); if (ent.id) this.cb.perdida(ent.id); this.cb.cambio(); }
    de(id) { return this.puertos.find((p) => p.id === id && !this.repetido(id)); }
    repetido(id) { return this.puertos.filter((p) => p.id === id).length > 1; }
    ids() { return this.puertos.map((p) => p.id).filter((x) => x); }
    linea(ent, s) {
      const f = s.split(",");
      if (f[0] === "ACK" && f[1] === "CAN" && f[2] === "ID") {
        if (ent.id) this.cb.perdida(ent.id);
        ent.id = null;
        this.consultarId(ent, performance.now());
        this.cb.cambio();
        return;
      }
      if (f[0] === "CAN" && f[1] === "ID" && f.length === 3 && /^[0-6]$/.test(f[2])) {
        const id = Number(f[2]);
        if (ent.id === id) return;
        if (ent.id) this.cb.perdida(ent.id);
        ent.id = id;
        if (id) {
          this.cb.log(`USB: detectada pata ${id}${this.repetido(id) ? " (ID repetido)" : ""}.`, this.repetido(id) ? "l-err" : "");
          ent.p.escribir("LEG,STATUS");
          if (this.telemetria) ent.p.escribir("TEL,MULTI");   /* motores a 100 Hz: gráficas de desempeño */
        } else {
          this.cb.log("USB: placa sin ID. Asigna su posición con CAN,ID,n (1–6).", "l-warn");
        }
        this.cb.cambio();
        return;
      }
      /* T,ms,sel + 11 campos por motor (pata_MOD_DRV multi_print_motor): modo, PWM %, corriente,
       * corriente de consigna, posicion, velocidad, velocidad de consigna, posicion de consigna,
       * estado del lazo de posicion, estado del sensado, flags. */
      if (f[0] === "T" && f.length >= 36) {
        if (ent.id && !this.repetido(ent.id) && this.cb.telem) {
          const m = [0, 1, 2].map((k) => { const b = 3 + 11 * k; return { modo: +f[b], pwm: +f[b + 1], i: +f[b + 2], iRef: +f[b + 3], pos: +f[b + 4], vel: +f[b + 5], velRef: +f[b + 6], posRef: +f[b + 7], estado: +f[b + 8], flags: +f[b + 10] }; });
          this.cb.telem(ent.id, { ms: +f[1], m });
        }
        return;
      }
      if (f[0] === "CFG" || f[0] === "MHEADER") return;
      /* pose de arranque (29-nov): guardada, aplicada o rechazada */
      if (f[0] === "ACK" && f[1] === "NVS" && f[2] === "POSE") { this.cb.log(`pata ${ent.id}: ${f[3] === "CLEAR" ? "pose de arranque borrada" : "pose de arranque guardada (" + f.slice(3).join(", ") + ")"}`, "l-ok"); this.cb.encoder && this.cb.encoder(ent.id, f[3] === "CLEAR" ? "pose borrada" : "pose guardada"); return; }
      if (f[0] === "ERR" && f[1] === "NVS") { this.cb.log(`pata ${ent.id}: no se pudo guardar la pose (${s})`, "l-err"); this.cb.encoder && this.cb.encoder(ent.id, "error al guardar"); return; }
      if (f[0] === "NVS" && f[1] === "POSE" && f[2] === "APPLIED") { this.cb.log(`pata ${ent.id}: encoders en la pose de arranque (${f.slice(3).join(", ")})`, "l-ok"); return; }
      if (f[0] === "LEG" && f[2] === "REPOSE") {
        const ok = f[1] === "ACK", t = ok ? "reiniciado a la pose de arranque" : f[3] === "nopose" ? "no hay pose de arranque guardada" : `rechazado: ${MOTIVO_CAN[f[3]] || f[3]}`;
        this.cb.log(`pata ${ent.id}: encoder ${t}`, ok ? "l-ok" : "l-err"); this.cb.encoder && this.cb.encoder(ent.id, t); return;
      }
      if (f[0] === "LEG" && f[1] === "ACK" && f[2] === "ZERO") { this.cb.log(`pata ${ent.id}: cero puesto`, "l-ok"); this.cb.ceroConfirmado?.(ent.id); this.cb.encoder && this.cb.encoder(ent.id, "cero puesto ✓"); return; }
      if (f[0] === "LEG" && f[1] === "REJ" && f[2] === "ZERO") { const t = `cero rechazado: ${MOTIVO_CAN[f[3]] || f[3]}`; this.cb.log(`pata ${ent.id}: ${t}`, "l-err"); this.cb.encoder && this.cb.encoder(ent.id, t); return; }
      if (f[0] !== "LEG") { if (/ERR|DISARMED/.test(s)) this.cb.log(`pata ${ent.id}: ${s}`, "l-err"); return; }
      if (f[1] === "ST" && f.length >= 7) {
        ent.n++;
        if (ent.id && !this.repetido(ent.id)) this.cb.estado(ent.id, { q: [+f[4], +f[5], +f[6]], flags: +f[3] });
        return;
      }
      if (f[1] === "ACK") { if (f[2] === "ARM") this.cb.armada(ent.id, true); if (f[2] === "DISARM") this.cb.armada(ent.id, false); if (f[2] === "ZERO") { this.cb.log(`pata ${ent.id}: cero puesto`, "l-ok"); this.cb.ceroConfirmado?.(ent.id); } return; }
      if (f[1] === "REJ") { this.cb.log(`pata ${ent.id}: ${f[2]} rechazado: ${f[3] === "disarmed" ? "no esta armada" : MOTIVO_CAN[f[3]] || f[3]}`, "l-err"); if (f[2] === "FOLLOW" || f[2] === "GOTO") this.cb.rechazo && this.cb.rechazo(ent.id); return; }
      if (f[1] === "DISARMED") { this.cb.armada(ent.id, false); this.cb.log(`pata ${ent.id}: se solto sola (${f[2]})`, "l-err"); }
    }
    consultarId(ent, ahora) {
      ent.proximaConsultaId = ahora + 500;
      ent.p.escribir("TEL,OFF");
      ent.p.escribir("CAN,ID");
    }
    latido() {
      const ahora = performance.now();
      for (const e of this.puertos) {
        if (e.id === null && ahora >= e.proximaConsultaId) this.consultarId(e, ahora);
        if (e.id && !(ahora - (this.ultimoSeg[e.id] || 0) < 60)) e.p.escribir("LEG,STATUS");
      }
    }
    armar(id) { const e = this.de(id); if (e) e.p.escribir("LEG,ARM"); else this.cb.log(`pata ${id}: no esta conectada por USB (o su ID esta repetido)`, "l-err"); }
    desarmar(id) { const e = this.de(id); if (e) e.p.escribir("LEG,DISARM"); }
    cero(id, mask) { const e = this.de(id); if (e) e.p.escribir(`LEG,ZERO,${mask}`); }
    /* 29-nov: encoders a la pose de arranque guardada (sin reiniciar la placa) y guardar la pose actual como tal */
    reiniciarEncoder(id) { const e = this.de(id); if (e) e.p.escribir("LEG,REPOSE"); }
    guardarPose(id) { const e = this.de(id); if (e) e.p.escribir("NVS,POSE"); }
    irA(id, q) { const e = this.de(id); if (e) e.p.escribir(`LEG,GOTO,7,${q.map((v) => v.toFixed(4)).join(",")}`); }
    seguir(id, q, ms) { const e = this.de(id); if (!e) return false; this.ultimoSeg[id] = performance.now(); e.p.escribir(`LEG,FOLLOW,${q.map((v) => v.toFixed(4)).join(",")},${ms}`); return true; }
    paro() { for (const e of this.puertos) e.p.escribir("STOP"); }
    enviar(t, id) { const lst = id ? this.puertos.filter((p) => p.id === id) : this.puertos; for (const e of lst) e.p.escribir(t); }
    async cerrar() { clearInterval(this.timer); this.paro(); await new Promise((r) => setTimeout(r, 100)); for (const e of this.puertos) await e.p.cerrar(); this.puertos = []; }
    descripcion() { return this.puertos.length ? this.puertos.map((p) => p.id ? `pata ${p.id}${this.repetido(p.id) ? " (repetida)" : ""}` : p.id === 0 ? "placa sin ID" : "esperando ID").join(", ") : "ninguna pata"; }
  }

  class EnlaceMaestra {
    constructor(cb) { this.cb = cb; this.tipo = "maestra"; this.bus = "?"; this.vistas = new Set(); this.escaneo = new Map(); }
    async conectar() {
      const port = await navigator.serial.requestPort();
      this.p = new Puerto(port, 115200, (s) => this.linea(s), () => { this.cb.log("Se perdio la conexion con la maestra.", "l-err"); this.p = null; this.cb.cambio(); });
      await this.p.abrir();
      await new Promise((r) => setTimeout(r, 300));
      for (const c of ["eco 0", "v 1", "n", "escanear"]) { await this.p.escribir(c); await new Promise((r) => setTimeout(r, 60)); }
      this.cb.cambio();
    }
    linea(s) {
      const f = s.split(",");
      if (f[0] === "EST" && f.length >= 7) {
        const id = +f[2];
        if (this.escaneo.get(id)?.estado !== "DUPLICADA") {
          this.vistas.add(id);
          this.cb.estado(id, { q: [f[3], f[4], f[5]].map((v) => v / 1000), flags: +f[6] });
        }
        return;
      }
      if (f[0] === "ARMADA") { const m = s.match(/pata=(\d)/); if (m) this.cb.armada(+m[1], true); }
      if (f[0] === "DESARMAR" || (f[0] === "AVISO" && /desarm|no responde/.test(s))) { const m = s.match(/pata[= ](\d)/); if (m) this.cb.armada(+m[1], false); }
      if (f[0] === "MODO") { this.bus = f[1]; this.cb.cambio(); }
      const cero = s.match(/^CERO,pata=([1-6]) -> ACEPTADO:/);
      if (cero) this.cb.ceroConfirmado?.(+cero[1]);
      if (f[0] === "SCAN" && /^[1-6]$/.test(f[1])) {
        const id = +f[1];
        this.escaneo.set(id, { estado: f[2], detalle: f[3] });
        if (f[2] === "OK") this.vistas.add(id);
        else { this.vistas.delete(id); this.cb.perdida(id); }
        this.cb.cambio();
      }
      if (f[0] === "SG" && f[1] === "ERR") { this.cb.log(`pata ${f[2]}: punto rechazado (${f.slice(3).join(" ")})`, "l-err"); this.cb.rechazo && this.cb.rechazo(+f[2]); return; }
      if (/^AVISO,(?:orden|comando) 's' desconocid[oa]/.test(s)) {
        this.cb.log(s, "l-err");
        this.cb.rechazo?.(0, "la maestra no reconoce SEGUIR (s); revisa su firmware");
        return;
      }
      if (s.includes("=== PRUEBA CAN")) { this.cb.log("La maestra se reinicio: vuelvo a configurarla.", "l-warn"); setTimeout(() => { for (const c of ["eco 0", "v 1", "n", "escanear"]) this.p && this.p.escribir(c); }, 500); }
      if (/^(STREAM|ECO|SIMP|SIM,|ROB|SIGNOS|SEC)/.test(s)) return;
      this.cb.log(s, /^(FALLA|ERROR)/.test(s) || s.includes("RECHAZADA") ? "l-err" : s.startsWith("AVISO") ? "l-warn" : "");
    }
    ok() { return this.p && this.p.abierto; }
    armar(id) { this.ok() && this.p.escribir(`p${id} a`); }
    desarmar(id) { this.ok() && this.p.escribir(`p${id} d`); }
    cero(id, mask) { this.ok() && this.p.escribir(mask === 7 ? `p${id} cero todo` : `p${id} cero ${["c", "f", "t"][Math.log2(mask)]}`); }
    irA(id, q) { this.ok() && this.p.escribir(`q ${id} ${q.map((v) => v.toFixed(4)).join(" ")}`); }
    seguir(id, q, ms) { if (!this.ok()) return false; this.p.escribir(`s ${id} ${q.map((v) => v.toFixed(4)).join(" ")} ${ms}`); return true; }
    paro() { this.ok() && this.p.escribir("k"); }
    enviar(t) { this.ok() && this.p.escribir(t); }
    ids() { return [...this.vistas].sort(); }
    async cerrar() { if (this.ok()) { await this.p.escribir("eco 1"); await this.p.escribir("v 0"); await this.p.cerrar(); } this.p = null; }
    descripcion() { return this.ok() ? `maestra, bus ${this.bus}` : "maestra desconectada"; }
  }

  raiz.EnlaceUSB = EnlaceUSB;
  raiz.EnlaceMaestra = EnlaceMaestra;
})(this);

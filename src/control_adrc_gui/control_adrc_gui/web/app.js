// Interfaz web del control del brazo (5 pestañas: Inicio, Gráficas,
// Ganancias, Límites, Configuración).
// Recibe el estado por Server-Sent Events (/api/stream) y manda comandos
// con POST /api/comando. No usa librerías externas (funciona sin internet).
'use strict';

const $ = (id) => document.getElementById(id);
const $$ = (sel) => [...document.querySelectorAll(sel)];
const RAD = Math.PI / 180;
// Quita ceros finales sólo de la parte decimal: 50 -> '50', 6.540 -> '6.54'.
function numTexto(x, dec) {
  const t = Number(x).toFixed(dec);
  return t.includes('.') ? t.replace(/0+$/, '').replace(/\.$/, '') : t;
}
const S = {
  estado: null, clave: '', pausa: false, pausaG: false, hist: {}, sucias: new Set(),
  config: null, version: -1, vista: 'inicio', analisis: {}, foco: null,
};
const MAX_PUNTOS = 2400;            // 20 Hz -> 120 s

// ------------------------------------------------------------ utilidades
function toast(msg, error = false) {
  const t = $('toast');
  t.textContent = msg;
  t.className = 'toast visible' + (error ? ' error' : '');
  clearTimeout(toast._t);
  toast._t = setTimeout(() => { t.className = 'toast'; }, error ? 6000 : 3000);
}
async function energizar(n) {
  const b = $(`en-${n}`); const on = !(b && b.dataset.on);
  await comando('energizar', { datos: { [n]: on } });
}
async function comando(accion, datos = {}, silencio = false) {
  try {
    const r = await fetch('/api/comando', {
      method: 'POST', headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(Object.assign({ accion }, datos)),
    });
    const j = await r.json();
    if (j.mensaje && !silencio) toast(j.mensaje, !j.ok);
    return j;
  } catch (e) {
    if (!silencio) toast('Sin conexión con la interfaz: ' + e, true);
    return { ok: false };
  }
}
const fmt = (v, d = 2) => {
  if (v === null || v === undefined || Number.isNaN(v)) return '—';
  const t = Number(v).toFixed(d);
  return /^-0\.?0*$/.test(t) ? t.slice(1) : t;          // sin "-0.00"
};
// Con 3 cifras significativas (para el ISE, que va de 1e-5 a 1e3).
const sig = (v) => (v === null || v === undefined || Number.isNaN(v)) ? '—' : Number(v).toPrecision(3);
function css(nombre) { return getComputedStyle(document.documentElement).getPropertyValue(nombre).trim(); }
function el(tag, attrs = {}, hijos = []) {
  const e = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs)) {
    if (k === 'class') e.className = v; else if (k === 'text') e.textContent = v;
    else if (k === 'html') e.innerHTML = v;
    else e.setAttribute(k, v);
  }
  for (const h of hijos) e.appendChild(typeof h === 'string' ? document.createTextNode(h) : h);
  return e;
}
function numInput(id, valor, paso = 0.01, extra = {}) {
  const i = el('input', Object.assign({ type: 'number', step: String(paso), id }, extra));
  if (valor !== null && valor !== undefined) i.value = numTexto(valor, 4);
  i.addEventListener('input', () => S.sucias.add(id));
  return i;
}
function fijarSiLibre(id, valor, dec = 4) {
  const i = $(id);
  if (!i || S.sucias.has(id) || document.activeElement === i) return;
  if (valor === null || valor === undefined || Number.isNaN(valor)) { i.value = ''; return; }
  i.value = numTexto(valor, dec);
}
function marcarLimpio(prefijos) {
  for (const id of [...S.sucias]) if (prefijos.some((p) => id.startsWith(p))) S.sucias.delete(id);
}
function boton(texto, clase, fn, titulo) {
  const b = el('button', { class: 'btn ' + clase, text: texto });
  if (titulo) b.title = titulo;
  b.onclick = fn;
  return b;
}
function interruptor(id, texto, fn) {
  const i = el('input', { type: 'checkbox', id });
  i.onchange = (ev) => fn(ev.target.checked, ev);
  return el('label', { class: 'interruptor' }, [i, el('span', { class: 'pista' }), texto ? el('span', { text: texto }) : '']);
}
function guardarLocal(k, v) { try { localStorage.setItem(k, JSON.stringify(v)); } catch (e) { /* sin almacenamiento */ } }
function leerLocal(k, defecto) {
  try { const v = localStorage.getItem(k); return v === null ? defecto : JSON.parse(v); } catch (e) { return defecto; }
}
const finito = (x) => x !== null && x !== undefined && Number.isFinite(x);
function unidadMando(m) { return m === 'corriente_con_modelo' ? 'A' : m === 'torque_sin_modelo' ? 'N·m' : 'pos'; }

// ------------------------------------------------------------ pestañas
function fijarVista(v) {
  if (!$(`v-${v}`)) v = 'inicio';
  S.vista = v;
  guardarLocal('vista', v);
  for (const s of $$('.vista')) s.classList.toggle('activa', s.dataset.vista === v);
  for (const b of $$('#nav-vistas .pp')) {
    const on = b.dataset.vista === v; b.classList.toggle('activa', on); b.setAttribute('aria-selected', on);
  }
  if (location.hash !== '#' + v) history.replaceState(null, '', '#' + v);
  if ((v === 'limites' || v === 'configuracion' || v === 'ganancias') && S.estado) leerConfig();
  window.dispatchEvent(new Event('resize'));
}
function ajustarNav() {
  const h = document.querySelector('.barra').offsetHeight;
  document.querySelector('.pestanas-principales').style.top = `${h}px`;
}

// ------------------------------------------------------------ gráficas
// opciones: rango [a, b] (siempre visible; se amplía si los datos salen),
// lineas [{y, color}] horizontales, simetrico, desde0.
function dibujar(canvas, series, ventana, op = {}) {
  if (!canvas || !canvas.offsetParent) return;           // pestaña oculta
  const dpr = window.devicePixelRatio || 1;
  const w = canvas.clientWidth, h = canvas.clientHeight;
  if (canvas.width !== Math.round(w * dpr)) { canvas.width = Math.round(w * dpr); canvas.height = Math.round(h * dpr); }
  const c = canvas.getContext('2d');
  c.setTransform(dpr, 0, 0, dpr, 0, 0);
  c.clearRect(0, 0, w, h);
  let izq = 46; const der = 8, arr = 8, aba = 18;
  let tmax = -Infinity, ymin = Infinity, ymax = -Infinity;
  for (const s of series) if (s.t.length) tmax = Math.max(tmax, s.t[s.t.length - 1]);
  if (!Number.isFinite(tmax)) return;
  const tmin = tmax - ventana;
  for (const s of series) for (let k = 0; k < s.t.length; k++) {
    if (s.t[k] < tmin || s.y[k] === null) continue;
    ymin = Math.min(ymin, s.y[k]); ymax = Math.max(ymax, s.y[k]);
  }
  if (op.rango) { ymin = Math.min(ymin, op.rango[0]); ymax = Math.max(ymax, op.rango[1]); }
  if (!Number.isFinite(ymin)) return;
  if (op.desde0) ymin = Math.min(ymin, 0);
  if (op.simetrico) { const m = Math.max(Math.abs(ymin), Math.abs(ymax)); ymin = -m; ymax = m; }
  if (ymax - ymin < 1e-6) { ymax += 0.5; ymin -= 0.5; }
  const pad = 0.06 * (ymax - ymin); ymin -= pad; ymax += pad;
  c.font = '11px system-ui';
  const paso = pasoBonito((ymax - ymin) / 4);
  const dec = Math.max(0, -Math.floor(Math.log10(paso) + 1e-9));
  // margen izquierdo según el ancho de las etiquetas
  izq = Math.max(34, 8 + Math.max(c.measureText(ymin.toFixed(dec)).width, c.measureText(ymax.toFixed(dec)).width));
  const X = (t) => izq + (t - tmin) / ventana * (w - izq - der);
  const Y = (y) => arr + (ymax - y) / (ymax - ymin) * (h - arr - aba);
  c.strokeStyle = css('--rejilla'); c.lineWidth = 1; c.fillStyle = css('--tenue');
  c.textAlign = 'right'; c.textBaseline = 'middle';
  for (let y = Math.ceil(ymin / paso) * paso; y <= ymax + 1e-9; y += paso) {
    const py = Y(y);
    c.beginPath(); c.moveTo(izq, py); c.lineTo(w - der, py); c.stroke();
    c.fillText((Math.abs(y) < paso / 1e6 ? 0 : y).toFixed(dec), izq - 4, py);
  }
  c.textAlign = 'center'; c.textBaseline = 'alphabetic';
  const pt = pasoBonito(ventana / 4);
  for (let r = 0; r <= ventana + 1e-9; r += pt) c.fillText(`${-r} s`, X(tmax - r), h - 4);
  for (const l of (op.lineas || [])) {
    if (!finito(l.y)) continue;
    c.strokeStyle = l.color; c.lineWidth = 1.2; c.setLineDash([5, 4]);
    c.beginPath(); c.moveTo(izq, Y(l.y)); c.lineTo(w - der, Y(l.y)); c.stroke();
  }
  for (const s of series) {
    c.strokeStyle = s.color; c.lineWidth = s.ancho || 1.6;
    c.setLineDash(s.guion ? [5, 4] : []);
    c.beginPath(); let mov = true;
    for (let k = 0; k < s.t.length; k++) {
      if (s.t[k] < tmin) continue;
      if (s.y[k] === null) { mov = true; continue; }
      const px = X(s.t[k]), py = Y(s.y[k]);
      if (mov) { c.moveTo(px, py); mov = false; } else c.lineTo(px, py);
    }
    c.stroke();
  }
  c.setLineDash([]);
}
// 1, 2 o 5 × 10^n: marcas de los ejes con números redondos.
function pasoBonito(crudo) {
  if (!(crudo > 0)) return 1;
  const p = Math.pow(10, Math.floor(Math.log10(crudo))); const n = crudo / p;
  return (n < 1.5 ? 1 : n < 3 ? 2 : n < 7 ? 5 : 10) * p;
}
function historial(nombre) {
  if (!S.hist[nombre]) S.hist[nombre] = { t: [], pos: [], ref: [], err: [], cmd: [], ise: [] };
  return S.hist[nombre];
}
function guardarHistorial(e) {
  if (!e.nombres) return;
  e.nombres.forEach((n, k) => {
    const h = historial(n);
    h.t.push(e.t); h.pos.push(e.posicion_deg[k]); h.ref.push(e.referencia_deg[k]);
    h.err.push(e.error_deg[k]); h.cmd.push(e.mando_valor[k]); h.ise.push(e.ise ? e.ise[k] : null);
    if (h.t.length > MAX_PUNTOS) for (const a of Object.values(h)) a.shift();
  });
}
// Rango de la gráfica de posición: los límites (o ±180° si no tiene).
function rangoPos(e, k) {
  const lo = e.pos_min_deg ? e.pos_min_deg[k] : null, hi = e.pos_max_deg ? e.pos_max_deg[k] : null;
  return [finito(lo) ? lo : -180, finito(hi) ? hi : 180];
}
function lineasPos(e, k) {
  return [{ y: e.pos_min_deg?.[k], color: css('--c5') }, { y: e.pos_max_deg?.[k], color: css('--c5') }];
}
function rangoCmd(e, k) {
  const a = e.limite_mando_inf?.[k], b = e.limite_mando?.[k];
  return finito(a) && finito(b) ? [a, b] : null;
}
function lineasCmd(e, k) {
  return [{ y: e.limite_mando_inf?.[k], color: css('--c5') }, { y: e.limite_mando?.[k], color: css('--c5') }];
}
function redibujar() {
  const e = S.estado; if (!e || !e.nombres) return;
  if (S.vista === 'inicio' && !S.pausa) {
    const nombre = $('sel-graf').value; const h = S.hist[nombre]; const k = e.nombres.indexOf(nombre);
    if (h && k >= 0) {
      const v = Number($('sel-ventana').value);
      dibujar($('g-pos'), [{ t: h.t, y: h.ref, color: css('--c2'), guion: true },
                           { t: h.t, y: h.pos, color: css('--c1') }], v,
              { rango: rangoPos(e, k), lineas: lineasPos(e, k) });
      dibujar($('g-err'), [{ t: h.t, y: h.err, color: css('--c3') }], v, { simetrico: true });
      dibujar($('g-cmd'), [{ t: h.t, y: h.cmd, color: css('--c4') }], v,
              { rango: rangoCmd(e, k), lineas: lineasCmd(e, k) });
      const u = unidadMando(e.mando[k]);
      $('u-mando').textContent = u === 'pos' ? '[posición]' : `[${u}]`;
    }
  }
  if (S.vista === 'graficas' && !S.pausaG) {
    const v = Number($('sel-ventana-g').value);
    const conLim = $('chk-g-limites').checked, conIse = $('chk-g-ise').checked;
    e.nombres.forEach((n, k) => {
      const h = S.hist[n]; if (!h) return;
      dibujar($(`gg-pos-${n}`), [{ t: h.t, y: h.ref, color: css('--c2'), guion: true },
                                  { t: h.t, y: h.pos, color: css('--c1') }], v,
              conLim ? { rango: rangoPos(e, k), lineas: lineasPos(e, k) } : {});
      dibujar($(`gg-cmd-${n}`), [{ t: h.t, y: h.cmd, color: css('--c4') }], v,
              conLim ? { rango: rangoCmd(e, k), lineas: lineasCmd(e, k) } : {});
      dibujar($(`gg-err-${n}`), [{ t: h.t, y: h.err, color: css('--c3') }], v, { simetrico: true });
      if (conIse) dibujar($(`gg-ise-${n}`), [{ t: h.t, y: h.ise, color: css('--c2') }], v, { desde0: true });
      const iv = $(`gv-ise-${n}`); if (iv) iv.textContent = e.ise ? sig(e.ise[k]) + ' °²·s' : '';
      const ev = $(`gv-err-${n}`); if (ev) ev.textContent = fmt(e.error_deg[k], 2) + '°';
      const cv = $(`gv-cmd-${n}`); if (cv) cv.textContent = fmt(e.mando_valor[k], 2) + ' ' + unidadMando(e.mando[k]);
      const pv = $(`gv-pos-${n}`); if (pv) pv.textContent = fmt(e.posicion_deg[k], 2) + '°';
    });
  }
}
function construirRejillaGraf(e) {
  const g = $('rejilla-graf'); g.innerHTML = '';
  const ise = $('chk-g-ise').checked;
  const cols = [['pos', 'Trayectoria real vs. deseada [°]'], ['cmd', 'Corriente / mando'], ['err', 'Error [°]']];
  if (ise) cols.push(['ise', 'Error ISE ∫e² dt [°²·s]']);
  g.style.gridTemplateColumns = `28px repeat(${cols.length}, minmax(0, 1fr))`;
  g.appendChild(el('div'));
  for (const [, t] of cols) g.appendChild(el('div', { class: 'titulo-col', text: t }));
  for (const n of e.nombres) {
    g.appendChild(el('div', { class: 'nombre-fila', text: n }));
    for (const [c] of cols) {
      g.appendChild(el('div', { class: 'celda' }, [el('span', { class: 'valor', id: `gv-${c}-${n}` }), el('canvas', { id: `gg-${c}-${n}` })]));
    }
  }
}

// ------------------------------------------------------------ construcción (depende de las articulaciones)
function construir(e) {
  const sg = $('sel-graf'); const prev = sg.value; sg.innerHTML = '';
  e.nombres.forEach((n) => sg.appendChild(el('option', { value: n, text: n })));
  if (e.nombres.includes(prev)) sg.value = prev;
  construirRejillaGraf(e);

  // Mover
  const tm = $('tabla-mover').querySelector('tbody'); tm.innerHTML = '';
  e.nombres.forEach((n) => {
    const obj = numInput(`obj-${n}`, null, 1); obj.placeholder = '—';
    const en = boton('—', 'chico motor', () => energizar(n), 'Enciende o apaga el mando de esta articulación (al encender sostiene la postura actual)');
    en.id = `en-${n}`;
    tm.appendChild(el('tr', {}, [el('td', { text: n }), el('td', {}, [en]), el('td', { class: 'num', id: `act-${n}` }),
      el('td', {}, [obj]), el('td', {}, [boton('Mover sólo ésta', 'chico', () => moverUna(n))])]));
  });

  // Resumen
  const tr = $('tabla-resumen').querySelector('tbody'); tr.innerHTML = '';
  e.nombres.forEach((n) => {
    tr.appendChild(el('tr', {}, [el('td', { text: n }), el('td', { class: 'num', id: `rs-pos-${n}` }),
      el('td', { class: 'num', id: `rs-err-${n}` }), el('td', { class: 'num', id: `rs-cmd-${n}` })]));
  });

  // Ganancias: Inicio, ζ, polos, calibración
  construirGanInicio(e);
  const gpi = e.nombres.filter((n, k) => e.mando[k] !== 'posicion_directa');
  const tz = $('tabla-zeta').querySelector('tbody'); tz.innerHTML = '';
  const tp = $('tabla-polos').querySelector('tbody'); tp.innerHTML = '';
  const tc = $('tabla-cal').querySelector('tbody'); tc.innerHTML = '';
  for (const n of gpi) {
    const zi = [['wn', 0.5], ['zeta', 0.05], ['eps', 0.01]].map(([c, p]) => {
      const i = numInput(`zt-${n}-${c}`, null, p);
      i.addEventListener('input', () => pedirAnalisis(n, 'zeta')); i.addEventListener('focus', () => enfocar(n, 'zeta'));
      return el('td', {}, [i]);
    });
    tz.appendChild(el('tr', { id: `fz-${n}` }, [el('td', { text: n }), el('td', {}, [el('span', { class: 'modo', id: `mz-${n}` })]),
      ...zi, el('td', { class: 'equiv', id: `eqz-${n}` }),
      el('td', {}, [boton('Aplicar', 'chico primario', () => aplicarSintonia(n, 'zeta', 'zt-'))]),
      el('td', { class: 'analisis', id: `anz-${n}` })]));
    const pi = [0, 1, 2, 3].map((p) => {
      const i = numInput(`pol-${n}-${p}`, null, 0.5);
      i.addEventListener('input', () => pedirAnalisis(n, 'polos')); i.addEventListener('focus', () => enfocar(n, 'polos'));
      return el('td', {}, [i]);
    });
    tp.appendChild(el('tr', { id: `fp-${n}` }, [el('td', { text: n }), el('td', {}, [el('span', { class: 'modo', id: `mp-${n}` })]),
      ...pi, el('td', { class: 'equiv', id: `eqp-${n}` }),
      el('td', {}, [boton('Aplicar', 'chico primario', () => aplicarSintonia(n, 'polos', 'pol-'))]),
      el('td', { class: 'analisis', id: `anp-${n}` })]));
    const celdas = [el('td', { text: n })];
    for (const c of ['beta', 'alfa', 'armadura', 'alfa_gravedad', 'friccion_coulomb']) celdas.push(el('td', {}, [numInput(`gan-${n}-${c}`, null, 0.01)]));
    celdas.push(el('td', { class: 'num', id: `kap-${n}` }), el('td', { class: 'num', id: `sob-${n}` }), el('td', { class: 'num', id: `sat-${n}` }));
    celdas.push(el('td', {}, [boton('Aplicar', 'chico primario', () => aplicarCal(n))]));
    tc.appendChild(el('tr', {}, celdas));
  }

  // Autotuning
  const aa = $('at-arts'); aa.innerHTML = '';
  e.nombres.forEach((n, k) => {
    if (e.mando[k] !== 'corriente_con_modelo') return;
    const c = el('input', { type: 'checkbox', id: `at-${n}` }); c.checked = true;
    aa.appendChild(el('label', { class: 'chk' }, [c, n]));
  });

  // Perfil
  const tpf = $('tabla-perfil').querySelector('tbody'); tpf.innerHTML = '';
  e.nombres_perfil.forEach((n, k) => {
    const s = el('select', { id: `est-${n}` });
    for (const o of ['activa', 'bloqueada', 'ausente']) s.appendChild(el('option', { value: o, text: o }));
    s.value = e.estados_perfil[k];
    s.onchange = () => {            // brazo serial: lo que cuelga de una ausente también
      if (s.value !== 'ausente') return;
      e.nombres_perfil.slice(k + 1).forEach((m) => { $(`est-${m}`).value = 'ausente'; });
    };
    const ka = e.nombres.indexOf(n);
    tpf.appendChild(el('tr', { class: e.estados_perfil[k] === 'activa' ? '' : 'inactiva' },
      [el('td', { text: n }), el('td', {}, [s]), el('td', { text: ka >= 0 ? e.mando[ka] : '—' })]));
  });
  const sb = $('sel-brazo'); sb.innerHTML = '';
  for (const p of (e.perfiles.length ? e.perfiles : [e.brazo])) sb.appendChild(el('option', { value: p, text: p }));
  sb.value = e.brazo;
  S.sucias.clear();
  S.analisis = {};
  S.version = -1;            // fuerza releer la configuración
}
function construirGanInicio(e) {
  const pred = e.sintonia_predeterminada || 'polos';
  S.predIni = pred;
  const t = $('tabla-gan-ini');
  const cols = pred === 'zeta' ? [['wn', 'ωn', 0.5], ['zeta', 'ζ', 0.05], ['eps', 'ε', 0.01]]
    : [['0', 'λ1', 0.5], ['1', 'λ2', 0.5], ['2', 'λ3', 0.5], ['3', 'λ4', 0.5]];
  t.querySelector('thead').innerHTML = '';
  t.querySelector('thead').appendChild(el('tr', {}, [el('th', { text: 'Art.' }), ...cols.map((c) => el('th', { text: c[1] })), el('th')]));
  const tb = t.querySelector('tbody'); tb.innerHTML = '';
  e.nombres.forEach((n, k) => {
    if (e.mando[k] === 'posicion_directa') return;
    tb.appendChild(el('tr', {}, [el('td', { text: n }),
      ...cols.map(([c, , p]) => el('td', {}, [numInput(`ini-${n}-${c}`, null, p)])),
      el('td', {}, [boton('Aplicar', 'chico primario', () => aplicarSintonia(n, pred, 'ini-'))])]));
  });
  $('b-vista-ini').textContent = pred === 'zeta' ? 'forma: ζ y ωn' : 'forma: polos λ';
  for (const b of $$('#seg-pred button')) b.classList.toggle('activa', b.dataset.pred === pred);
}

// ------------------------------------------------------------ actualización (cada mensaje)
function insignia(id, texto, clase) { const b = $(id); b.textContent = texto; b.className = 'insignia ' + (clase || ''); }

function actualizar(e) {
  S.estado = e;
  insignia('b-conexion', e.conectado ? 'conectado' : 'sin datos del control', e.conectado ? 'ok' : 'malo');
  if (!e.nombres) return;
  const clave = e.brazo + '|' + e.nombres.join(',') + '|' + e.estados_perfil.join(',') + '|' + e.mando.join(',');
  if (clave !== S.clave) { S.clave = clave; construir(e); }
  if ((e.sintonia_predeterminada || 'polos') !== S.predIni) construirGanInicio(e);
  if (e.version_config !== S.version) { S.version = e.version_config; leerConfig(); }
  $('brazo').textContent = e.brazo; $('plataforma').textContent = e.plataforma;
  const claseEstado = { habilitado: 'ok', deshabilitado: 'aviso', esperando_medicion: 'aviso', paro: 'malo', falla: 'malo' }[e.estado] || '';
  insignia('b-estado', e.estado, claseEstado);
  insignia('b-watchdog', 'watchdog ' + e.watchdog, e.watchdog === 'ok' ? 'ok' : e.watchdog === 'congelar' || e.watchdog === 'apagado' ? 'aviso' : 'malo');
  const nsat = (e.saturado || []).filter(Boolean).length;
  insignia('b-saturacion', nsat ? `saturando (${nsat})` : 'sin saturación', nsat ? 'aviso' : 'ok');
  insignia('b-calibracion', e.modo_calibracion ? 'calibración ON' : 'calibración off', e.modo_calibracion ? 'aviso' : '');
  const limOn = S.config ? S.config.limites.habilitados : true;
  insignia('b-limites', limOn ? 'límites ON' : 'límites OFF', limOn ? '' : 'aviso');
  $('motivo').textContent = (e.estado === 'paro' || e.estado === 'falla') ? `${e.estado.toUpperCase()}: ${e.motivo}` : '';
  $('btn-paro').classList.toggle('activo', !!e.paro_emergencia);
  $('btn-liberar').disabled = !e.paro_emergencia;
  $('btn-habilitar').disabled = e.estado === 'habilitado' || e.estado === 'paro';
  $('btn-deshabilitar').disabled = e.estado !== 'habilitado';
  const libre = (id) => document.activeElement !== $(id);
  if (libre('chk-cal-seg') && $('chk-cal-seg')) $('chk-cal-seg').checked = !!e.modo_calibracion;
  if (S.modoMovAuto && e.modo_trayectoria) { S.modoMovAuto = false; fijarModoMov(e.modo_trayectoria, false); }
  if (!S.durIni && e.duracion_defecto) { S.durIni = true; if (!S.sucias.has('in-dur')) $('in-dur').value = numTexto(e.duracion_defecto, 2); }
  if (!S.pctIni && e.velocidad_pct_defecto) { S.pctIni = true; if (!S.sucias.has('in-pct')) $('in-pct').value = numTexto(e.velocidad_pct_defecto, 0); }
  if (finito(e.velocidad_movimiento)) {
    const p = Number($('in-pct').value) || 0;
    $('nota-pct').textContent = `= ${fmt(p / 100 * e.velocidad_movimiento, 3)} rad/s para la que más se mueve (100 % = ${fmt(e.velocidad_movimiento, 3)} rad/s)`;
  }
  if (e.shaper) {
    if (!S.sucias.has('sh-tipo') && libre('sh-tipo')) $('sh-tipo').value = e.shaper.tipo;
    fijarSiLibre('sh-f', e.shaper.frecuencia_hz, 3); fijarSiLibre('sh-z', e.shaper.amortiguamiento, 3);
  }
  const pred = e.sintonia_predeterminada || 'polos';
  e.nombres.forEach((n, k) => {
    const a = $(`act-${n}`); if (a) a.textContent = fmt(e.posicion_deg[k]) + '°';
    const b = $(`en-${n}`);
    if (b && e.energizada && e.energizada.length > k) {
      const on = !!e.energizada[k];
      b.textContent = on ? 'Encendida' : 'Apagada';
      b.classList.toggle('encendida', on); b.classList.toggle('apagada', !on);
      b.dataset.on = on ? '1' : '';
    }
    const rp = $(`rs-pos-${n}`); if (rp) rp.textContent = fmt(e.posicion_deg[k]);
    const re = $(`rs-err-${n}`); if (re) re.textContent = fmt(e.error_deg[k], 3);
    const rc = $(`rs-cmd-${n}`);
    if (rc) {
      const u = unidadMando(e.mando[k]);
      rc.textContent = `${fmt(e.mando_valor[k], u === 'pos' ? 3 : 2)} ${u === 'pos' ? '' : u}`;
      rc.classList.toggle('saturado', !!(e.saturado && e.saturado[k]));
    }
    if (e.mando[k] === 'posicion_directa') return;
    const modo = (e.sintonia && e.sintonia[k]) || 'polos';
    for (const [id, m] of [[`mz-${n}`, 'zeta'], [`mp-${n}`, 'polos']]) {
      const md = $(id); if (!md) continue;
      md.textContent = modo === 'zeta' ? 'ζ, ωn' : 'polos'; md.classList.toggle('igual', modo === m);
    }
    const polos = e.polos[k], im = e.polos_imag ? e.polos_imag[k] : [0, 0, 0, 0];
    for (let p = 0; p < 4; p++) {
      fijarSiLibre(`pol-${n}-${p}`, polos[p], 3);
      const i = $(`pol-${n}-${p}`);
      if (i) i.title = Math.abs(im[p]) > 1e-9 ? `polo complejo: −${fmt(polos[p])} ${im[p] >= 0 ? '+' : '−'} ${fmt(Math.abs(im[p]))}j` : '';
    }
    fijarSiLibre(`zt-${n}-wn`, e.wn_sintonia[k], 3); fijarSiLibre(`zt-${n}-zeta`, e.zeta[k], 3); fijarSiLibre(`zt-${n}-eps`, e.eps[k], 4);
    const eqz = $(`eqz-${n}`); if (eqz) eqz.textContent = '[' + polos.map((x, p) => fmt(x, 1) + (Math.abs(im[p]) > 1e-9 ? '±j' : '')).join(', ') + ']';
    const eqp = $(`eqp-${n}`); if (eqp) eqp.textContent = `ζ ${fmt(e.zeta[k])}, ωn ${fmt(e.wn_sintonia[k])}, ε ${fmt(e.eps[k], 3)}`;
    // Inicio: la forma predeterminada (gris si la articulación usa la otra)
    const otra = modo !== pred;
    if (pred === 'zeta') {
      fijarSiLibre(`ini-${n}-wn`, e.wn_sintonia[k], 3); fijarSiLibre(`ini-${n}-zeta`, e.zeta[k], 3); fijarSiLibre(`ini-${n}-eps`, e.eps[k], 4);
      for (const c of ['wn', 'zeta', 'eps']) { const i = $(`ini-${n}-${c}`); if (i) i.classList.toggle('equivalente', otra && !S.sucias.has(i.id)); }
    } else {
      for (let p = 0; p < 4; p++) {
        fijarSiLibre(`ini-${n}-${p}`, polos[p], 3);
        const i = $(`ini-${n}-${p}`); if (i) i.classList.toggle('equivalente', otra && !S.sucias.has(i.id));
      }
    }
    for (const c of ['beta', 'alfa', 'armadura', 'alfa_gravedad', 'friccion_coulomb']) fijarSiLibre(`gan-${n}-${c}`, e[c][k], 4);
    const kap = $(`kap-${n}`); if (kap) kap.textContent = fmt(e.kappa[k]);
    const sob = $(`sob-${n}`); if (sob) sob.textContent = fmt(e.sobreimpulso_deg[k]) + '°';
    const sat = $(`sat-${n}`); if (sat) sat.textContent = e.saturaciones[k];
    if (!S.analisis[`${n}|zeta`]) pedirAnalisis(n, 'zeta', 0);
    if (!S.analisis[`${n}|polos`]) pedirAnalisis(n, 'polos', 0);
  });

  // Prueba
  $('estado-prueba').textContent = e.prueba_texto || '';
  $('btn-probar').disabled = !!e.prueba_activa || e.estado !== 'habilitado';

  // Autotuning
  const at = e.autotune || {};
  const prog = e.autotune_activo ? e.autotune_progreso : (at.progreso || 0);
  $('at-barra').style.width = `${Math.round(100 * prog)}%`;
  $('at-etapa').textContent = e.autotune_activo ? e.autotune_etapa : (at.mensaje || '');
  if (at.resultado && $('at-resultado').textContent !== at.resultado) $('at-resultado').textContent = at.resultado;
  $('btn-autotune').disabled = !!e.autotune_activo || e.estado !== 'habilitado';
  if (e.movimiento && !e.movimiento.activo && e.movimiento.mensaje) {
    const sob = (e.movimiento.sobreimpulso_deg || []).map((v) => fmt(v)).join(', ');
    $('nota-mov').textContent = e.movimiento.mensaje + (sob ? ` | sobreimpulso [°]: ${sob}` : '');
  }
  const ev = $('eventos'); const lista = (e.eventos || []).slice().reverse();
  if (ev.dataset.k !== lista.join('|')) {
    ev.dataset.k = lista.join('|'); ev.innerHTML = '';
    for (const t of lista) ev.appendChild(el('li', { text: t }));
  }
  guardarHistorial(e);
}

// ------------------------------------------------------------ mover
function moverUna(n) {
  const v = $(`obj-${n}`).value;
  if (v === '') { toast('Escribe el objetivo de ' + n, true); return; }
  comando('mover', Object.assign({ posiciones_deg: { [n]: Number(v) } }, ritmo()));
}
function moverTodas() {
  const pos = {};
  for (const n of S.estado.nombres) { const v = $(`obj-${n}`).value; if (v !== '') pos[n] = Number(v); }
  if (!Object.keys(pos).length) { toast('No hay objetivos escritos', true); return; }
  comando('mover', Object.assign({ posiciones_deg: pos }, ritmo()));
}
function ritmo() {
  return S.modoMov === 'tiempo' ? { duracion_s: Number($('in-dur').value) } : { velocidad_pct: Number($('in-pct').value) };
}
function fijarModoMov(m, recordar = true) {
  S.modoMov = m;
  if (recordar) guardarLocal('modo-mover', m);
  const t = $('tarjeta-mover');
  t.classList.remove('modo-velocidad', 'modo-tiempo'); t.classList.add(`modo-${m}`);
  for (const b of $$('#pest-mover .pestana')) {
    const on = b.dataset.modo === m; b.classList.toggle('activa', on); b.setAttribute('aria-selected', on);
  }
}

// ------------------------------------------------------------ ganancias
function leerSintonia(n, modo, pref) {
  if (modo === 'polos') {
    const pol = [0, 1, 2, 3].map((k) => Number($(`${pref}${n}-${k}`).value));
    if (pol.some((x) => !(x > 0))) throw new Error('Los 4 polos deben ser positivos');
    return { sintonia: 'polos', polos: pol };
  }
  const z = {};
  for (const c of ['wn', 'zeta', 'eps']) z[c] = Number($(`${pref}${n}-${c}`).value);
  if (!(z.wn > 0)) throw new Error('ωn debe ser > 0');
  if (!(z.zeta > 0)) throw new Error('ζ debe ser > 0');
  if (!(z.eps > 0)) throw new Error('ε debe ser > 0');
  return Object.assign({ sintonia: 'zeta' }, z);
}
async function aplicarSintonia(n, modo, pref) {
  let s;
  try { s = leerSintonia(n, modo, pref); } catch (err) { toast(err.message, true); return; }
  const p = { [`${n}.sintonia`]: modo };
  if (modo === 'polos') p[`${n}.polos`] = s.polos;
  else for (const c of ['wn', 'zeta', 'eps']) p[`${n}.${c}`] = s[c];
  const r = await comando('parametros', { parametros: p });
  if (r.ok) {
    marcarLimpio([`${pref}${n}-`, `ini-${n}-`, `zt-${n}-`, `pol-${n}-`]);
    delete S.analisis[`${n}|zeta`]; delete S.analisis[`${n}|polos`];
    enfocar(n, modo);
  }
}
async function aplicarCal(n) {
  const p = {};
  for (const c of ['beta', 'alfa', 'armadura', 'alfa_gravedad', 'friccion_coulomb']) {
    const x = $(`gan-${n}-${c}`).value; if (x !== '') p[`${n}.${c}`] = Number(x);
  }
  const r = await comando('parametros', { parametros: p });
  if (r.ok) marcarLimpio([`gan-${n}-`]);
}
// Análisis de robustez (lo calcula el control; no aplica nada).
function pedirAnalisis(n, modo, espera = 350) {
  const clave = `${n}|${modo}`;
  clearTimeout(pedirAnalisis[clave]);
  pedirAnalisis[clave] = setTimeout(async () => {
    let s;
    try { s = leerSintonia(n, modo, modo === 'zeta' ? 'zt-' : 'pol-'); } catch (err) {
      S.analisis[clave] = { valida: false, motivo: err.message }; pintarAnalisis(n, modo); return;
    }
    S.analisis[clave] = S.analisis[clave] || { pendiente: true };
    const r = await comando('analizar', { datos: Object.assign({ articulacion: n }, s) }, true);
    if (r && r.resultado) {
      S.analisis[clave] = r.resultado;
      if (!S.foco && S.estado && modo === (S.estado.sintonia_predeterminada || 'polos')) enfocar(n, modo);
      pintarAnalisis(n, modo);
    }
  }, espera);
}
function textoRango(r) { return r ? `${fmt(r[0], 2)}–${fmt(r[1], 2)}` : 'ninguno'; }
function pintarAnalisis(n, modo) {
  const a = S.analisis[`${n}|${modo}`]; const c = $(`${modo === 'zeta' ? 'anz' : 'anp'}-${n}`);
  if (!c || !a) return;
  c.innerHTML = '';
  if (a.valida === false) { c.appendChild(el('span', { class: 'mal', text: 'imposible: ' + a.motivo })); }
  else if (a.por_retardo) {
    const d2 = a.por_retardo[a.por_retardo.length - 1];
    c.appendChild(el('span', { text: `estable κ ${textoRango(d2.estable)} · bien ${textoRango(d2.bien_amortiguado)}` }));
    const avisos = (a.recomendaciones || []).filter((t) => !t.startsWith('Sintonía dentro'));
    if (avisos.length) c.appendChild(el('span', { class: 'aviso-n', text: `⚠ ${avisos.length}`, title: avisos.join('\n') }));
  }
  if (S.foco && S.foco.n === n && S.foco.modo === modo) pintarRecs();
}
function enfocar(n, modo) {
  S.foco = { n, modo };
  for (const r of $$('#tabla-zeta tr, #tabla-polos tr')) r.classList.remove('foco');
  const f = $(`${modo === 'zeta' ? 'fz' : 'fp'}-${n}`); if (f) f.classList.add('foco');
  pintarRecs();
}
function pintarRecs() {
  const { n, modo } = S.foco; const a = S.analisis[`${n}|${modo}`]; const ul = $('recs');
  $('rec-art').textContent = `— ${n} (${modo === 'zeta' ? 'ζ, ωn, ε' : 'polos'})`;
  ul.innerHTML = '';
  if (!a || a.pendiente) { ul.appendChild(el('li', { text: 'Calculando…' })); return; }
  if (a.valida === false) { ul.appendChild(el('li', { class: 'aviso', text: 'No se puede aplicar: ' + a.motivo })); return; }
  for (const d of a.por_retardo) {
    ul.appendChild(el('li', { class: 'rango', text: `${d.retardo} muestra(s) de retardo: estable para κ en ${textoRango(d.estable)}; bien amortiguado (ζ ≥ 0.6) en ${textoRango(d.bien_amortiguado)}; ζ con κ = 1: ${fmt(d.zeta_kappa_1, 2)}` }));
  }
  if (finito(a.kappa_estimado)) ul.appendChild(el('li', { class: 'rango', text: `κ estimado en el último movimiento: ${fmt(a.kappa_estimado)}` }));
  if (a.vista_exacta === false && modo === 'polos') ul.appendChild(el('li', { class: 'rango', text: 'El equivalente ζ, ωn, ε es aproximado (los pares lento y rápido tienen distinto ζ).' }));
  for (const t of a.recomendaciones || []) ul.appendChild(el('li', { class: t.startsWith('Sintonía dentro') ? 'ok' : 'aviso', text: t }));
}

// ------------------------------------------------------------ configuración (límites, seguridad, plataforma)
async function leerConfig() {
  const r = await comando('config_leer', {}, true);
  if (r.ok && r.config) pintarConfig(r.config);
}
function pintarConfig(cfg) {
  S.config = cfg;
  pintarLimites(cfg);
  pintarSeguridad(cfg);
  pintarPlataforma(cfg);
  const ar = cfg.archivos;
  for (const n of $$('.nota-ajustes')) {
    n.textContent = `Plataforma "${cfg.plataforma}": "Guardar" escribe ganancias, límites y seguridad en ${ar.ajustes}`
      + (ar.ajustes_cargados ? '' : ' (aún no hay nada guardado: arrancó con los valores de fábrica)') + '.';
  }
}
function filaConstruida(tabla, clave) {
  const t = $(tabla); if (t.dataset.clave === clave) return false;
  t.dataset.clave = clave; t.querySelector('tbody').innerHTML = ''; return true;
}
function pintarLimites(cfg) {
  const L = cfg.limites; const arts = L.articulaciones; const clave = arts.map((a) => a.nombre).join(',');
  const gl = $('lim-global'); if (document.activeElement !== gl) gl.checked = !!L.habilitados;
  // corriente
  const conMando = arts.filter((a) => a.limite_mando !== undefined);
  if (filaConstruida('tabla-lim-corr', clave)) {
    const tb = $('tabla-lim-corr').querySelector('tbody');
    for (const a of conMando) {
      tb.appendChild(el('tr', {}, [el('td', { text: a.nombre }),
        el('td', {}, [numInput(`lc-${a.nombre}-min`, null, 0.05), ` ${a.unidad_mando}`]),
        el('td', {}, [numInput(`lc-${a.nombre}-max`, null, 0.05), ` ${a.unidad_mando}`]),
        el('td', { class: 'num tenue', id: `lc-${a.nombre}-tope` }),
        el('td', {}, [boton('Aplicar', 'chico primario', () => aplicarCorriente(a.nombre))])]));
    }
  }
  for (const a of conMando) {
    fijarSiLibre(`lc-${a.nombre}-min`, a.limite_mando_inf, 3); fijarSiLibre(`lc-${a.nombre}-max`, a.limite_mando, 3);
    $(`lc-${a.nombre}-tope`).textContent = `±${fmt(a.limite_motor)} ${a.unidad_mando}`;
  }
  // velocidad
  if (filaConstruida('tabla-lim-vel', clave)) {
    const tb = $('tabla-lim-vel').querySelector('tbody');
    for (const a of arts) {
      const n = a.nombre;
      const sw = interruptor(`lv-${n}-on`, '', (v) => aplicarVelocidad(n, v));
      tb.appendChild(el('tr', { id: `flv-${n}` }, [el('td', { text: n }), el('td', {}, [sw]),
        el('td', {}, [numInput(`lv-${n}-min`, null, 0.01)]), el('td', {}, [numInput(`lv-${n}-max`, null, 0.01)]),
        el('td', { class: 'num tenue', id: `lv-${n}-deg` }),
        el('td', {}, [numInput(`lv-${n}-acc`, null, 0.1)]),
        el('td', {}, [boton('Aplicar', 'chico primario', () => aplicarVelocidad(n))])]));
    }
  }
  for (const a of arts) {
    const n = a.nombre;
    const sw = $(`lv-${n}-on`); if (document.activeElement !== sw) sw.checked = !!a.limitar_velocidad;
    fijarSiLibre(`lv-${n}-min`, a.velocidad_min, 3); fijarSiLibre(`lv-${n}-max`, a.velocidad_max, 3); fijarSiLibre(`lv-${n}-acc`, a.aceleracion_max, 3);
    $(`lv-${n}-deg`).textContent = `${fmt(a.velocidad_min / RAD, 0)} / ${fmt(a.velocidad_max / RAD, 0)}`;
    $(`flv-${n}`).classList.toggle('inactiva', !a.limitar_velocidad || !L.habilitados);
  }
  // posición
  if (filaConstruida('tabla-lim-pos', clave)) {
    const tb = $('tabla-lim-pos').querySelector('tbody');
    for (const a of arts) {
      const n = a.nombre;
      const sw = interruptor(`lp-${n}-on`, '', (v) => aplicarPosicion(n, v));
      const mn = numInput(`lp-${n}-min`, null, 1, { class: 'sin-limite', placeholder: 'sin límite' });
      const mx = numInput(`lp-${n}-max`, null, 1, { class: 'sin-limite', placeholder: 'sin límite' });
      tb.appendChild(el('tr', { id: `flp-${n}` }, [el('td', { text: n }), el('td', {}, [sw]),
        el('td', {}, [mn]), el('td', {}, [mx]), el('td', { class: 'num tenue', id: `lp-${n}-urdf` }),
        el('td', {}, [boton('Aplicar', 'chico primario', () => aplicarPosicion(n)),
          ' ', boton('URDF', 'chico', () => posicionUrdf(n), 'Volver a los límites del URDF')])]));
    }
  }
  for (const a of arts) {
    const n = a.nombre;
    const sw = $(`lp-${n}-on`); if (document.activeElement !== sw) sw.checked = !!a.limitar_posicion;
    fijarSiLibre(`lp-${n}-min`, a.pos_min_deg, 2); fijarSiLibre(`lp-${n}-max`, a.pos_max_deg, 2);
    const u = (x) => finito(x) ? fmt(x, 1) : '∞';
    $(`lp-${n}-urdf`).textContent = (finito(a.urdf_min_deg) || finito(a.urdf_max_deg)) ? `${u(a.urdf_min_deg)} … ${u(a.urdf_max_deg)}` : 'continua';
    $(`flp-${n}`).classList.toggle('inactiva', !a.limitar_posicion || !L.habilitados);
  }
  // velocidad de movimiento y predeterminado
  const M = cfg.movimiento;
  fijarSiLibre('mv-vel', M.velocidad_movimiento, 3);
  $('mv-vel-info').textContent = `En uso: ${fmt(M.velocidad_efectiva, 3)} rad/s (${fmt(M.velocidad_efectiva / RAD, 1)} °/s)`
    + (M.tope !== null ? ` · tope por los límites: ${fmt(M.tope, 3)} rad/s` : ' · sin tope (límites de velocidad apagados)')
    + (M.velocidad_movimiento > 0 ? '' : ' · automática');
  if (!S.sucias.has('mv-modo') && document.activeElement !== $('mv-modo')) $('mv-modo').value = M.modo;
  fijarSiLibre('mv-pct', M.pct_defecto, 0); fijarSiLibre('mv-dur', M.duracion_defecto, 2);
}
async function aplicarCorriente(n) {
  const mn = Number($(`lc-${n}-min`).value), mx = Number($(`lc-${n}-max`).value);
  if (!(mn < 0) || !(mx > 0)) { toast('El mínimo debe ser < 0 y el máximo > 0', true); return; }
  await comando('parametros', { parametros: { [`${n}.limite_mando_inf`]: mn, [`${n}.limite_mando`]: mx } });
  marcarLimpio([`lc-${n}-`]);
  leerConfig();
}
async function aplicarVelocidad(n, activo) {
  const on = activo === undefined ? $(`lv-${n}-on`).checked : activo;
  const p = { [`${n}.limitar_velocidad`]: on };
  if (activo === undefined) {
    const mn = Number($(`lv-${n}-min`).value), mx = Number($(`lv-${n}-max`).value), ac = Number($(`lv-${n}-acc`).value);
    if (!(mn < 0) || !(mx > 0) || !(ac > 0)) { toast('Debe cumplirse mín < 0 < máx y aceleración > 0', true); return; }
    Object.assign(p, { [`${n}.velocidad_min`]: mn, [`${n}.velocidad_max`]: mx, [`${n}.aceleracion_max`]: ac });
  }
  const r = await comando('parametros', { parametros: p });
  marcarLimpio([`lv-${n}-`]);              // aplicado o rechazado: mostrar lo que hay
  leerConfig();
}
function articulacionConfig(n) { return S.config.limites.articulaciones.find((a) => a.nombre === n); }
async function aplicarPosicion(n, activo) {
  const a = articulacionConfig(n);
  const on = activo === undefined ? $(`lp-${n}-on`).checked : activo;
  const p = { [`${n}.limitar_posicion`]: on };
  if (activo === undefined) {
    const aURDF = (id) => { const v = $(id).value; return v === '' ? null : Number(v) * RAD + a.cero_rad; };
    const mn = aURDF(`lp-${n}-min`), mx = aURDF(`lp-${n}-max`);
    if (mn !== null && mx !== null && !(mn < mx)) { toast('El mínimo debe ser menor que el máximo', true); return; }
    Object.assign(p, { [`${n}.posicion_min`]: mn, [`${n}.posicion_max`]: mx });
  }
  const r = await comando('parametros', { parametros: p });
  marcarLimpio([`lp-${n}-`]);
  leerConfig();
}
async function posicionUrdf(n) {
  const a = articulacionConfig(n);
  const aURDF = (d) => finito(d) ? d * RAD + a.cero_rad : null;
  const r = await comando('parametros', { parametros: { [`${n}.posicion_min`]: aURDF(a.urdf_min_deg), [`${n}.posicion_max`]: aURDF(a.urdf_max_deg) } });
  if (r.ok) marcarLimpio([`lp-${n}-`]);
}

// --- seguridad
const SEGURIDAD = [
  { id: 'generar', param: 'trayectoria.generar', titulo: 'Generación de trayectoria',
    on: 'Cada movimiento sigue una trayectoria suave de 9.º grado con feedforward (sin saltos en la referencia).',
    off: 'APAGADA: el objetivo se manda como un ESCALÓN. El GPI con un escalón sobrepasa y satura la corriente; úsalo sólo para pruebas pequeñas.',
    confirmar: 'Sin generador de trayectoria cada objetivo es un escalón (sobreimpulso y corriente saturada). ¿Apagarlo?' },
  { id: 'alargar', param: 'seguridad.alargar_por_corriente', titulo: 'Ajuste de la trayectoria por corriente',
    on: 'Si una trayectoria pediría más corriente que el límite (cota alta del modelo), se alarga en el tiempo; si sostener una postura del camino ya excede el límite, el objetivo se rechaza.',
    off: 'APAGADO: las trayectorias se hacen en el tiempo pedido aunque saturen la corriente (el seguimiento empeora).' },
  { id: 'error', param: 'seguridad.limitar_error', titulo: 'Error de seguimiento máximo',
    on: 'Si el error pasa el máximo, se aborta el movimiento y se sostiene la postura (si se repite en 3 s, falla y corriente cero).',
    off: 'APAGADO: no se vigila el error de seguimiento (necesario para escalones grandes).',
    extra: 'error', confirmar: 'Sin vigilar el error, un choque o un encoder mal configurado no detienen el brazo. ¿Apagarlo?' },
  { id: 'supervisor', param: 'supervisor.habilitado', titulo: 'Supervisor de ganancias',
    on: 'Tras cada movimiento mide el sobreimpulso; si pasa el umbral, BAJA automáticamente ωn de esa articulación (nunca la sube). Cambia tus ganancias sin pedírtelo: apágalo para comparar sintonías o medir el ISE.',
    off: 'APAGADO: las ganancias sólo cambian cuando tú las cambias.' },
  { id: 'watchdog', param: 'seguridad.watchdog', titulo: 'Watchdog de medición',
    on: '', off: 'APAGADO: si el encoder o su driver dejan de publicar, el motor se queda con la última corriente. En el robot real NO lo apagues.',
    confirmar: 'Sin watchdog, si se pierde la medición el motor se queda con la última corriente (el brazo puede caer o girar sin control). ¿Apagarlo?' },
  { id: 'saltos', param: 'seguridad.filtrar_saltos', titulo: 'Filtro de saltos del encoder',
    on: 'Rechaza muestras de posición que saltan más de lo creíble en un ciclo (ruido o error de comunicación); si llegan muchas seguidas, falla.',
    off: 'APAGADO: se acepta cualquier salto (los NaN siguen rechazándose).' },
  { id: 'pendiente', param: 'seguridad.limitar_pendiente', titulo: 'Límite de pendiente del mando',
    on: 'La corriente no puede cambiar más rápido que pendiente_max (A/s) del perfil: suaviza golpes al motor y al reductor.',
    off: 'APAGADO: la corriente puede saltar de un ciclo al siguiente.' },
];
function pintarSeguridad(cfg) {
  const g = cfg.seguridad; const lista = $('lista-seg');
  if (!lista.dataset.hecha) {
    lista.dataset.hecha = '1';
    for (const s of SEGURIDAD) {
      const sw = interruptor(`seg-${s.id}`, s.titulo, (v, ev) => cambiarSeguridad(s, v, ev));
      const der = el('div', {}, [el('div', { class: 'explica', id: `seg-${s.id}-txt` })]);
      if (s.extra === 'error') {
        const v = numInput('seg-error-deg', null, 1, { min: '0.5' });
        const a = el('select', { id: 'seg-error-accion' }, [el('option', { value: 'sostener', text: 'abortar y sostener' }), el('option', { value: 'sin_corriente', text: 'corriente cero' })]);
        der.appendChild(el('div', { class: 'extra' }, [el('label', {}, ['Máximo', v, '°']), el('label', {}, ['Al pasarlo', a]),
          boton('Aplicar', 'chico primario', aplicarErrorMax)]));
      }
      lista.appendChild(el('div', { class: 'item-seg', id: `seg-${s.id}-item` }, [el('div', {}, [sw]), der]));
    }
    const paro = el('select', { id: 'seg-paro' }, [el('option', { value: 'sin_corriente', text: 'corriente cero' }), el('option', { value: 'congelar', text: 'congelar (sostener la postura)' })]);
    paro.onchange = () => comando('parametros', { parametros: { 'seguridad.paro_accion': paro.value } });
    lista.appendChild(el('div', { class: 'item-seg' }, [el('label', {}, ['Acción del PARO', paro]),
      el('div', { class: 'explica', text: 'Con "corriente cero" J2 y J3 (reductor strain wave) pueden bajar por su peso; J1 y J4 (sinfín) normalmente no. "Congelar" sigue sosteniendo la postura con el lazo cerrado.' })]));
    const cal = interruptor('chk-cal-seg', 'Modo calibración (exigir esta página abierta)', (v) => comando('calibracion', { activar: v }));
    lista.appendChild(el('div', { class: 'item-seg' }, [el('div', {}, [cal]),
      el('div', { class: 'explica', id: 'seg-cal-txt' })]));
  }
  const estado = { generar: g.generar, alargar: g.alargar_por_corriente, error: g.limitar_error, supervisor: g.supervisor,
    watchdog: g.watchdog, saltos: g.filtrar_saltos, pendiente: g.limitar_pendiente };
  for (const s of SEGURIDAD) {
    const on = !!estado[s.id]; const sw = $(`seg-${s.id}`);
    if (document.activeElement !== sw) sw.checked = on;
    let txt = on ? s.on : s.off;
    if (s.id === 'watchdog' && on) txt = `Sin medición por más de ${fmt(g.watchdog_congelar * 1000, 0)} ms se congelan los integradores y se sostiene la gravedad; por más de ${fmt(g.watchdog_quitar * 1000, 0)} ms, corriente cero y estado "falla".`;
    $(`seg-${s.id}-txt`).textContent = txt;
    $(`seg-${s.id}-item`).classList.toggle('apagado', !on);
  }
  fijarSiLibre('seg-error-deg', g.error_max_deg, 1);
  if (!S.sucias.has('seg-error-accion') && document.activeElement !== $('seg-error-accion')) $('seg-error-accion').value = g.accion_error;
  if (document.activeElement !== $('seg-paro')) $('seg-paro').value = g.paro_accion;
  $('seg-cal-txt').textContent = `Mientras está activo, si esta página se cierra o se pierde la red por más de ${fmt(g.heartbeat_timeout, 1)} s el control entra en PARO. Úsalo para el autotuning y las pruebas.`;
}
async function cambiarSeguridad(s, v, ev) {
  if (!v && s.confirmar && !confirm(s.confirmar)) { ev.target.checked = true; return; }
  const r = await comando('parametros', { parametros: { [s.param]: v } });
  if (!r.ok) ev.target.checked = !v;
}
async function aplicarErrorMax() {
  const r = await comando('parametros', { parametros: { 'seguridad.error_max_deg': Number($('seg-error-deg').value), 'seguridad.accion_error': $('seg-error-accion').value } });
  if (r.ok) marcarLimpio(['seg-error']);
}

// --- plataforma
const CAMPOS_INTERFAZ = [
  ['tipo_estado', 'Tipo de medición', 'tipo_estado'],
  ['topico_estado', 'Tópico de estado (JointState)', 'text'],
  ['patron_topico_estado', 'Patrón tópico de estado (Float64, {n})', 'text'],
  ['unidad_estado', 'Unidad de la medición Float64', 'unidad_estado'],
  ['espera_max_estado', 'Espera máx. entre articulaciones [s] (0 = 1 periodo)', 'num'],
  ['topico_publicar_estado', 'Re-publicar medición como JointState en ("" = no)', 'text'],
  ['tipo_mando', 'Tipo de mando', 'tipo_mando'],
  ['patron_topico_mando', 'Patrón tópico de mando', 'text'], ['topico_mando_unico', 'Tópico de mando único', 'text'],
  ['topico_imu', 'Tópico IMU', 'text'], ['qos_estado_best_effort', 'QoS best effort (micro-ROS)', 'bool'],
  ['usar_stamp_medicion', 'Usar stamp de la medición', 'bool'],
];
function campoPlat(id, tipo, valor, opciones) {
  let i;
  if (tipo === 'bool') { i = el('input', { type: 'checkbox', id }); i.checked = !!valor; }
  else if (opciones) {
    i = el('select', { id });
    for (const o of opciones) i.appendChild(el('option', { value: String(o), text: String(o) }));
    i.value = String(valor);
  } else if (tipo === 'num') { i = el('input', { type: 'number', step: '0.0001', id }); i.value = numTexto(valor, 4); }
  else { i = el('input', { type: 'text', id }); i.value = valor ?? ''; }
  i.dataset.original = tipo === 'bool' ? String(!!valor) : i.value;
  const marcar = () => i.classList.toggle('editado', valorCampo(i) !== i.dataset.original);
  i.addEventListener('input', marcar); i.addEventListener('change', marcar);
  return i;
}
function valorCampo(i) { return i.type === 'checkbox' ? String(i.checked) : i.value; }
function platEditada() { return $$('#plat-interfaz .editado, #tabla-plataforma .editado').length > 0; }
function pintarPlataforma(cfg, forzar = false) {
  insignia('b-plat-conf', cfg.plataforma, cfg.plataforma === 'real' ? 'aviso' : 'ok');
  const ar = cfg.archivos;
  $('plat-archivos').textContent = `Perfil del brazo:  ${ar.perfil}\nPlataforma:        ${ar.plataforma}\n`
    + `Ajustes guardados: ${ar.ajustes}${ar.ajustes_cargados ? '' : '  (todavía no existe: arranca con valores de fábrica)'}`
    + (ar.ajustes_cargados && ar.ajustes_cargados !== ar.ajustes ? `\nCargado al arrancar: ${ar.ajustes_cargados}` : '');
  if (platEditada() && !forzar) return;          // no pisar lo que se está editando
  const fi = $('plat-interfaz'); fi.innerHTML = '';
  for (const [k, txt, tipo] of CAMPOS_INTERFAZ) {
    const ops = cfg.opciones[tipo] || null;   // listas: tipo_mando, tipo_estado, unidad_estado
    const i = campoPlat(`pi-${k}`, ops ? 'text' : tipo, cfg.interfaz[k], ops);
    fi.appendChild(tipo === 'bool' ? el('label', { class: 'chk' }, [i, txt]) : el('label', {}, [txt, i]));
  }
  const tb = $('tabla-plataforma').querySelector('tbody'); tb.innerHTML = '';
  for (const a of cfg.articulaciones) {
    const id = (k) => `pa-${a.nombre}-${k}`;
    tb.appendChild(el('tr', { class: a.estado === 'activa' ? '' : 'inactiva' }, [
      el('td', { text: a.nombre }), el('td', { text: a.estado }), el('td', { text: a.mando }),
      el('td', {}, [campoPlat(id('signo'), 'num', a.signo, ['1', '-1'])]),
      el('td', {}, [campoPlat(id('encoder'), 'text', a.encoder, cfg.opciones.encoder)]),
      el('td', {}, [campoPlat(id('offset_absoluto'), 'num', a.offset_absoluto)]),
      el('td', {}, [campoPlat(id('postura_encendido_urdf'), 'num', a.postura_encendido_urdf)]),
      el('td', {}, [campoPlat(id('nombre_en_estado'), 'text', a.nombre_en_estado)]),
      el('td', {}, [campoPlat(id('nombre_en_mando'), 'text', a.nombre_en_mando)]),
      el('td', {}, [campoPlat(id('unidad_posicion'), 'text', a.unidad_posicion, cfg.opciones.unidad_posicion)]),
    ]));
  }
  for (const a of cfg.articulaciones) {
    const s = $(`pa-${a.nombre}-signo`); s.value = a.signo < 0 ? '-1' : '1'; s.dataset.original = s.value;
  }
}
async function guardarPlataforma(reiniciar) {
  const cfg = S.config; if (!cfg) return;
  const datos = { interfaz: {}, articulaciones: {} };
  for (const [k] of CAMPOS_INTERFAZ) {
    const i = $(`pi-${k}`); if (valorCampo(i) === i.dataset.original) continue;
    datos.interfaz[k] = i.type === 'checkbox' ? i.checked : i.value;
  }
  for (const a of cfg.articulaciones) {
    for (const k of ['signo', 'encoder', 'offset_absoluto', 'postura_encendido_urdf', 'nombre_en_estado', 'nombre_en_mando', 'unidad_posicion']) {
      const i = $(`pa-${a.nombre}-${k}`); if (valorCampo(i) === i.dataset.original) continue;
      const v = ['signo', 'offset_absoluto', 'postura_encendido_urdf'].includes(k) ? Number(i.value) : i.value;
      (datos.articulaciones[a.nombre] = datos.articulaciones[a.nombre] || {})[k] = v;
    }
  }
  if (!Object.keys(datos.interfaz).length && !Object.keys(datos.articulaciones).length) { toast('No hay cambios en la plataforma', true); return; }
  const r = await comando('guardar_plataforma', { datos, reiniciar });
  if (r.ok) {
    S.clave = '';
    const c = await comando('config_leer', {}, true);
    if (c.ok && c.config) { pintarConfig(c.config); pintarPlataforma(c.config, true); }
  }
}
function estadosTexto() { return S.estado.nombres_perfil.map((n) => `${n}=${$(`est-${n}`).value}`).join(','); }

// ------------------------------------------------------------ guardar / restaurar (botones repetidos en varias pestañas)
async function guardar(incluirEstados = false) {
  const r = await comando('guardar', { incluir_estados: incluirEstados });
  if (r.ok) leerConfig();
}
async function restaurar(fabrica) {
  const txt = fabrica ? '¿Cargar los valores de fábrica (perfil + plataforma)? No se borra lo guardado: si no te gustan, usa "Volver a las guardadas".'
    : '¿Descartar los cambios sin guardar (ganancias, límites, seguridad) y volver a lo último que guardaste?';
  if (!confirm(txt)) return;
  const r = await comando(fabrica ? 'restaurar_fabrica' : 'restaurar_guardadas');
  if (r.ok) { S.sucias.clear(); S.analisis = {}; leerConfig(); }
}

// ------------------------------------------------------------ enlazar
function enlazar() {
  for (const b of $$('#nav-vistas .pp')) b.onclick = () => fijarVista(b.dataset.vista);
  window.addEventListener('hashchange', () => fijarVista(location.hash.slice(1)));
  $('btn-paro').onclick = () => comando('paro');
  $('btn-liberar').onclick = () => { if (confirm('¿Liberar el paro de emergencia? El control queda deshabilitado.')) comando('liberar'); };
  $('btn-habilitar').onclick = () => comando('habilitar');
  $('btn-deshabilitar').onclick = () => comando('deshabilitar');
  for (const b of $$('[data-detener]')) b.onclick = () => comando('detener');
  for (const b of $$('[data-guardar]')) b.onclick = () => guardar(false);
  for (const b of $$('[data-restaurar]')) b.onclick = () => restaurar(false);
  for (const b of $$('[data-fabrica]')) b.onclick = () => restaurar(true);

  // Inicio
  $('btn-mover').onclick = moverTodas;
  $('btn-cero').onclick = () => {
    const pos = {}; S.estado.nombres.forEach((n) => { pos[n] = 0; });
    comando('mover', Object.assign({ posiciones_deg: pos }, ritmo()));
  };
  $('btn-set0').onclick = () => {
    if (confirm('La postura actual pasa a ser el cero (0°) de todas las articulaciones. ¿Continuar?')) comando('fijar_cero');
  };
  const modoGuardado = leerLocal('modo-mover', null);
  if (['velocidad', 'tiempo'].includes(modoGuardado)) fijarModoMov(modoGuardado, false);
  else { fijarModoMov('velocidad', false); S.modoMovAuto = true; }
  for (const b of $$('#pest-mover .pestana')) b.onclick = () => fijarModoMov(b.dataset.modo);
  for (const i of ['in-pct', 'in-dur']) $(i).addEventListener('input', () => S.sucias.add(i));
  $('btn-pausa').onclick = (ev) => { S.pausa = !S.pausa; ev.target.textContent = S.pausa ? 'Reanudar' : 'Pausar'; };

  // Gráficas
  $('btn-probar').onclick = () => {
    const d = { velocidad_pct: Number($('pr-pct').value), puntos: Number($('pr-puntos').value),
      espera_s: Number($('pr-espera').value), amplitud_deg: Number($('pr-amp').value), semilla: Number($('pr-semilla').value) };
    if (!confirm(`La prueba moverá todas las articulaciones ±${d.amplitud_deg}° (dentro de sus límites) a ${d.velocidad_pct} %, ${d.puntos} posiciones con ${d.espera_s} s de espera, y regresará a cero. Revisa que no haya obstáculos. ¿Iniciar?`)) return;
    comando('probar', { datos: d });
  };
  $('btn-ise-cero').onclick = () => comando('reiniciar_ise');
  $('chk-g-ise').onchange = () => { guardarLocal('g-ise', $('chk-g-ise').checked); if (S.estado && S.estado.nombres) construirRejillaGraf(S.estado); };
  $('chk-g-limites').onchange = () => guardarLocal('g-limites', $('chk-g-limites').checked);
  $('chk-g-ise').checked = leerLocal('g-ise', false);
  $('chk-g-limites').checked = leerLocal('g-limites', true);
  $('btn-pausa-g').onclick = (ev) => { S.pausaG = !S.pausaG; ev.target.textContent = S.pausaG ? 'Reanudar' : 'Pausar'; };
  for (const [id, k] of [['pr-pct', 'pr-pct'], ['pr-puntos', 'pr-puntos'], ['pr-espera', 'pr-espera'], ['pr-amp', 'pr-amp'], ['pr-semilla', 'pr-semilla']]) {
    const v = leerLocal(k, null); if (v !== null) $(id).value = v;
    $(id).addEventListener('change', () => guardarLocal(k, $(id).value));
  }

  // Ganancias
  for (const b of $$('#seg-pred button')) b.onclick = () => comando('parametros', { parametros: { 'sintonia.predeterminada': b.dataset.pred } });
  $('btn-autotune').onclick = () => {
    const arts = S.estado.nombres.filter((n) => $(`at-${n}`) && $(`at-${n}`).checked);
    if (!arts.length) { toast('Elige al menos una articulación', true); return; }
    if (!confirm(`El autotuning moverá ${arts.join(', ')} en 3 posturas. Revisa que no haya obstáculos. ¿Iniciar?`)) return;
    comando('autotune', { articulaciones: arts, aplicar: $('at-aplicar').checked, guardar: $('at-guardar').checked });
  };
  $('btn-cancelar-at').onclick = () => comando('cancelar_autotune');

  // Límites
  $('lim-global').onchange = async (ev) => {
    const v = ev.target.checked;
    if (!v && !confirm('Se apagan TODOS los límites de velocidad y de posición (la corriente sigue limitada). ¿Continuar?')) { ev.target.checked = true; return; }
    const r = await comando('parametros', { parametros: { 'limites.habilitados': v } });
    if (!r.ok) ev.target.checked = !v;
  };
  for (const i of ['mv-vel', 'mv-pct', 'mv-dur', 'mv-modo']) $(i).addEventListener('input', () => S.sucias.add(i));
  $('btn-mv').onclick = async () => {
    const r = await comando('parametros', { parametros: {
      'trayectoria.velocidad_movimiento': Number($('mv-vel').value || 0), 'trayectoria.modo': $('mv-modo').value,
      velocidad_pct_defecto: Number($('mv-pct').value), 'trayectoria.duracion_defecto': Number($('mv-dur').value) } });
    if (r.ok) { marcarLimpio(['mv-']); S.pctIni = false; }
  };
  for (const d of $$('details.plegable-det')) {
    const k = 'det-' + d.dataset.clave; const v = leerLocal(k, null);
    if (v !== null) d.open = v;
    d.addEventListener('toggle', () => guardarLocal(k, d.open));
  }

  // Configuración
  $('btn-perfil').onclick = () => {
    if (!confirm('Aplicar el perfil reinicia el control y fija el cero en la postura actual. ¿Continuar?')) return;
    comando('perfil', { brazo: $('sel-brazo').value === S.estado.brazo ? '' : $('sel-brazo').value, montadas: 0, estados: estadosTexto() });
    S.clave = '';
  };
  $('btn-guardar-estados').onclick = () => guardar(true);
  $('btn-shaper').onclick = async () => {
    const r = await comando('parametros', { parametros: {
      'shaper.tipo': $('sh-tipo').value, 'shaper.frecuencia_hz': Number($('sh-f').value),
      'shaper.amortiguamiento': Number($('sh-z').value) } });
    if (r.ok) ['sh-tipo', 'sh-f', 'sh-z'].forEach((i) => S.sucias.delete(i));
  };
  for (const i of ['sh-tipo', 'sh-f', 'sh-z']) $(i).addEventListener('input', () => S.sucias.add(i));
  $('btn-modo').onclick = async () => { const r = await comando('estimar_modo'); $('salida-modo').textContent = r.mensaje || ''; };
  $('btn-plat-recargar').onclick = async () => {
    const c = await comando('config_leer', {}, true);
    if (c.ok && c.config) { pintarConfig(c.config); pintarPlataforma(c.config, true); }
  };
  $('btn-plat-guardar').onclick = () => guardarPlataforma(false);
  $('btn-plat-reiniciar').onclick = () => {
    if (!confirm('Se guardan los cambios y se REINICIA el control (queda deshabilitado). ¿Continuar?')) return;
    guardarPlataforma(true);
  };

  document.addEventListener('keydown', (ev) => {
    if (ev.code === 'Space' && !['INPUT', 'SELECT', 'TEXTAREA'].includes(document.activeElement.tagName)) {
      ev.preventDefault(); comando('paro');
    }
  });
  window.addEventListener('resize', ajustarNav);
  ajustarNav();
  fijarVista(location.hash.slice(1) || leerLocal('vista', 'inicio'));
}

// ------------------------------------------------------------ arranque
function conectar() {
  const es = new EventSource('/api/stream');
  es.onmessage = (m) => { try { actualizar(JSON.parse(m.data)); } catch (e) { console.error(e); } };
  es.onerror = () => { insignia('b-conexion', 'reconectando…', 'malo'); };
}
setInterval(() => { fetch('/api/heartbeat', { method: 'POST', body: '{}' }).catch(() => {}); }, 200);
setInterval(redibujar, 100);
enlazar();
conectar();

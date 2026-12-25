// Draws the die on one canvas, and only when something changes. Pixels come from tiles made
// by build/tiles.py, block membership from the files made by build/cells.py.

const PROTOCOLS = {
  uart: { name: "UART", rate: "1 Mb/s", uses: ["sm0", "sm0-program", "sm1", "sm1-program"],
    roles: { sm0: "receives", "sm0-program": "8 of 32 words", sm1: "transmits", "sm1-program": "6 of 32 words" } },
  spi: { name: "SPI", rate: "5 MHz", uses: ["sm0", "sm0-program"],
    roles: { sm0: "controller", "sm0-program": "14 of 32 words" } },
  i2c: { name: "I²C", rate: "400 kHz", uses: ["sm0", "sm0-program"],
    roles: { sm0: "controller", "sm0-program": "29 of 32 words" } },
  ps2: { name: "PS/2", rate: "Keyboard input", uses: ["sm0", "sm0-program"],
    roles: { sm0: "receives", "sm0-program": "21 of 32 words" } },
  bridge: { name: "UART to SPI", rate: "1 Mb/s to 2.5 MHz",
    uses: ["sm0", "sm0-program", "sm1", "sm1-program", "sm2", "sm2-program", "dma-b", "sram0", "mem"],
    roles: { sm0: "UART in", "sm0-program": "8 of 32 words", sm1: "SPI out", "sm1-program": "14 of 32 words",
      sm2: "times SPI edges", "sm2-program": "18 of 32 words", sram0: "timestamps" } },
  usb: { name: "USB device", rate: "1.5 Mb/s",
    uses: ["sm0", "sm0-program", "sm1-program", "sm2", "sm2-program", "sm3-program", "dma-a", "dma-b", "sram0", "mem"],
    roles: { sm0: "packets", "sm0-program": "words 0–31", "sm1-program": "SM0 words 32–63",
      sm2: "bus timing", "sm2-program": "words 0–31", "sm3-program": "SM2 words 32–63", sram0: "requests and replies" } },
  ethernet: { name: "10BASE-T", rate: "10 Mb/s",
    uses: ["sm0", "sm0-program", "mrx", "crc32", "dma-a", "sram0", "mem"],
    roles: { sm0: "transmits", "sm0-program": "32 of 32 words", crc32: "frame check", sram0: "frames" } },
  can: { name: "CAN 2.0", rate: "1 Mb/s",
    uses: ["sm0", "sm0-program", "sm1-program", "sm2", "sm2-program", "sm3", "sm3-program", "dma-a", "dma-b", "sram0", "mem"],
    roles: { sm0: "transmits", "sm0-program": "words 0–31", "sm1-program": "SM0 words 32–63", sm2: "bus timing",
      "sm2-program": "7 of 32 words", sm3: "checks frames", "sm3-program": "32 of 32 words", sram0: "frames" } },
};
const ALWAYS = ["spi", "pins"];         // the host port and pads serve every protocol

const BLOCKS = {
  sm0: ["SM0 engine", "#dc5f3c"], "sm0-program": ["SM0 program", "#f0a184"],
  sm1: ["SM1 engine", "#dba02c"], "sm1-program": ["SM1 program", "#efcf82"],
  sm2: ["SM2 engine", "#3b7dc0"], "sm2-program": ["SM2 program", "#8fbbe4"],
  sm3: ["SM3 engine", "#7d59b0"], "sm3-program": ["SM3 program", "#b7a0da"],
  sram0: ["Packet SRAM", "#4f7f8c"], sram1: ["Capture SRAM", "#6d9a63"],
  "dma-a": ["DMA A", "#cf5f8a"], "dma-b": ["DMA B", "#9c3f68"], crc32: ["CRC-32", "#dd93b6"],
  mrx: ["10BASE-T receiver", "#2fa39c"], la: ["Logic analyzer", "#4a9a56"],
  mem: ["Memory control", "#8ba0a4"], spi: ["Host SPI", "#e0d9c4"], pins: ["Pins and registers", "#b3aa94"],
  clock: ["Clock tree", "#ffffff"],
};
const LEGEND = ["sm0", "sm1", "sm2", "sm3", "sram0", "sram1", "dma-a", "dma-b", "crc32", "mrx", "la", "mem", "spi", "pins", "clock"];
const VIEWS = ["wiring", "cells", "transistors"];

const MAX_TILES = 72;                   // about 1 MB each once decoded
const MAX_LOADS = 6;
const MAX_ZOOM = 24;                    // CSS pixels per micron
const CELL_ZOOM = 1.6;                  // from here on, blocks are drawn cell by cell
const INK = "15,23,28";

const $ = selector => document.querySelector(selector);
const canvas = $("#die"), ctx = canvas.getContext("2d", { alpha: false });
const readout = $("#readout");
const still = matchMedia("(prefers-reduced-motion: reduce)");
const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));

let info, tileInfo, DW, DH, names;      // die size in microns, block names by index
let area, cells;                        // block per square micron, and every placed cell
let width = 0, height = 0, dpr = 1;
let cam = { x: 0, y: 0, k: 1 };         // center in microns, CSS pixels per micron
let view = "wiring", protocol = null, block = null, hover = null;
let tint, frame = 0, flight = null, fade = null;
const base = {}, tiles = new Map(), loading = new Map();

// ---------------------------------------------------------------- drawing

function redraw() { frame ||= requestAnimationFrame(draw); }

function draw(now) {
  frame = 0;
  if (!info || !width) return;
  if (flight) stepFlight(now);
  const s = cam.k * dpr;
  const ox = canvas.width / 2 - cam.x * s, oy = canvas.height / 2 - cam.y * s;
  ctx.setTransform(1, 0, 0, 1, 0, 0);
  ctx.globalAlpha = 1;
  ctx.fillStyle = paper;
  ctx.fillRect(0, 0, canvas.width, canvas.height);
  ctx.fillStyle = "#1b2a33";
  ctx.fillRect(ox, oy, DW * s, DH * s);
  ctx.imageSmoothingEnabled = true;
  ctx.imageSmoothingQuality = "low";    // tiles are already close to screen size
  drawTiles(s, ox, oy);
  drawBlocks(s, ox, oy);
  drawLabels(s, ox, oy);
  if (fade) {
    const left = 1 - (now - fade.start) / 260;
    if (left > 0) { ctx.globalAlpha = left; ctx.drawImage(fade.image, 0, 0); ctx.globalAlpha = 1; redraw(); }
    else { fade.image.width = 0; fade = null; }
  }
  drawScale();
  if (flight) redraw();
}

function visible() {
  const hw = width / 2 / cam.k, hh = height / 2 / cam.k;
  return [clamp(cam.x - hw, 0, DW), clamp(cam.y - hh, 0, DH), clamp(cam.x + hw, 0, DW), clamp(cam.y + hh, 0, DH)];
}

// Each square of the grid is painted once: with its own tile, or with the sharpest coarser
// image on hand until that tile arrives.
function drawTiles(s, ox, oy) {
  const { tile, levels, scale } = tileInfo;
  const level = clamp(Math.round(Math.log2(s / scale) + levels - 1), 0, levels - 1);
  const span = tile * 2 ** (levels - 1 - level) / scale;
  const [x0, y0, x1, y1] = visible();
  const wanted = [];
  for (let row = Math.floor(y0 / span); row * span < y1; row++)
    for (let col = Math.floor(x0 / span); col * span < x1; col++) {
      const key = `${view}/${level}/${col}_${row}`;
      let image = tiles.get(key), left = col * span, top = row * span, density = tile / span;
      if (image) {
        tiles.delete(key);              // keep the most recently used at the end
        tiles.set(key, image);
      } else {
        wanted.push([Math.hypot(left + span / 2 - cam.x, top + span / 2 - cam.y), key]);
        for (let up = 1; !image && up <= level; up++) {
          image = tiles.get(`${view}/${level - up}/${col >> up}_${row >> up}`);
          if (image) { density /= 2 ** up; left = (col >> up) * span * 2 ** up; top = (row >> up) * span * 2 ** up; }
        }
        if (!image) { image = base[view]; left = top = 0; density = image?.width / DW; }
        if (!image) continue;
      }
      const wx = col * span, wy = row * span, ex = Math.min(wx + span, DW), ey = Math.min(wy + span, DH);
      const x = Math.round(ox + wx * s), y = Math.round(oy + wy * s);
      ctx.drawImage(image, (wx - left) * density, (wy - top) * density, (ex - wx) * density, (ey - wy) * density,
        x, y, Math.round(ox + ex * s) - x, Math.round(oy + ey * s) - y);
    }
  if (!flight) load(wanted.sort((a, b) => a[0] - b[0]).map(w => w[1]));
}

function load(wanted) {
  const keep = new Set(wanted);
  for (const [key, control] of loading) if (!keep.has(key)) { control.abort(); loading.delete(key); }
  for (const key of wanted) {
    if (loading.size >= MAX_LOADS) return;
    if (loading.has(key)) continue;
    const control = new AbortController();
    loading.set(key, control);
    fetch(`tiles/${key}.webp`, { signal: control.signal })
      .then(r => r.ok ? r.blob() : Promise.reject(r.status)).then(createImageBitmap)
      .then(image => {
        if (control.signal.aborted) return image.close();
        tiles.set(key, image);
        for (const [old, stale] of tiles) {
          if (tiles.size <= MAX_TILES) break;
          stale.close();
          tiles.delete(old);
        }
        loading.delete(key);
        redraw();
      }).catch(() => {                  // aborted, or the network failed: retry on the next draw
        if (loading.get(key) === control) loading.delete(key);
      });
  }
}

function chosen() {
  if (protocol) return new Set([...PROTOCOLS[protocol].uses, ...ALWAYS]);
  if (block) return new Set([block, `${block}-program`]);
  return null;
}

function buildTint() {
  const on = chosen(), n = names.length;
  const table = names.map((name, i) => {
    const c = BLOCKS[name][1], rgb = [1, 3, 5].map(j => parseInt(c.slice(j, j + 2), 16));
    return !on ? [...rgb, 168] : on.has(name) ? [...rgb, 205] : [15, 23, 28, 190];
  });
  const image = new ImageData(area.width, area.height), out = image.data, map = area.data, w = area.width;
  for (let i = 0, p = 0; i < map.length; i++, p += 4) {
    const b = map[i], c = table[b];
    const edge = b !== map[i + 1] || b !== map[i + w];
    out[p] = edge ? 15 : c[0]; out[p + 1] = edge ? 23 : c[1]; out[p + 2] = edge ? 28 : c[2];
    out[p + 3] = edge ? 200 : c[3];
  }
  tint.getContext("2d").putImageData(image, 0, 0);
}

function drawBlocks(s, ox, oy) {
  const on = chosen(), near = cells ? clamp(cam.k / CELL_ZOOM - 1, 0, 1) : 0;
  if (near < 1) {
    ctx.globalAlpha = (1 - near) * (on || cam.k < 1 ? 1 : clamp(1.35 - .35 * cam.k, .45, 1));
    ctx.drawImage(tint, ox, oy, DW * s, DH * s);
    ctx.globalAlpha = 1;
  }
  if (!cells || (near === 0 && block !== "clock")) return;
  const [x0, y0, x1, y1] = visible(), min = block === "clock" ? 2.5 * dpr : 0;
  const paths = new Map(), mask = new Path2D();
  mask.rect(ox + x0 * s, oy + y0 * s, (x1 - x0) * s, (y1 - y0) * s);
  const add = (b, x, y, w, h) => {
    if (on ? !on.has(names[b]) : names[b] === "clock") return;
    if (!paths.has(b)) paths.set(b, new Path2D());
    paths.get(b).rect(x, y, w, h);
    mask.rect(x, y, w, h);
  };
  eachCell(x0, y0, x1, y1, i => {
    if (near === 0 && names[cells.block[i]] !== "clock") return;
    add(cells.block[i], ox + cells.x[i] * info.site * s, oy + (DH - (cells.y[i] + 1) * info.row) * s,
      Math.max(min, cells.w[i] * info.site * s), Math.max(min, info.row * s));
  });
  for (const [name, [a, b, c, d]] of Object.entries(info.srams))
    add(names.indexOf(name), ox + a * s, oy + (DH - d) * s, (c - a) * s, (d - b) * s);
  if (on && near) { ctx.fillStyle = `rgba(${INK},${.66 * near})`; ctx.fill(mask, "evenodd"); }
  for (const [b, path] of paths) {
    if (names[b] === "clock") ctx.globalAlpha = .95 - .6 * near;
    else ctx.globalAlpha = near * (on ? clamp(.42 - .02 * cam.k, .14, .34) : clamp(.42 - .04 * cam.k, 0, .3));
    ctx.fillStyle = BLOCKS[names[b]][1];
    ctx.fill(path);
  }
  ctx.globalAlpha = 1;
  if (hover?.cell !== undefined) {
    const i = hover.cell;
    ctx.strokeStyle = "#fff";
    ctx.lineWidth = 2 * dpr;
    ctx.strokeRect(ox + cells.x[i] * info.site * s, oy + (DH - (cells.y[i] + 1) * info.row) * s,
      cells.w[i] * info.site * s, info.row * s);
  }
}

function eachCell(x0, y0, x1, y1, visit) {
  const lo = Math.max(0, Math.floor((DH - y1) / info.row) - 1), hi = Math.min(cells.rows.length - 2, Math.ceil((DH - y0) / info.row));
  const from = x0 / info.site - 64, to = x1 / info.site;
  for (let row = lo; row <= hi; row++) {
    let a = cells.rows[row], b = cells.rows[row + 1];
    const end = b;
    while (a < b) { const m = a + b >> 1; cells.x[m] < from ? a = m + 1 : b = m; }
    for (; a < end && cells.x[a] < to; a++) if (cells.x[a] + cells.w[a] > from + 64) visit(a);
  }
}

function drawLabels(s, ox, oy) {
  if (cam.k > 5) return;
  const on = chosen(), roles = protocol ? PROTOCOLS[protocol].roles : {};
  const small = width < 700, size = (small ? 12 : 15) * dpr, taken = [];
  ctx.textAlign = "center";
  ctx.textBaseline = "middle";
  ctx.lineJoin = "round";
  for (const name of Object.keys(BLOCKS)) {
    const spot = info.labels[name];
    if (!spot || (on && !on.has(name)) || (protocol && ALWAYS.includes(name))) continue;
    const lines = [small ? BLOCKS[name][0].replace(" engine", "") : BLOCKS[name][0]];
    if (roles[name]) lines.push(roles[name]);
    ctx.font = `600 ${size}px "Instrument Sans", sans-serif`;
    let w = ctx.measureText(lines[0]).width;
    if (lines[1]) { ctx.font = `500 ${size * .87}px "Instrument Sans", sans-serif`; w = Math.max(w, ctx.measureText(lines[1]).width); }
    const room = 2 * spot[2] * s * (name.startsWith("sram") ? 2 : 1.25);
    if (w > room && !(on && !small)) continue;
    const h = size * 1.2 * lines.length, pad = w / 2 + 6 * dpr;
    const x = clamp(ox + spot[0] * s, ox + pad, ox + DW * s - pad);
    let y = oy + spot[1] * s;
    const clash = () => taken.find(t => Math.abs(t[0] - x) < (t[2] + w) / 2 + 6 * dpr && Math.abs(t[1] - y) < (t[3] + h) / 2 + 2 * dpr);
    const hit = clash();
    if (hit) { y = hit[1] + (hit[3] + h) / 2 + 4 * dpr; if (clash()) continue; }
    taken.push([x, y, w, h]);
    lines.forEach((line, i) => {
      ctx.font = `${i ? 500 : 600} ${size * (i ? .87 : 1)}px "Instrument Sans", sans-serif`;
      const ly = y + (i - (lines.length - 1) / 2) * size * 1.2;
      ctx.lineWidth = 3 * dpr;
      ctx.strokeStyle = `rgba(${INK},.5)`;
      ctx.strokeText(line, x, ly);
      ctx.fillStyle = "#fff";
      ctx.fillText(line, x, ly);
    });
  }
}

let scaleText = "";
function drawScale() {
  const target = 120 / cam.k, p = 10 ** Math.floor(Math.log10(target));
  const length = p * (target / p >= 5 ? 5 : target / p >= 2 ? 2 : 1);
  const el = $("#scale"), text = length >= 1 ? `${length} µm` : `${Math.round(length * 1000)} nm`;
  el.style.width = `${length * cam.k}px`;
  if (text !== scaleText) el.firstElementChild.textContent = scaleText = text;
}

// ---------------------------------------------------------------- camera

const fitZoom = () => Math.min((width - (width < 700 ? 20 : 48)) / DW, (height - 32) / DH);
const fitted = () => ({ x: DW / 2, y: DH / 2, k: fitZoom() });

function settle(c) {
  c.k = clamp(c.k, fitZoom(), MAX_ZOOM);
  const f = fitted(), hw = width / 2 / c.k, hh = height / 2 / c.k;
  c.x = hw * 2 >= DW ? f.x : clamp(c.x, hw - 40 / c.k, DW - hw + 40 / c.k);
  c.y = hh * 2 >= DH ? f.y : clamp(c.y, hh - 40 / c.k, DH - hh + 40 / c.k);
  return c;
}

function moveTo(c) {
  flight = null;
  if (fade) { fade.image.width = 0; fade = null; }
  cam = settle(c);
  redraw();
}

function zoomed(factor, px, py) {
  const k = clamp(cam.k * factor, fitZoom(), MAX_ZOOM), dx = px - width / 2, dy = py - height / 2;
  return { k, x: cam.x + dx / cam.k - dx / k, y: cam.y + dy / cam.k - dy / k };
}

function flyTo(target) {
  target = settle({ ...target });
  point(null);
  if (still.matches) return moveTo(target);
  if (fade) { fade.image.width = 0; fade = null; }
  flight = { from: { ...cam }, to: target, start: performance.now(), ms: 420 };
  redraw();
}

function stepFlight(now) {
  const t = clamp((now - flight.start) / flight.ms, 0, 1), e = 1 - (1 - t) ** 3, { from: a, to: b } = flight;
  const k = a.k * (b.k / a.k) ** e;     // zoom evenly, and keep the path straight while doing it
  const m = Math.abs(b.k - a.k) < 1e-6 ? e : (1 / a.k - 1 / k) / (1 / a.k - 1 / b.k);
  cam = { k, x: a.x + (b.x - a.x) * m, y: a.y + (b.y - a.y) * m };
  if (t === 1) { cam = b; flight = null; }
}

// ---------------------------------------------------------------- choices

function change(apply) {
  if (!still.matches && !flight && width && info) {
    const image = fade?.image ?? document.createElement("canvas");
    image.width = canvas.width;
    image.height = canvas.height;
    image.getContext("2d").drawImage(canvas, 0, 0);
    fade = { image, start: performance.now() };
  }
  apply();
  buildTint();
  sync();
  redraw();
}

function setView(next) {
  if (next === view) return;
  change(() => { view = next; });
  loadBase(next);
}

function setProtocol(next) { change(() => { protocol = protocol === next ? null : next; block = null; }); }
function setBlock(next) { change(() => { block = block === next ? null : next; protocol = null; }); }

function sync() {
  const used = protocol && new Set([...PROTOCOLS[protocol].uses, ...ALWAYS]);
  for (const b of document.querySelectorAll("[data-view]")) b.setAttribute("aria-pressed", b.dataset.view === view);
  for (const b of document.querySelectorAll("[data-protocol]")) b.setAttribute("aria-pressed", b.dataset.protocol === protocol);
  for (const b of document.querySelectorAll("[data-block]")) {
    b.setAttribute("aria-pressed", b.dataset.block === block);
    const own = !used || used.has(b.dataset.block), lent = !own && used.has(`${b.dataset.block}-program`);
    b.classList.toggle("idle", !own && !lent);
    b.classList.toggle("lent", lent);    // a paired engine gives up only its program memory
  }
  const hash = [protocol ?? block, view === "wiring" ? null : view].filter(Boolean).join("/");
  history.replaceState(null, "", hash ? `#${hash}` : location.pathname + location.search);
}

function readHash() {
  const parts = location.hash.slice(1).split("/");
  view = parts.find(p => VIEWS.includes(p)) ?? "wiring";
  protocol = parts.find(p => Object.hasOwn(PROTOCOLS, p)) ?? null;
  block = protocol ? null : parts.find(p => LEGEND.includes(p)) ?? null;
}

// ---------------------------------------------------------------- pointing at things

function under(px, py) {
  const x = cam.x + (px - width / 2) / cam.k, y = cam.y + (py - height / 2) / cam.k;
  if (x < 0 || y < 0 || x >= DW || y >= DH) return null;
  const from = area.data[Math.min(Math.floor(y), area.height - 1) * area.width + Math.min(Math.floor(x), area.width - 1)];
  if (!cells || cam.k < CELL_ZOOM * 2 || names[from].startsWith("sram")) return { block: names[from] };
  let found = null;
  eachCell(x, y, x, y, i => {
    const left = cells.x[i] * info.site, top = DH - (cells.y[i] + 1) * info.row;
    if (x >= left && x < left + cells.w[i] * info.site && y >= top && y < top + info.row) found = i;
  });
  return found === null ? null : { block: names[cells.block[found]], cell: found };
}

function point(px, py) {
  const next = px === null || !area ? null : under(px, py);
  if (next?.cell !== hover?.cell) redraw();
  hover = next;
  readout.hidden = !next;
  if (!next) return;
  const kind = next.cell === undefined ? "" : `, ${info.kinds[cells.kind[next.cell]]}`;
  readout.textContent = BLOCKS[next.block][0] + kind;
  const w = readout.offsetWidth;
  readout.style.transform = `translate(${clamp(px + 14, 4, width - w - 4)}px, ${py > height - 60 ? py - 38 : py + 16}px)`;
}

const pointers = new Map();
let pressed = null;
const at = e => { const r = canvas.getBoundingClientRect(); return [e.clientX - r.left, e.clientY - r.top]; };

canvas.addEventListener("pointerdown", e => {
  if (e.button) return;
  canvas.setPointerCapture(e.pointerId);
  pointers.set(e.pointerId, at(e));
  pressed = pointers.size === 1 ? { at: at(e), moved: false } : null;
});

canvas.addEventListener("pointermove", e => {
  const now = at(e), before = pointers.get(e.pointerId);
  if (!before) return point(...now);
  if (pressed && !pressed.moved && Math.hypot(now[0] - pressed.at[0], now[1] - pressed.at[1]) < 5) return;
  if (pressed) pressed.moved = true;
  canvas.classList.add("dragging");
  point(null);
  if (pointers.size === 1) {
    moveTo({ ...cam, x: cam.x - (now[0] - before[0]) / cam.k, y: cam.y - (now[1] - before[1]) / cam.k });
  } else {
    const other = [...pointers].find(([id]) => id !== e.pointerId)[1];
    const spread = (a, b) => Math.max(20, Math.hypot(a[0] - b[0], a[1] - b[1]));
    const mid = [(now[0] + other[0]) / 2, (now[1] + other[1]) / 2];
    const next = zoomed(spread(now, other) / spread(before, other), ...mid);
    moveTo({ ...next, x: next.x - (now[0] - before[0]) / 2 / next.k, y: next.y - (now[1] - before[1]) / 2 / next.k });
  }
  pointers.set(e.pointerId, now);
});

function release(e) {
  const tap = e.type === "pointerup" && pressed && !pressed.moved;
  pointers.delete(e.pointerId);
  pressed = null;
  if (!pointers.size) canvas.classList.remove("dragging");
  if (tap) point(...at(e));
}
canvas.addEventListener("pointerup", release);
canvas.addEventListener("pointercancel", release);
canvas.addEventListener("pointerleave", () => { if (!pointers.size) point(null); });
canvas.addEventListener("dblclick", e => flyTo(zoomed(3, ...at(e))));
canvas.addEventListener("wheel", e => {
  e.preventDefault();
  const step = e.deltaY * (e.deltaMode ? 30 : 1) * (e.ctrlKey ? .01 : .0022);
  moveTo(zoomed(Math.exp(-clamp(step, -.6, .6)), ...at(e)));
  point(...at(e));
}, { passive: false });

canvas.addEventListener("keydown", e => {
  if (e.ctrlKey || e.metaKey || e.altKey) return;
  const step = 90 / cam.k, moves = { ArrowLeft: [-step, 0], ArrowRight: [step, 0], ArrowUp: [0, -step], ArrowDown: [0, step] };
  if (moves[e.key]) point(null), moveTo({ ...cam, x: cam.x + moves[e.key][0], y: cam.y + moves[e.key][1] });
  else if (e.key === "+" || e.key === "=") flyTo(zoomed(1.8, width / 2, height / 2));
  else if (e.key === "-") flyTo(zoomed(1 / 1.8, width / 2, height / 2));
  else if (e.key === "0") flyTo(fitted());
  else return;
  e.preventDefault();
});

$("#views").addEventListener("click", e => { if (e.target.dataset.view) setView(e.target.dataset.view); });
$("#zoom").addEventListener("click", e => {
  const kind = e.target.dataset.zoom;
  if (kind) flyTo(kind === "fit" ? fitted() : zoomed(kind === "in" ? 2 : .5, width / 2, height / 2));
});

// ---------------------------------------------------------------- start

const need = (url, how) => fetch(url).then(r => r.ok ? r[how]() : Promise.reject(new Error(`${url}: ${r.status}`)));

async function loadBase(name) {
  if (base[name]) return;
  base[name] = await createImageBitmap(await need(`tiles/${name}.webp`, "blob"));
  redraw();
}

async function loadCells() {
  const packed = (await fetch("data/cells.bin.gz")).body.pipeThrough(new DecompressionStream("gzip"));
  const raw = await new Response(packed).arrayBuffer(), n = info.count;
  const part = i => new Uint8Array(raw, n * (2 + i), n);
  const loaded = { x: new Uint16Array(raw, 0, n), y: part(0), w: part(1), block: part(2), kind: part(3) };
  const rows = new Uint32Array(Math.ceil(DH / info.row) + 2);
  for (const y of loaded.y) rows[y + 1]++;
  for (let i = 1; i < rows.length; i++) rows[i] += rows[i - 1];
  cells = { ...loaded, rows };
  redraw();
}

function buildButtons() {
  $("#protocols .row").append(...Object.entries(PROTOCOLS).map(([id, p]) => {
    const b = document.createElement("button");
    b.dataset.protocol = id;
    b.innerHTML = "<b></b><span></span>";
    b.children[0].textContent = p.name;
    b.children[1].textContent = p.rate;
    b.addEventListener("click", () => setProtocol(id));
    return b;
  }));
  const count = name => info.cells[names.indexOf(name)] || 0;
  $("#blocks .row").append(...LEGEND.map(id => {
    const b = document.createElement("button"), total = count(id) + count(`${id}-program`);
    b.dataset.block = id;
    b.innerHTML = "<i></i><b style='font-weight:500'></b><span></span>";
    b.children[0].style.cssText = `--a:${BLOCKS[id][1]};--b:${(BLOCKS[`${id}-program`] ?? BLOCKS[id])[1]}`;
    b.children[1].textContent = BLOCKS[id][0];
    b.children[2].textContent = total ? `${total.toLocaleString("en-US")} cells` : "512 bytes";
    b.addEventListener("click", () => setBlock(id));
    return b;
  }));
}

let paper;
const readPaper = () => { paper = getComputedStyle(document.documentElement).getPropertyValue("--paper"); redraw(); };
matchMedia("(prefers-color-scheme: dark)").addEventListener("change", readPaper);
readPaper();

async function readArea() {
  const image = await createImageBitmap(await need("data/territory.png", "blob"), { colorSpaceConversion: "none" });
  const scratch = new OffscreenCanvas(image.width, image.height).getContext("2d", { willReadFrequently: true });
  scratch.drawImage(image, 0, 0);
  const rgba = scratch.getImageData(0, 0, image.width, image.height).data;
  const map = new Uint8Array(image.width * image.height);
  for (let i = 0; i < map.length; i++) map[i] = rgba[4 * i];
  return { data: map, width: image.width, height: image.height };
}

readHash();
[info, tileInfo, area] = await Promise.all([need("data/blocks.json", "json"), need("tiles.json", "json"), readArea()]);
[DW, DH] = info.die;
names = info.blocks;
for (const s of ["sram0", "sram1"]) { const [a, b, c, d] = info.srams[s]; info.labels[s] = [(a + c) / 2, DH - (b + d) / 2, (d - b) / 2]; }
tint = document.createElement("canvas");
tint.width = area.width;
tint.height = area.height;
buildButtons();
buildTint();
sync();
$("#model").href += `&model=${encodeURIComponent(new URL("tinytapeout.oas", location.href.split("#")[0]).href)}`;

let started = false;
new ResizeObserver(() => {
  const whole = !started || cam.k <= fitZoom() * 1.02;
  width = canvas.clientWidth;
  height = canvas.clientHeight;
  dpr = Math.min(devicePixelRatio || 1, 2);
  canvas.width = Math.round(width * dpr);
  canvas.height = Math.round(height * dpr);
  started = true;
  moveTo(whole ? fitted() : cam);
}).observe(canvas);

addEventListener("hashchange", () => { change(readHash); loadBase(view); });
document.fonts.load('600 15px "Instrument Sans"').then(redraw);
await loadBase(view);
(window.requestIdleCallback ?? setTimeout)(loadCells);

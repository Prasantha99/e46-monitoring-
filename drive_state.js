// Graph timeline for index.html + live.html (owner 22 Dec): crawling around under SLOW_KMH is "the useless range of the
// drive", so every slow stretch is squeezed into one thin band, "Stopped" or "Traffic", and real driving gets the width.
// Only the drawing changes: the recording and the CSV keep every sample.
const SLOW_KMH = 15, SLOW_MIN = 8;            // a stretch counts once it lasts 8 s (a slow corner stays on the graph)
const FAST_OK = 6;                            // up to 6 s above SLOW_KMH doesn't end it (stop-and-go)
const HOLE_S = 3, HOLE_SHOW = 1;              // holes in the recording are cut to 1 s, as before
const isHole = dt => dt > HOLE_S || dt < 0;   // a step back in time is a cut too: graph time only ever runs forward
const STATE_C = { Stopped: '#1fb5a3', Traffic: '#d8c21a' };
// Stopped = one standstill with little rolling; Traffic = several stops, or creeping along for more than 10 s.
const slowName = r => r.stops === 0 || r.stops > 1 || r.move > 10 ? 'Traffic' : 'Stopped';
// rows in time order, get(row) -> [seconds, km/h or null], show = widest a band may be (s). Pass the last result back in
// as c: only new rows are worked through. Returns { cs: graph time per row, bands: [{a, b, s, t0, t1}], rec: seconds recorded }.
function driveLayout(rows, get, show, c) {
  const n = rows.length;
  if (!c || !n || c.first !== rows[0] || c.show !== show || c.n > n) c = { first: rows[0], show, n: 0, cs: [], closed: [], bands: [], cur: null, from: 0, t: null, rec: 0 };
  const long = r => r.tb - r.ta >= SLOW_MIN;
  for (let i = c.n; i < n; i++) {
    const [t, v] = get(rows[i]), dt = c.t == null ? 0 : t - c.t, hole = isHole(dt), slow = v != null && v < SLOW_KMH;
    if (!hole) c.rec += dt;
    let r = c.cur;
    if (r && (hole || v == null || (!slow && t - r.tb > FAST_OK))) { if (long(r)) c.closed.push(r); r = c.cur = null; }
    if (slow) {
      if (!r) r = c.cur = { a: i, ta: t, b: i, tb: t, move: 0, stops: 0, zero: false };
      else if (v >= 0.5) r.move += dt;
      if (v < 0.5 && !r.zero) { r.zero = true; r.stops++; } else if (v >= 1) r.zero = false;
      r.b = i; r.tb = t;
    }
    c.t = t;
  }
  const runs = c.cur && long(c.cur) ? c.closed.concat(c.cur) : c.closed, cs = c.cs;
  let k = 0; while (k < runs.length && runs[k].b < c.from) k++;
  for (let i = c.from; i < n; i++) {                                    // graph time; redone only from the still-open stretch on
    while (k < runs.length && runs[k].b < i) k++;
    const t = get(rows[i])[0], r = runs[k];
    if (r && i > r.a && i <= r.b) cs[i] = cs[r.a] + (t - r.ta) * Math.min(1, show / (r.tb - r.ta));
    else { const dt = i ? t - get(rows[i - 1])[0] : 0; cs[i] = i ? cs[i - 1] + (isHole(dt) ? HOLE_SHOW : dt) : t; }
  }
  c.from = c.cur ? c.cur.a : n; c.n = n;
  c.bands = runs.map(r => ({ a: r.a, b: r.b, s: slowName(r), t0: cs[r.a], t1: cs[r.b] }));
  return c;
}
// The bands, drawn over the graph: solid tint, strip on top, name written upwards.
function drawBands(g, bands, X, left, top, h, bg) {
  g.save(); g.setLineDash([]); g.font = 'bold 11px system-ui, sans-serif'; g.textAlign = 'center'; g.textBaseline = 'middle';
  for (const b of bands) {
    const xa = Math.max(left, X(b.t0)), w = Math.max(2, X(b.t1) - xa); if (X(b.t1) < left) continue;
    g.fillStyle = bg; g.fillRect(xa, top, w, h);
    g.fillStyle = STATE_C[b.s] + '40'; g.fillRect(xa, top, w, h);
    g.fillStyle = STATE_C[b.s]; g.fillRect(xa, top, w, 4);
    if (w >= 11) { g.save(); g.translate(xa + w / 2 + 0.5, top + 2 + h / 2); g.rotate(-Math.PI / 2); g.fillText(b.s, 0, 0); g.restore(); }
  }
  g.restore();
}
const STATE_KEY = Object.entries(STATE_C).map(([s, c]) => `<span><i style="background:${c};height:10px"></i>${s}</span>`).join('');

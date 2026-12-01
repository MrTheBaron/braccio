/*
 * Toolpath and G-code engine for the browser CAM app.
 * Pure functions with no DOM access, so they run in the browser and in Node tests.
 * All lengths are millimetres. X right, Y up, Z0 = top of stock, negative Z cuts into it.
 */
(function (root, factory) {
  if (typeof module === 'object' && module.exports) module.exports = factory(require('clipper-lib'));
  else root.CamEngine = factory(root.ClipperLib);
})(typeof self !== 'undefined' ? self : this, function (CL) {
'use strict';
const SC = 1000; // clipper integer scale: 1 unit = 1 micron

/* ---------------- geometry ---------------- */
function arcN(r, ang) {
  if (r <= 1e-9) return 1;
  const tol = 0.01, a = 2 * Math.acos(Math.max(-1, 1 - tol / r));
  return Math.max(6, Math.min(360, Math.ceil(ang / a)));
}
function rectPts(s) {
  const { x, y, w, h } = s;
  const r = Math.max(0, Math.min(s.r || 0, w / 2, h / 2));
  if (r <= 1e-6) return [[x, y], [x + w, y], [x + w, y + h], [x, y + h]];
  const pts = [], n = arcN(r, Math.PI / 2);
  const cs = [[x + w - r, y + r, -90], [x + w - r, y + h - r, 0], [x + r, y + h - r, 90], [x + r, y + r, 180]];
  for (const [cx, cy, a0] of cs) for (let i = 0; i <= n; i++) {
    const a = (a0 + 90 * i / n) * Math.PI / 180; pts.push([cx + r * Math.cos(a), cy + r * Math.sin(a)]);
  }
  return pts;
}
function circlePts(s) {
  const n = arcN(s.r, Math.PI * 2), pts = [];
  for (let i = 0; i < n; i++) { const a = 2 * Math.PI * i / n; pts.push([s.cx + s.r * Math.cos(a), s.cy + s.r * Math.sin(a)]); }
  return pts;
}
function geometry(s, textFn) {
  switch (s.type) {
    case 'rect': return { closed: true, contours: [rectPts(s)] };
    case 'circle': return { closed: true, contours: [circlePts(s)] };
    case 'poly': return { closed: !!s.closed, contours: [s.pts.map(p => [p[0], p[1]])] };
    case 'text': return { closed: true, contours: textFn ? textFn(s) : [] };
    case 'path': return { closed: !!s.closed, contours: s.contours };
    case 'model': return { closed: true, contours: [[[s.x, s.y], [s.x + s.w, s.y], [s.x + s.w, s.y + s.h], [s.x, s.y + s.h]]] };
  }
  return { closed: false, contours: [] };
}
function bboxOf(contours) {
  let x0 = Infinity, y0 = Infinity, x1 = -Infinity, y1 = -Infinity;
  for (const c of contours) for (const [x, y] of c) { if (x < x0) x0 = x; if (y < y0) y0 = y; if (x > x1) x1 = x; if (y > y1) y1 = y; }
  return { x0, y0, x1, y1 };
}
function translate(s, dx, dy) {
  if (s.type === 'circle') { s.cx += dx; s.cy += dy; }
  else if (s.type === 'poly') s.pts = s.pts.map(p => [p[0] + dx, p[1] + dy]);
  else if (s.type === 'path') s.contours = s.contours.map(c => c.map(p => [p[0] + dx, p[1] + dy]));
  else { s.x += dx; s.y += dy; }
}


/* ---------------- bitmap tracing (used for text outlines) ---------------- */
function traceBitmap(fill, W, H) {
  const VW = W + 1, out = new Map();
  const add = (a, b) => { let l = out.get(a); if (!l) out.set(a, l = []); l.push(b); };
  const f = (x, y) => x >= 0 && y >= 0 && x < W && y < H && fill[y * W + x] === 1;
  const V = (x, y) => y * VW + x;
  for (let y = 0; y < H; y++) for (let x = 0; x < W; x++) {
    if (!fill[y * W + x]) continue;
    if (!f(x, y - 1)) add(V(x, y), V(x + 1, y));
    if (!f(x + 1, y)) add(V(x + 1, y), V(x + 1, y + 1));
    if (!f(x, y + 1)) add(V(x + 1, y + 1), V(x, y + 1));
    if (!f(x - 1, y)) add(V(x, y + 1), V(x, y));
  }
  const loops = [];
  for (const [start, list] of out) {
    while (list.length) {
      const pts = []; let cur = start, guard = 0;
      do {
        const l = out.get(cur); if (!l || !l.length) break;
        const nx = l.pop(); pts.push([cur % VW, Math.floor(cur / VW)]); cur = nx;
      } while (cur !== start && ++guard < 5e6);
      if (pts.length >= 3) loops.push(pts);
    }
  }
  return loops;
}
function rdp(pts, tol) {
  const n = pts.length; if (n < 3) return pts.slice();
  const keep = new Uint8Array(n); keep[0] = keep[n - 1] = 1;
  const st = [[0, n - 1]];
  while (st.length) {
    const [a, b] = st.pop(); const [ax, ay] = pts[a], [bx, by] = pts[b];
    const dx = bx - ax, dy = by - ay, len = Math.hypot(dx, dy);
    let md = 0, mi = -1;
    for (let i = a + 1; i < b; i++) {
      const d = len > 1e-9 ? Math.abs((pts[i][0] - ax) * dy - (pts[i][1] - ay) * dx) / len : Math.hypot(pts[i][0] - ax, pts[i][1] - ay);
      if (d > md) { md = d; mi = i; }
    }
    if (md > tol) { keep[mi] = 1; st.push([a, mi], [mi, b]); }
  }
  return pts.filter((_, i) => keep[i]);
}
function simplifyClosed(pts, tol) {
  if (pts.length < 4) return pts;
  let fi = 0, fd = -1;
  for (let i = 1; i < pts.length; i++) { const d = Math.hypot(pts[i][0] - pts[0][0], pts[i][1] - pts[0][1]); if (d > fd) { fd = d; fi = i; } }
  const a = rdp(pts.slice(0, fi + 1), tol), b = rdp(pts.slice(fi).concat([pts[0]]), tol);
  return a.concat(b.slice(1, -1));
}

/* clipper helpers */
const toCl = c => c.map(p => ({ X: Math.round(p[0] * SC), Y: Math.round(p[1] * SC) }));
const fromCl = p => p.map(q => [q.X / SC, q.Y / SC]);
function shapeRegion(s, geom) {
  const g = geom(s); if (!g.closed) return [];
  const paths = g.contours.filter(c => c.length >= 3).map(toCl);
  return CL.Clipper.SimplifyPolygons(paths, CL.PolyFillType.pftEvenOdd);
}
function unionPaths(paths) {
  const c = new CL.Clipper(); c.AddPaths(paths, CL.PolyType.ptSubject, true);
  const sol = new CL.Paths();
  c.Execute(CL.ClipType.ctUnion, sol, CL.PolyFillType.pftNonZero, CL.PolyFillType.pftNonZero);
  return sol;
}
function offsetPaths(paths, delta) {
  if (Math.abs(delta) < 1e-9) return paths.map(p => p.slice());
  const co = new CL.ClipperOffset(2, 0.005 * SC);
  co.AddPaths(paths, CL.JoinType.jtRound, CL.EndType.etClosedPolygon);
  const sol = new CL.Paths(); co.Execute(sol, delta * SC);
  return CL.Clipper.CleanPolygons(sol, 0.002 * SC).filter(p => p.length >= 3);
}
function insideRegion(paths, x, y) {
  const pt = { X: Math.round(x * SC), Y: Math.round(y * SC) }; let c = 0;
  for (const p of paths) { const r = CL.Clipper.PointInPolygon(pt, p); if (r === -1) return true; if (r) c++; }
  return c % 2 === 1;
}


/* ---------------- toolpaths ---------------- */
function computeToolpath(tp, shapes, env) {
  const geom = env.geometry || (s => geometry(s)), fmtLen = env.fmtLen || (mm => `${+mm.toFixed(3)} mm`), stock = env.stock;
  const warnings = [];
  if (!CL) return { moves: [], warnings: ['The toolpath engine did not load. Check your connection and reload.'] };
  if (!shapes.length) return { moves: [], warnings: ['No shapes assigned. Select shapes and press "Use selection".'] };
  if (!(tp.toolDia > 0) || !(tp.depth > 0)) return { moves: [], warnings: ['Tool diameter and depth must be above zero.'] };
  if (tp.type === 'chamfer') {
    // A V-bit runs on the line, deep enough that the sloped side cuts a bevel chamferW wide on each side of it.
    if (tp.toolKind !== 'vbit') return { moves: [], warnings: ['A chamfer needs a V-bit. Pick one under Tool.'] };
    const tanH = Math.tan(Math.max(10, Math.min(170, tp.vAngle)) / 2 * Math.PI / 180), toolMax = (tp.toolDia / 2) / tanH;
    const want = Math.max(0.01, tp.chamferW || 1) / tanH, depth = Math.min(want, toolMax);
    const res = computeToolpath(Object.assign({}, tp, { type: 'profile', side: 'on', depth, tabs: { count: 0 } }), shapes, env);
    if (want > toolMax + 1e-6) res.warnings.unshift(`This bit can only cut a chamfer ${fmtLen(toolMax * tanH)} wide.`);
    return res;
  }
  if (tp.type === 'drill') return drillToolpath(tp, shapes, geom, stock, fmtLen);
  if (tp.type === 'rough3d' || tp.type === 'finish3d') return model3dToolpath(tp, shapes, env);
  const r = tp.toolDia / 2;
  const open = []; let region = [];
  for (const s of shapes) { const g = geom(s); if (g.closed) region.push(...shapeRegion(s, geom)); else if (g.contours[0].length >= 2) open.push(g.contours[0]); }
  region = region.length ? unionPaths(region) : [];
  if (tp.inset > 0 && region.length) region = offsetPaths(region, -tp.inset);
  // Inlay plug: V-carve the band around the shapes (out to plugMargin) instead of the shapes themselves.
  if ((tp.type === 'vcarve' || tp.type === 'pocket') && tp.plugMargin > 0 && region.length) {
    const c = new CL.Clipper(); c.AddPaths(offsetPaths(region, tp.plugMargin), CL.PolyType.ptSubject, true); c.AddPaths(region, CL.PolyType.ptClip, true);
    const sol = new CL.Paths(); c.Execute(CL.ClipType.ctDifference, sol, CL.PolyFillType.pftNonZero, CL.PolyFillType.pftNonZero); region = sol;
  }
  if (tp.depth > stock.t + 1.0) warnings.push(`Depth is ${fmtLen(tp.depth - stock.t)} deeper than the stock. Make sure there is a spoilboard under it.`);
  const loops = []; let clearing = null;
  // Finishing pass: the roughing passes stay finishAllow away from the wall, then one light pass at full depth
  // takes the last sliver off for a clean edge. Profiles cut on the line and V-carves have no wall to finish.
  const allow = (tp.type === 'pocket' || (tp.type === 'profile' && tp.side !== 'on')) && tp.finishAllow > 0 ? tp.finishAllow : 0;
  const finishLoops = [];
  // Rest machining for pockets: a larger flat bit clears first, then this bit only goes where the big one
  // couldn't reach (corners, narrow parts) plus one ring along the walls. restZone holds those tool centers.
  let restZone = null;
  const big = tp.type === 'pocket' && tp.clear && tp.clear.toolDia > tp.toolDia + 1e-6 ? tp.clear : null;
  if (big && region.length) {
    const ctp = Object.assign({}, tp, { toolKind: 'flat', toolDia: big.toolDia, feed: big.feed, plunge: big.plunge, stepdown: big.stepdown, rpm: big.rpm,
      toolNum: big.toolNum, toolId: big.toolId || null, toolLabel: big.toolLabel || '', clear: null, dogbone: false, name: `${tp.name} (clearing)` });
    const cres = computeToolpath(ctp, shapes, env);
    if (cres.moves.length) {
      clearing = { tp: ctp, moves: cres.moves };
      const R = big.toolDia / 2, covered = offsetPaths(offsetPaths(region, -(R + allow)), R);
      const c = new CL.Clipper(); c.AddPaths(region, CL.PolyType.ptSubject, true); c.AddPaths(covered, CL.PolyType.ptClip, true);
      const left = new CL.Paths(); c.Execute(CL.ClipType.ctDifference, left, CL.PolyFillType.pftNonZero, CL.PolyFillType.pftNonZero);
      restZone = offsetPaths(CL.Clipper.CleanPolygons(left, 0.01 * SC).filter(p => Math.abs(CL.Clipper.Area(p)) > (0.02 * SC) ** 2), r + 0.05);
    } else warnings.push('The clearing bit doesn\'t fit anywhere in this pocket, so only this bit runs.');
  }
  if (allow && tp.type === 'pocket' && tp.strategy === 'raster') for (const p of offsetPaths(region, -r)) { const pts = fromCl(p); if (tp.direction === 'conventional') pts.reverse(); finishLoops.push({ pts, closed: true, level: 0 }); }
  if (tp.type === 'profile') {
    const off = r + allow;
    const res = tp.side === 'outside' ? offsetPaths(region, off) : tp.side === 'inside' ? offsetPaths(region, -off) : region;
    if (allow) {
      const fin = tp.side === 'outside' ? offsetPaths(region, r) : offsetPaths(region, -r);
      let keepF = tp.side === 'inside'; if (tp.direction === 'conventional') keepF = !keepF;
      for (const p of fin) { const pts = fromCl(p); if (!keepF) pts.reverse(); finishLoops.push({ pts, closed: true, level: 0 }); }
      if (region.length && fin.length && !res.length) warnings.push('The finishing allowance leaves no room for roughing. Lower it.');
    }
    if (region.length && !res.length) warnings.push('The tool is too big to fit inside this shape.');
    // Clipper returns outer contours counter-clockwise. Climb milling with a clockwise spindle:
    // inside cuts run counter-clockwise, outside cuts run clockwise.
    let keep = tp.side === 'inside';
    if (tp.direction === 'conventional') keep = !keep;
    for (const p of res) { const pts = fromCl(p); if (!keep) pts.reverse(); loops.push({ pts, closed: true, level: 0 }); }
    if (open.length && tp.side !== 'on') warnings.push(`${open.length} open shape(s) are cut on the line.`);
    for (const o of open) loops.push({ pts: o.slice(), closed: false, level: 0 });
  } else if (tp.type === 'vcarve') {
    if (tp.toolKind !== 'vbit') return { moves: [], warnings: ['V-carving needs a V-bit. Pick one under Tool.'] };
    if (open.length) warnings.push(`${open.length} open shape(s) skipped. V-carving needs closed shapes.`);
    const tanH = Math.tan(Math.max(10, Math.min(170, tp.vAngle)) / 2 * Math.PI / 180);
    // Start depth: every ring is this much deeper, so the bit starts below the surface (used for inlay plugs).
    const S = Math.max(0, Math.min(tp.vStart || 0, tp.depth - 0.01));
    const toolMax = (tp.toolDia / 2) / tanH;
    const D = Math.min(tp.depth, S + toolMax);
    if (tp.depth > S + toolMax + 1e-6) warnings.push(`This bit reaches its full width at ${fmtLen(S + toolMax)} deep, so the depth is capped there.`);
    const step = Math.max(0.03, tp.vStep || 0.15);
    // Optional clearing: a flat end mill pockets the flat bottom (everything at least D * tanH from the edge)
    // before the V-bit runs, so the V-bit only cuts the sloped walls plus a band one clearing-bit radius wide.
    const cl = tp.clear && tp.clear.toolDia > 0 ? tp.clear : null;
    const stopAt = cl ? (D - S) * tanH + cl.toolDia / 2 + step : Infinity;
    let k = 1, flat = false;
    for (; k < 4000; k++) {
      const d = k * step; if (d > stopAt) break;
      const cur = offsetPaths(region, -d); if (!cur.length) break;
      if (S + d / tanH > D + 1e-9) flat = true;
      const z = -Math.min(D, S + d / tanH);
      for (const p of cur) { const pts = fromCl(p); if (tp.direction === 'conventional') pts.reverse(); loops.push({ pts, closed: true, level: k, z }); }
    }
    if (k >= 4000) warnings.push('This shape is very large for V-carving, so it was cut short.');
    if (cl) {
      const ctp = Object.assign({}, tp, { type: 'pocket', inset: (D - S) * tanH, depth: D, toolKind: 'flat', toolDia: cl.toolDia, feed: cl.feed, plunge: cl.plunge,
        stepdown: cl.stepdown, rpm: cl.rpm, toolNum: cl.toolNum, toolId: cl.toolId || null, toolLabel: cl.toolLabel || '', stepover: 40, ramp: true, rampAngle: 3, clear: null, name: `${tp.name} (clearing)` });
      const cres = computeToolpath(ctp, shapes, env);
      if (cres.moves.length) clearing = { tp: ctp, moves: cres.moves };
      else warnings.push('No area is wide enough for the clearing bit, so only the V-bit runs.');
      flat = false;
    }
    if (flat) warnings.push(`Areas wider than ${fmtLen(2 * (D - S) * tanH)} bottom out at ${fmtLen(D)} and get cleared in fine V-bit passes. That is slow; pocket them with an end mill first if you can.`);
    if (region.length && !loops.length) warnings.push('The shape is thinner than the ring spacing. Lower the ring spacing.');
  } else if (tp.strategy === 'raster') {
    if (open.length) warnings.push(`${open.length} open shape(s) skipped. Pockets need closed shapes.`);
    const so = Math.max(0.05, tp.toolDia * Math.min(100, Math.max(5, tp.stepover)) / 100);
    const area = offsetPaths(region, -(r + allow));
    if (region.length && !offsetPaths(region, -r).length) warnings.push('The tool is too big to fit inside this shape.');
    else if (allow && region.length && !area.length) warnings.push('The finishing allowance leaves no room for roughing. Lower it.');
    let chains = rasterChains(area, so, tp.rasterAngle || 0);
    if (restZone) chains = clipOpen(chains, restZone);
    const walls = [];
    if (!allow) for (const p of offsetPaths(region, -r)) { const pts = fromCl(p); if (tp.direction === 'conventional') pts.reverse(); walls.push({ pts, closed: true, level: 0 }); }
    else for (const p of area) { const pts = fromCl(p); if (tp.direction === 'conventional') pts.reverse(); walls.push({ pts, closed: true, level: 0 }); }
    if (tp.dogbone && region.length) { const cs = sharpCorners(region); for (const L of allow ? finishLoops : walls) L.pts = dogbone(L.pts, cs, r); }
    // Zig-zag rows first, then one ring along the walls to take off the scallops between rows.
    const ptp = Object.assign({}, tp, { type: 'profile', tabs: { count: 0 } });
    let moves = genMoves(ptp, chains.map(pts => ({ pts, closed: false, level: 0 })), null, stock).concat(genMoves(ptp, walls, null, stock));
    if (finishLoops.length) moves = moves.concat(genMoves(Object.assign({}, ptp, { stepdown: tp.depth }), finishLoops, null, stock));
    return clearing ? { moves, warnings, clear: clearing } : { moves, warnings };
  } else {
    if (open.length) warnings.push(`${open.length} open shape(s) skipped. Pockets need closed shapes.`);
    const so = Math.max(0.05, tp.toolDia * Math.min(100, Math.max(5, tp.stepover)) / 100);
    let level = 0, cur = offsetPaths(region, -(r + allow));
    if (region.length && !offsetPaths(region, -r).length) warnings.push('The tool is too big to fit inside this shape.');
    else if (allow && region.length && !cur.length) warnings.push('The finishing allowance leaves no room for roughing. Lower it.');
    while (cur.length && level < 3000) {
      for (const p of cur) { const pts = fromCl(p); if (tp.direction === 'conventional') pts.reverse(); loops.push({ pts, closed: true, level }); }
      level++; cur = offsetPaths(region, -(r + allow + level * so));
    }
    if (allow) for (const p of offsetPaths(region, -r)) { const pts = fromCl(p); if (tp.direction === 'conventional') pts.reverse(); finishLoops.push({ pts, closed: true, level: 0 }); }
  }
  if (tp.dogbone && (tp.type === 'pocket' || (tp.type === 'profile' && tp.side !== 'on')) && region.length) {
    const corners = sharpCorners(region);
    const target = allow ? finishLoops : tp.type === 'pocket' ? loops.filter(l => l.level === 0) : loops.filter(l => l.closed);
    for (const L of target) L.pts = dogbone(L.pts, corners, r);
  }
  const safeArea = tp.type === 'pocket' ? offsetPaths(region, -(r + allow) + 0.01) : tp.type === 'vcarve' ? offsetPaths(region, -0.005) : null;
  let moves;
  if (restZone && tp.type === 'pocket') {
    // Inner rings only where material is left, as open pieces; the wall ring stays whole.
    const pieces = clipOpen(loops.filter(l => l.level > 0).map(l => l.pts.concat([l.pts[0]])), restZone);
    const ptp = Object.assign({}, tp, { type: 'profile', tabs: { count: 0 } });
    moves = genMoves(ptp, pieces.map(pts => ({ pts, closed: false, level: 1 })), null, stock).concat(genMoves(tp, loops.filter(l => l.level === 0), safeArea, stock));
  } else moves = genMoves(tp, loops, safeArea, stock);
  if (finishLoops.length) {
    // One pass at full depth; tabs still apply on profiles. A pocket's floor is already at depth, so only walls are left.
    const ftp = Object.assign({}, tp, { type: 'profile', stepdown: tp.depth, tabs: tp.type === 'profile' ? tp.tabs : { count: 0 } });
    moves = moves.concat(genMoves(ftp, finishLoops, null, stock));
  }
  const out = { moves, warnings };
  if (clearing) out.clear = clearing;
  return out;
}

// The parts of open polylines that lie inside the zone (Clipper paths). Returns [[x, y], ...] lists.
function clipOpen(lines, zone) {
  if (!lines.length || !zone.length) return [];
  const c = new CL.Clipper();
  for (const l of lines) if (l.length >= 2) c.AddPath(toCl(l), CL.PolyType.ptSubject, false);
  c.AddPaths(zone, CL.PolyType.ptClip, true);
  const tree = new CL.PolyTree(); c.Execute(CL.ClipType.ctIntersection, tree, CL.PolyFillType.pftNonZero, CL.PolyFillType.pftNonZero);
  return CL.Clipper.OpenPathsFromPolyTree(tree).map(fromCl).filter(p => p.length >= 2);
}

// Raster (zig-zag) clearing of the tool-center area. Rows run along the angle (degrees), so apart; a row links
// to the next one at the same end when the straight link stays inside the area, else a new chain starts.
// Returns open polylines [[x, y], ...].
function rasterChains(area, so, angle) {
  if (!area.length) return [];
  const a = -angle * Math.PI / 180, c = Math.cos(a), sn = Math.sin(a);
  const rot = (p, cc, ss) => [p[0] * cc - p[1] * ss, p[0] * ss + p[1] * cc];
  const polys = area.map(p => fromCl(p).map(q => rot(q, c, sn)));
  let y0 = Infinity, y1 = -Infinity;
  for (const P of polys) for (const q of P) { y0 = Math.min(y0, q[1]); y1 = Math.max(y1, q[1]); }
  const eps = Math.min(0.01, (y1 - y0) / 4), n = Math.max(1, Math.ceil((y1 - y0 - 2 * eps) / so));
  const rows = [];
  for (let i = 0; i <= n; i++) {
    const y = y0 + eps + (y1 - y0 - 2 * eps) * i / n, xs = [];
    for (const P of polys) for (let k = 0, j = P.length - 1; k < P.length; j = k++) {
      const [xa, ya] = P[j], [xb, yb] = P[k];
      if ((ya > y) !== (yb > y)) xs.push(xa + (y - ya) * (xb - xa) / (yb - ya));
    }
    xs.sort((u, v) => u - v);
    const segs = []; for (let k = 0; k + 1 < xs.length; k += 2) if (xs[k + 1] - xs[k] > 1e-6) segs.push({ x0: xs[k], x1: xs[k + 1], used: false });
    rows.push({ y, segs });
  }
  const inside = (p, q) => { for (let t = 1; t < 8; t++) { const m = rot([p[0] + (q[0] - p[0]) * t / 8, p[1] + (q[1] - p[1]) * t / 8], c, -sn); if (!insideRegion(area, m[0], m[1])) return false; } return true; };
  const chains = [];
  for (let i = 0; i < rows.length; i++) for (const s0 of rows[i].segs) {
    if (s0.used) continue;
    let seg = s0, row = i, right = true; const pts = [];
    for (;;) {
      seg.used = true; const y = rows[row].y;
      if (right) pts.push([seg.x0, y], [seg.x1, y]); else pts.push([seg.x1, y], [seg.x0, y]);
      const end = pts[pts.length - 1], nr = rows[row + 1]; if (!nr) break;
      let best = null, bd = Infinity;
      for (const t of nr.segs) { if (t.used || t.x1 < seg.x0 || t.x0 > seg.x1) continue; const sx = right ? t.x1 : t.x0, d = Math.abs(sx - end[0]); if (d < bd) { bd = d; best = t; } }
      if (!best || !inside(end, [right ? best.x1 : best.x0, nr.y])) break;
      seg = best; row++; right = !right;
    }
    chains.push(pts.map(p => rot(p, c, -sn)));
  }
  return chains;
}

// Drilling: the bit plunges straight down at the center of each circle (or the middle of any other shape),
// pulling out to clear the chips after every peck. The depth per pass is the peck depth.
function drillToolpath(tp, shapes, geom, stock, fmtLen) {
  const warnings = [], holes = [];
  for (const s of shapes) {
    if (s.type === 'circle') {
      holes.push([s.cx, s.cy]);
      if (2 * s.r > tp.toolDia + 0.2) warnings.push(`${s.name || 'A circle'} is ${fmtLen(2 * s.r)} across but the bit is ${fmtLen(tp.toolDia)}. Drilling makes a hole the size of the bit; use a pocket or inside profile for a bigger hole.`);
    } else { const b = bboxOf(geom(s).contours); if (isFinite(b.x0)) holes.push([(b.x0 + b.x1) / 2, (b.y0 + b.y1) / 2]); }
  }
  if (tp.depth > stock.t + 1.0) warnings.push(`Depth is ${fmtLen(tp.depth - stock.t)} deeper than the stock. Make sure there is a spoilboard under it.`);
  const safe = stock.safeZ, clear = Math.min(safe, 1), moves = [];
  const peck = Math.max(0.05, tp.stepdown);
  let x = 0, y = 0;
  const rest = holes.slice();
  while (rest.length) {
    let bi = 0, bd = Infinity; rest.forEach((h, i) => { const d = (h[0] - x) ** 2 + (h[1] - y) ** 2; if (d < bd) { bd = d; bi = i; } });
    [x, y] = rest.splice(bi, 1)[0];
    moves.push({ t: 'rapid', x, y, z: safe });
    if (clear < safe) moves.push({ t: 'rapid', x, y, z: clear });
    let d = 0;
    while (d < tp.depth - 1e-9) {
      d = Math.min(tp.depth, d + peck);
      moves.push({ t: 'plunge', x, y, z: -d });
      moves.push({ t: 'rapid', x, y, z: d < tp.depth - 1e-9 ? clear : safe });
    }
  }
  return { moves, warnings };
}
function tabbed(ring, z, tabZ, N, tabW) {
  if (!N || z >= tabZ - 1e-9) return ring.map(p => [p[0], p[1], z]);
  const cum = [0];
  for (let i = 1; i < ring.length; i++) cum.push(cum[i - 1] + Math.hypot(ring[i][0] - ring[i - 1][0], ring[i][1] - ring[i - 1][1]));
  const Lt = cum[cum.length - 1];
  const hw = Math.min(tabW / 2, 0.4 * Lt / N);
  const centers = [], cuts = [];
  for (let k = 0; k < N; k++) { const c = Lt * (k + 0.5) / N; centers.push(c); cuts.push(c - hw, c + hw); }
  const pts = []; let ci = 0;
  for (let i = 0; i < ring.length; i++) {
    if (i > 0) while (ci < cuts.length && cuts[ci] < cum[i] - 1e-9) {
      if (cuts[ci] > cum[i - 1] + 1e-9) {
        const t = (cuts[ci] - cum[i - 1]) / (cum[i] - cum[i - 1]);
        pts.push({ x: ring[i - 1][0] + t * (ring[i][0] - ring[i - 1][0]), y: ring[i - 1][1] + t * (ring[i][1] - ring[i - 1][1]), s: cuts[ci] });
      }
      ci++;
    }
    pts.push({ x: ring[i][0], y: ring[i][1], s: cum[i] });
  }
  const inTab = s => centers.some(c => Math.abs(s - c) < hw - 1e-9);
  const out = [[pts[0].x, pts[0].y, z]];
  for (let i = 1; i < pts.length; i++) {
    const zz = inTab((pts[i - 1].s + pts[i].s) / 2) ? tabZ : z;
    const last = out[out.length - 1];
    if (Math.abs(last[2] - zz) > 1e-9) out.push([last[0], last[1], zz]);
    out.push([pts[i].x, pts[i].y, zz]);
  }
  return out;
}
function rotateNearest(pts, x, y) {
  let bi = 0, bd = Infinity;
  for (let i = 0; i < pts.length; i++) { const d = (pts[i][0] - x) ** 2 + (pts[i][1] - y) ** 2; if (d < bd) { bd = d; bi = i; } }
  return pts.slice(bi).concat(pts.slice(0, bi));
}
/* ---------------- ramped entry ---------------- */
// Instead of plunging straight down, the bit slides into the cut along the toolpath at a shallow angle.
// C is a closed 3D path (last point = first point). The ramp starts at arc length a and descends from z0 at the
// given slope until it reaches the path's own depth, then the whole loop is cut once at depth (which also cleans
// up the sloped stretch). Tabs in C are kept: the bit never goes below C's own Z. Returns { pts, end } with end
// the arc length where the bit stops, or null for a path too short to ramp on.
function rampClosed(C, z0, a, slope) {
  const cum = [0];
  for (let i = 1; i < C.length; i++) cum.push(cum[i - 1] + Math.hypot(C[i][0] - C[i - 1][0], C[i][1] - C[i - 1][1]));
  const P = cum[cum.length - 1];
  if (!(P > 1e-6) || !(slope > 0)) return null;
  const zt = Math.min(...C.map(p => p[2]));
  const L = Math.max(0, (z0 - zt) / slope);
  a = ((a % P) + P) % P;
  const at = s => { // point on C at arc length s (any lap)
    const u = ((s % P) + P) % P;
    for (let i = 1; i < C.length; i++) {
      if (cum[i] - cum[i - 1] < 1e-12 || u > cum[i] + 1e-12) continue;
      const t = Math.max(0, Math.min(1, (u - cum[i - 1]) / (cum[i] - cum[i - 1])));
      return [C[i - 1][0] + t * (C[i][0] - C[i - 1][0]), C[i - 1][1] + t * (C[i][1] - C[i - 1][1]), C[i][2]];
    }
    return C[C.length - 1].slice();
  };
  const out = [];
  const zr = s => z0 - (s - a) * slope;
  const walk = (s0, s1, zf) => { // vertices strictly after s0 up to s1, then the point at s1
    for (let base = Math.floor(s0 / P) * P; base < s1; base += P) {
      for (let i = 1; i < C.length; i++) {
        const s = base + cum[i];
        if (s > s0 + 1e-9 && s < s1 - 1e-9) out.push([C[i][0], C[i][1], zf(s, C[i][2])]);
      }
    }
    const e = at(s1); out.push([e[0], e[1], zf(s1, e[2])]);
  };
  out.push([...at(a).slice(0, 2), Math.max(z0, at(a)[2])]);
  if (L > 1e-9) walk(a, a + L, (s, cz) => Math.max(cz, zr(s)));
  walk(a + L, a + L + P, (s, cz) => cz);
  return { pts: out, end: (a + L) % P };
}

// Ramp for an open path: zig-zag back and forth along its first stretch, ending back at the start at depth z.
function rampOpen(pts, z0, z, slope) {
  const cum = [0];
  for (let i = 1; i < pts.length; i++) cum.push(cum[i - 1] + Math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]));
  const len = cum[cum.length - 1];
  const L = (z0 - z) / slope;
  if (!(len > 1e-6) || !(L > 1e-9)) return null;
  const m = Math.min(len, Math.max(L / 2, 1));
  const trips = Math.max(2, 2 * Math.ceil(L / (2 * m)));
  const dz = (z0 - z) / (trips * m);
  const pref = [[pts[0][0], pts[0][1], 0]];
  for (let i = 1; i < pts.length && cum[i - 1] < m - 1e-9; i++) {
    if (cum[i] <= m + 1e-9) pref.push([pts[i][0], pts[i][1], cum[i]]);
    else { const t = (m - cum[i - 1]) / (cum[i] - cum[i - 1]); pref.push([pts[i - 1][0] + t * (pts[i][0] - pts[i - 1][0]), pts[i - 1][1] + t * (pts[i][1] - pts[i - 1][1]), m]); }
  }
  const out = [[pts[0][0], pts[0][1], z0]];
  let s = 0;
  for (let k = 0; k < trips; k++) {
    const seq = k % 2 === 0 ? pref.slice(1) : pref.slice(0, -1).reverse();
    let prev = k % 2 === 0 ? 0 : m;
    for (const q of seq) { s += Math.abs(q[2] - prev); prev = q[2]; out.push([q[0], q[1], Math.max(z, z0 - s * dz)]); }
  }
  out[out.length - 1][2] = z;
  return out;
}

function genMoves(tp, loops, safeArea, stock) {
  const safe = stock.safeZ, clear = Math.min(safe, 1);
  const moves = []; const P = { x: 0, y: 0, z: safe };
  const depths = []; { const sd = Math.max(0.05, tp.stepdown); let d = 0; while (d < tp.depth - 1e-9) { d = Math.min(tp.depth, d + sd); depths.push(d); } }
  const ramp = !!tp.ramp && tp.type !== 'vcarve', slope = Math.tan(Math.max(0.5, Math.min(45, tp.rampAngle || 3)) * Math.PI / 180);
  const mv = (t, x, y, z) => { moves.push({ t, x, y, z }); P.x = x; P.y = y; P.z = z; };
  const below = () => P.z < safe - 1e-9;
  const goTo = (x, y, z, link) => {
    const same = Math.hypot(P.x - x, P.y - y) < 1e-6;
    if (same && below()) { if (z < P.z - 1e-9) mv('plunge', x, y, z); else if (z > P.z + 1e-9) mv('lift', x, y, z); return; }
    if (link && below() && link(P.x, P.y, P.z, x, y, z)) { mv('cut', x, y, z); return; }
    if (below()) mv('rapid', P.x, P.y, safe);
    mv('rapid', x, y, safe);
    if (clear < safe) mv('rapid', x, y, clear);
    mv('plunge', x, y, z);
  };
  const emit = pts3 => {
    goTo(pts3[0][0], pts3[0][1], pts3[0][2]);
    for (let i = 1; i < pts3.length; i++) {
      const [x, y, z] = pts3[i];
      if (Math.hypot(x - P.x, y - P.y) < 1e-9) { if (z < P.z) mv('plunge', x, y, z); else if (z > P.z) mv('lift', x, y, z); }
      else mv('cut', x, y, z);
    }
  };
  const nearestOrder = arr => {
    const rest = arr.slice(), out = [];
    while (rest.length) {
      let bi = 0, bd = Infinity;
      rest.forEach((l, i) => { for (const p of l.pts) { const d = (p[0] - P.x) ** 2 + (p[1] - P.y) ** 2; if (d < bd) { bd = d; bi = i; } } });
      const l = rest.splice(bi, 1)[0]; out.push(l);
      const e = l.closed ? rotateNearest(l.pts, P.x, P.y)[0] : l.pts[l.pts.length - 1];
      P.x = e[0]; P.y = e[1];
    }
    P.x = 0; P.y = 0; P.z = safe; return out;
  };
  if (tp.type === 'profile') {
    const N = Math.max(0, Math.round(tp.tabs && tp.tabs.count || 0));
    const tabZ = -(tp.depth - Math.max(0, (tp.tabs && tp.tabs.height) || 0));
    const tabW = ((tp.tabs && tp.tabs.width) || 0) + tp.toolDia;
    for (const L of nearestOrder(loops)) {
      if (L.closed) {
        const base = rotateNearest(L.pts, P.x, P.y); const ring = base.concat([base[0]]);
        let prevZ = 0, at = 0;
        for (const d of depths) {
          const C = tabbed(ring, -d, tabZ, N, tabW);
          const z0 = at ? P.z : prevZ;
          const r = ramp ? rampClosed(C, z0, at, slope) : null;
          if (r) { emit(r.pts); at = r.end; } else emit(C);
          prevZ = -d;
        }
      } else {
        let fwd = true, prevZ = 0;
        for (const d of depths) {
          const pts = (fwd ? L.pts : L.pts.slice().reverse()).map(p => [p[0], p[1], -d]);
          const r = ramp ? rampOpen(pts, prevZ, -d, slope) : null;
          emit(r ? r.concat(pts.slice(1)) : pts); fwd = !fwd; prevZ = -d;
        }
      }
    }
  } else if (tp.type === 'vcarve') {
    const tanH = Math.tan(Math.max(10, Math.min(170, tp.vAngle)) / 2 * Math.PI / 180);
    const step = Math.max(0.03, tp.vStep || 0.15);
    const link = (x0, y0, z0, x1, y1, z1) => {
      if (Math.hypot(x1 - x0, y1 - y0) > Math.max(3 * step, 0.6)) return false;
      if (Math.abs(z1 - z0) > 3 * step / tanH + 1e-6) return false;
      for (let i = 1; i < 6; i++) { const t = i / 6; if (!insideRegion(safeArea, x0 + t * (x1 - x0), y0 + t * (y1 - y0))) return false; }
      return true;
    };
    const sd = Math.max(0.05, tp.stepdown);
    const levels = [...new Set(loops.map(l => l.level))].sort((a, b) => b - a);
    for (const lv of levels) {
      const rest = loops.filter(l => l.level === lv);
      while (rest.length) {
        let bi = 0, bd = Infinity;
        rest.forEach((l, i) => { for (const p of l.pts) { const dd = (p[0] - P.x) ** 2 + (p[1] - P.y) ** 2; if (dd < bd) { bd = dd; bi = i; } } });
        const l = rest.splice(bi, 1)[0];
        const ring = rotateNearest(l.pts, P.x, P.y);
        const zs = []; { let d = 0; while (d < -l.z - 1e-9) { d = Math.min(-l.z, d + sd); zs.push(-d); } }
        zs.forEach((zz, j) => {
          goTo(ring[0][0], ring[0][1], zz, j === 0 ? link : null);
          for (let i = 1; i < ring.length; i++) mv('cut', ring[i][0], ring[i][1], zz);
          mv('cut', ring[0][0], ring[0][1], zz);
        });
      }
    }
  } else {
    const link = (x0, y0, z0, x1, y1, z1) => {
      if (Math.abs(z1 - z0) > 1e-9) return false;
      if (Math.hypot(x1 - x0, y1 - y0) > tp.toolDia * 1.5) return false;
      for (let i = 1; i < 8; i++) { const t = i / 8; if (!insideRegion(safeArea, x0 + t * (x1 - x0), y0 + t * (y1 - y0))) return false; }
      return true;
    };
    const levels = [...new Set(loops.map(l => l.level))].sort((a, b) => b - a);
    let prevZ = 0;
    for (const d of depths) {
      const z = -d;
      for (const lv of levels) {
        const rest = loops.filter(l => l.level === lv);
        while (rest.length) {
          let bi = 0, bd = Infinity;
          rest.forEach((l, i) => { for (const p of l.pts) { const dd = (p[0] - P.x) ** 2 + (p[1] - P.y) ** 2; if (dd < bd) { bd = dd; bi = i; } } });
          const l = rest.splice(bi, 1)[0];
          const ring = rotateNearest(l.pts, P.x, P.y);
          const C = ring.concat([ring[0]]).map(p => [p[0], p[1], z]);
          if (ramp && !(below() && link(P.x, P.y, P.z, ring[0][0], ring[0][1], z))) {
            const cont = below() && Math.hypot(P.x - ring[0][0], P.y - ring[0][1]) < 1e-6 && P.z >= z;
            const r = rampClosed(C, cont ? P.z : prevZ, 0, slope);
            if (r) { emit(r.pts); continue; }
          }
          goTo(ring[0][0], ring[0][1], z, link);
          for (let i = 1; i < C.length; i++) mv('cut', C[i][0], C[i][1], z);
        }
      }
      prevZ = z;
    }
  }
  if (P.z < safe) mv('rapid', P.x, P.y, safe);
  return moves;
}


/* ---------------- shape editing ---------------- */
// Boolean operations on closed shapes. op is 'union', 'subtract' (the first shape minus all the others) or
// 'intersect' (the area common to every shape). Returns the outlines of the result (outer outlines and holes,
// which an even-odd fill reads correctly), or [] if nothing is left.
function booleanShapes(op, shapes, geom) {
  const regions = shapes.map(s => shapeRegion(s, geom)).filter(r => r.length);
  if (!regions.length) return [];
  const run = (type, subj, clip) => {
    const c = new CL.Clipper(); c.AddPaths(subj, CL.PolyType.ptSubject, true); if (clip) c.AddPaths(clip, CL.PolyType.ptClip, true);
    const sol = new CL.Paths(); c.Execute(type, sol, CL.PolyFillType.pftNonZero, CL.PolyFillType.pftNonZero); return sol;
  };
  let out;
  if (op === 'union') out = run(CL.ClipType.ctUnion, [].concat(...regions));
  else if (op === 'subtract') out = regions.length > 1 ? run(CL.ClipType.ctDifference, regions[0], run(CL.ClipType.ctUnion, [].concat(...regions.slice(1)))) : regions[0];
  else if (op === 'intersect') { out = regions[0]; for (const r of regions.slice(1)) out = run(CL.ClipType.ctIntersection, out, r); }
  else throw new Error('Unknown operation ' + op);
  return CL.Clipper.CleanPolygons(out, 0.002 * SC).filter(p => p.length >= 3).map(fromCl);
}

// Offset outlines by dist (positive grows closed shapes, negative shrinks them). Open lines become a closed
// outline dist either side of the line. corners: 'round' or 'sharp'.
function offsetShapes(shapes, dist, corners, geom) {
  const join = corners === 'sharp' ? CL.JoinType.jtMiter : CL.JoinType.jtRound;
  const co = new CL.ClipperOffset(4, 0.005 * SC);
  const closed = [].concat(...shapes.map(s => shapeRegion(s, geom)));
  if (closed.length) co.AddPaths(unionPaths(closed), join, CL.EndType.etClosedPolygon);
  if (dist > 0) for (const s of shapes) { const g = geom(s); if (!g.closed) for (const c of g.contours) if (c.length >= 2) co.AddPath(toCl(c), join, CL.EndType.etOpenRound); }
  const sol = new CL.Paths(); co.Execute(sol, dist * SC);
  return CL.Clipper.CleanPolygons(sol, 0.002 * SC).filter(p => p.length >= 3).map(fromCl);
}

// Rounds the corners of closed shapes with radius R. which: 'outside' rounds the corners that point out of the
// shape (an "opening": shrink by R, grow back), 'inside' rounds the corners that point into it (a "closing"),
// 'both' does both. Returns contours (outer outlines and holes) or [] when nothing is left.
function roundShapes(shapes, R, which, geom) {
  let reg = unionPaths([].concat(...shapes.map(s => shapeRegion(s, geom))));
  if (!reg.length || !(R > 0)) return reg.map(fromCl);
  if (which !== 'inside') reg = offsetPaths(offsetPaths(reg, -R), R);
  if (which !== 'outside' && reg.length) reg = offsetPaths(offsetPaths(reg, R), -R);
  return reg.map(fromCl);
}

// Dogbones: a round bit can't cut a sharp inside corner, so at each corner of the tool path that sits back
// from a sharp corner of the shape, the bit runs straight toward that corner until its edge touches it and
// comes back. corners: [[x, y], ...] sharp corners of the shape. Returns the new point list.
function sharpCorners(paths, minTurnDeg = 25) {
  const out = [], lim = Math.sin(minTurnDeg * Math.PI / 180);
  for (const p of paths) {
    const P = fromCl(p), n = P.length;
    for (let i = 0; i < n; i++) {
      const a = P[(i + n - 1) % n], b = P[i], c = P[(i + 1) % n];
      const ux = b[0] - a[0], uy = b[1] - a[1], vx = c[0] - b[0], vy = c[1] - b[1];
      const lu = Math.hypot(ux, uy), lv = Math.hypot(vx, vy); if (lu < 1e-9 || lv < 1e-9) continue;
      const cr = (ux * vy - uy * vx) / (lu * lv), dt = (ux * vx + uy * vy) / (lu * lv);
      if (Math.abs(cr) > lim || dt < 0) out.push(b);
    }
  }
  return out;
}
function dogbone(pts, corners, r, minTurnDeg = 25) {
  if (!corners.length) return pts;
  const n = pts.length, out = [], lim = Math.sin(minTurnDeg * Math.PI / 180);
  for (let i = 0; i < n; i++) {
    const a = pts[(i + n - 1) % n], b = pts[i], c = pts[(i + 1) % n];
    out.push(b);
    const ux = b[0] - a[0], uy = b[1] - a[1], vx = c[0] - b[0], vy = c[1] - b[1];
    const lu = Math.hypot(ux, uy), lv = Math.hypot(vx, vy); if (lu < 1e-9 || lv < 1e-9) continue;
    const cr = (ux * vy - uy * vx) / (lu * lv), dt = (ux * vx + uy * vy) / (lu * lv);
    if (!(Math.abs(cr) > lim || dt < 0)) continue;
    // The matching shape corner is the nearest one, which for a sharp tool-path corner is r / sin(half angle)
    // away along the bisector. Skip if none is close enough to be this corner.
    let q = null, qd = Infinity;
    for (const k of corners) { const d = Math.hypot(k[0] - b[0], k[1] - b[1]); if (d < qd) { qd = d; q = k; } }
    if (!q || qd > r * 6 || qd < r + 1e-3) continue;
    const t = (qd - r) / qd, e = [b[0] + (q[0] - b[0]) * t, b[1] + (q[1] - b[1]) * t];
    out.push(e, [b[0], b[1]]);
  }
  return out;
}

/* ---------------- material simulation ---------------- */
// Carves a height map of the stock top: h[j * nx + i] is the surface Z (0 = top, -stock.t = through) at the
// center of cell (i, j), with cell (0, 0) at the stock's lower-left corner. Each move sweeps the bit along a
// straight line: a flat end mill cuts a disc, a V-bit a cone. paths is [{ tp, moves }].
function newSim(stock, opts = {}) {
  const maxCells = opts.maxCells || 1e6;
  const res = Math.max(opts.res || 0.1, Math.sqrt(stock.w * stock.h / maxCells));
  const nx = Math.max(2, Math.ceil(stock.w / res)), ny = Math.max(2, Math.ceil(stock.h / res));
  return { nx, ny, res, h: new Float32Array(nx * ny), floor: -stock.t };
}
// Carve one straight move a -> b ({x, y, z}) of a bit with radius R into sim. tanH is tan(half the V angle) for a
// V-bit, or 0 for a flat end mill. Returns the range of rows it touched as [j0, j1], or null.
// tanH > 0: V-bit; ball: ball nose; else flat. prof(d) is how far above the tip the cutter edge is at distance d.
function carveMove(sim, a, b, R, tanH, ball) {
  if (a.z >= 0 && b.z >= 0) return null;
  const { nx, ny, res, h, floor } = sim, vb = tanH > 0 || !!ball;
  const prof = ball ? (d => R - Math.sqrt(Math.max(0, R * R - d * d))) : (d => d / tanH);
  const dx = b.x - a.x, dy = b.y - a.y, L2 = dx * dx + dy * dy;
  const i0 = Math.max(0, Math.floor((Math.min(a.x, b.x) - R) / res)), i1 = Math.min(nx - 1, Math.ceil((Math.max(a.x, b.x) + R) / res));
  const j0 = Math.max(0, Math.floor((Math.min(a.y, b.y) - R) / res)), j1 = Math.min(ny - 1, Math.ceil((Math.max(a.y, b.y) + R) / res));
  if (i1 < i0 || j1 < j0) return null;
  for (let j = j0; j <= j1; j++) {
    const cy = (j + 0.5) * res;
    for (let i = i0; i <= i1; i++) {
      const cx = (i + 0.5) * res;
      let z;
      if (L2 < 1e-12) {
        const d = Math.hypot(cx - a.x, cy - a.y); if (d > R) continue;
        z = Math.min(a.z, b.z) + (vb ? prof(d) : 0);
      } else if (!vb && Math.abs(b.z - a.z) < 1e-9) {
        let t = ((cx - a.x) * dx + (cy - a.y) * dy) / L2; t = t < 0 ? 0 : t > 1 ? 1 : t;
        const ex = a.x + t * dx - cx, ey = a.y + t * dy - cy; if (ex * ex + ey * ey > R * R) continue;
        z = a.z;
      } else {
        // sloped or V-bit move: lowest point of the swept tool over this cell (sampled along the move)
        let t = ((cx - a.x) * dx + (cy - a.y) * dy) / L2; t = t < 0 ? 0 : t > 1 ? 1 : t;
        const span = R / Math.sqrt(L2) + 1e-9; z = Infinity;
        const ta = Math.max(0, t - span), tb = Math.min(1, t + span), n = Math.max(2, Math.ceil((tb - ta) * Math.sqrt(L2) / (res * 0.5)));
        for (let k = 0; k <= n; k++) {
          const u = ta + (tb - ta) * k / n, d = Math.hypot(a.x + u * dx - cx, a.y + u * dy - cy);
          if (d > R) continue;
          const zz = a.z + u * (b.z - a.z) + (vb ? prof(d) : 0); if (zz < z) z = zz;
        }
        if (z === Infinity) continue;
      }
      const k = j * nx + i; if (z < h[k]) h[k] = z < floor ? floor : z;
    }
  }
  return [j0, j1];
}
const bitTan = tp => tp.toolKind === 'vbit' ? Math.tan(Math.max(10, Math.min(170, tp.vAngle)) / 2 * Math.PI / 180) : 0;
function simulate(stock, paths, opts = {}) {
  const sim = newSim(stock, opts);
  for (const { tp, moves } of paths) {
    const R = tp.toolDia / 2, tanH = bitTan(tp);
    let p = null; const ball = tp.toolKind === 'ball';
    for (const m of moves) { if (p) carveMove(sim, p, m, R, tanH, ball); p = m; }
  }
  return sim;
}

/* ---------------- 3D models (STL) ---------------- */
// Reads binary or ASCII STL. Returns a Float32Array of triangles: x0 y0 z0 x1 y1 z1 x2 y2 z2 per triangle.
function parseSTL(data) {
  const buf = typeof data === 'string' ? null : (data instanceof ArrayBuffer ? data : data.buffer.slice(data.byteOffset, data.byteOffset + data.byteLength));
  if (buf && buf.byteLength >= 84) {
    const dv = new DataView(buf), n = dv.getUint32(80, true);
    if (84 + n * 50 === buf.byteLength) {
      const out = new Float32Array(n * 9);
      for (let i = 0; i < n; i++) for (let k = 0; k < 9; k++) out[i * 9 + k] = dv.getFloat32(84 + i * 50 + 12 + k * 4, true);
      return out;
    }
  }
  const text = typeof data === 'string' ? data : new TextDecoder().decode(new Uint8Array(buf));
  const v = []; const re = /vertex\s+(\S+)\s+(\S+)\s+(\S+)/g; let m;
  while ((m = re.exec(text))) v.push(+m[1], +m[2], +m[3]);
  return new Float32Array(v.length - v.length % 9 ? v.slice(0, v.length - v.length % 9) : v);
}
// Top-down height map of the triangles on a grid of at most maxCells cells along the longer side.
// Returns { nx, ny, w, h, zr, data } with data[j * nx + i] in 0..1 (1 = highest point) or -1 where empty.
function stlHeightmap(tris, maxCells = 200) {
  let x0 = Infinity, y0 = Infinity, z0 = Infinity, x1 = -Infinity, y1 = -Infinity, z1 = -Infinity;
  for (let i = 0; i < tris.length; i += 3) { const x = tris[i], y = tris[i + 1], z = tris[i + 2]; if (x < x0) x0 = x; if (x > x1) x1 = x; if (y < y0) y0 = y; if (y > y1) y1 = y; if (z < z0) z0 = z; if (z > z1) z1 = z; }
  const w = x1 - x0, h = y1 - y0, zr = z1 - z0;
  if (!(w > 0 && h > 0)) return null;
  const res = Math.max(w, h) / maxCells, nx = Math.max(2, Math.round(w / res)), ny = Math.max(2, Math.round(h / res));
  const sx = w / nx, sy = h / ny, top = new Float32Array(nx * ny).fill(-Infinity);
  for (let t = 0; t < tris.length; t += 9) {
    const ax = (tris[t] - x0) / sx - 0.5, ay = (tris[t + 1] - y0) / sy - 0.5, az = tris[t + 2];
    const bx = (tris[t + 3] - x0) / sx - 0.5, by = (tris[t + 4] - y0) / sy - 0.5, bz = tris[t + 5];
    const cx = (tris[t + 6] - x0) / sx - 0.5, cy = (tris[t + 7] - y0) / sy - 0.5, cz = tris[t + 8];
    const den = (by - cy) * (ax - cx) + (cx - bx) * (ay - cy); if (Math.abs(den) < 1e-12) continue;
    const i0 = Math.max(0, Math.ceil(Math.min(ax, bx, cx))), i1 = Math.min(nx - 1, Math.floor(Math.max(ax, bx, cx)));
    const j0 = Math.max(0, Math.ceil(Math.min(ay, by, cy))), j1 = Math.min(ny - 1, Math.floor(Math.max(ay, by, cy)));
    for (let j = j0; j <= j1; j++) for (let i = i0; i <= i1; i++) {
      const l1 = ((by - cy) * (i - cx) + (cx - bx) * (j - cy)) / den, l2 = ((cy - ay) * (i - cx) + (ax - cx) * (j - cy)) / den, l3 = 1 - l1 - l2;
      if (l1 < -1e-6 || l2 < -1e-6 || l3 < -1e-6) continue;
      const z = l1 * az + l2 * bz + l3 * cz, k = j * nx + i; if (z > top[k]) top[k] = z;
    }
  }
  const data = new Float32Array(nx * ny);
  for (let k = 0; k < data.length; k++) data[k] = top[k] === -Infinity ? -1 : zr > 0 ? (top[k] - z0) / zr : 1;
  return { nx, ny, w, h, zr, data };
}
// Surface Z of a placed model at grid cell (i, j), clamped to the grid. Empty cells are the model's base.
function modelZ(m, hm, i, j) {
  i = i < 0 ? 0 : i >= hm.nx ? hm.nx - 1 : i; j = j < 0 ? 0 : j >= hm.ny ? hm.ny - 1 : j;
  const v = hm.data[j * hm.nx + i]; return -m.depth * (1 - (v < 0 ? 0 : v));
}
// Lowest Z the bit's tip may reach above each cell of the model grid without cutting into the surface.
function toolLimit(m, hm, tool) {
  const { nx, ny } = hm, cx = m.w / nx, cy = m.h / ny, R = tool.dia / 2, out = new Float32Array(nx * ny);
  const tanH = tool.kind === 'vbit' ? Math.tan(Math.max(10, Math.min(170, tool.angle || 90)) / 2 * Math.PI / 180) : 0;
  const prof = tool.kind === 'ball' ? (d => R - Math.sqrt(Math.max(0, R * R - d * d))) : tanH > 0 ? (d => d / tanH) : (() => 0);
  // Cells up to half a cell past the bit's edge count too, so steep walls between cell centers aren't gouged.
  const pad = 0.5 * Math.hypot(cx, cy), disc = []; const ri = Math.ceil((R + pad) / cx), rj = Math.ceil((R + pad) / cy);
  for (let dj = -rj; dj <= rj; dj++) for (let di = -ri; di <= ri; di++) { const d = Math.hypot(di * cx, dj * cy); if (d <= R + pad + 1e-9) disc.push([di, dj, prof(Math.max(0, Math.min(d - pad, R)))]); }
  for (let j = 0; j < ny; j++) for (let i = 0; i < nx; i++) {
    let z = -Infinity; for (const [di, dj, p] of disc) { const v = modelZ(m, hm, i + di, j + dj) - p; if (v > z) z = v; }
    out[j * nx + i] = Math.min(0, z);
  }
  return out;
}
// 3D toolpaths over model shapes. tp.type 'rough3d': flat bit, layers stepdown apart, leaving tp.leave on the
// surface; 'finish3d': one pass following the surface (ball nose is best). Rows run along X, stepover apart.
function model3dToolpath(tp, shapes, env) {
  const stock = env.stock, models = env.models || {}, warnings = [], moves = [];
  const ms = shapes.filter(s => s.type === 'model' && models[s.key]);
  if (!ms.length) return { moves, warnings: ['3D toolpaths need an imported 3D model (STL). Select one and try again.'] };
  const safe = stock.safeZ, so = Math.max(0.05, tp.toolDia * Math.min(100, Math.max(2, tp.stepover)) / 100);
  const tool = { kind: tp.toolKind, dia: tp.toolDia, angle: tp.vAngle };
  if (tp.type === 'finish3d' && tp.toolKind === 'flat') warnings.push('A flat bit leaves steps on curved surfaces. A ball nose bit gives a smooth finish.');
  const mv = (t, x, y, z) => moves.push({ t, x, y, z });
  for (const m of ms) {
    const hm = models[m.key], lim = toolLimit(m, hm, tool), cx = m.w / hm.nx, cy = m.h / hm.ny;
    if (m.depth > stock.t + 1e-6) warnings.push(`${m.name} is deeper than the stock.`);
    const at = (x, y) => { // bilinear tool limit at a point in stock coordinates
      const u = (x - m.x) / cx - 0.5, v = (y - m.y) / cy - 0.5, i = Math.floor(u), j = Math.floor(v), fu = u - i, fv = v - j;
      const g = (a, b) => lim[Math.min(hm.ny - 1, Math.max(0, b)) * hm.nx + Math.min(hm.nx - 1, Math.max(0, a))];
      return (g(i, j) * (1 - fu) + g(i + 1, j) * fu) * (1 - fv) + (g(i, j + 1) * (1 - fu) + g(i + 1, j + 1) * fu) * fv;
    };
    const rows = []; const nr = Math.max(1, Math.ceil(m.h / so));
    for (let r = 0; r <= nr; r++) rows.push(m.y + m.h * r / nr);
    const sx = Math.max(0.1, Math.min(cx, so) / 2), nsx = Math.max(2, Math.ceil(m.w / sx));
    const row = (y, rev) => { const pts = []; for (let k = 0; k <= nsx; k++) { const x = m.x + m.w * (rev ? nsx - k : k) / nsx; pts.push([x, y, at(x, y)]); } return pts; };
    // Drops points whose Z is within 0.005 of a straight line between the points kept around them (RDP on x, z).
    const simplify = pts => {
      const keep = new Uint8Array(pts.length); keep[0] = keep[pts.length - 1] = 1; const st = [[0, pts.length - 1]];
      while (st.length) {
        const [a, b] = st.pop(); let wi = -1, wd = 0.005;
        for (let k = a + 1; k < b; k++) { const t = (pts[k][0] - pts[a][0]) / ((pts[b][0] - pts[a][0]) || 1e-9); const d = Math.abs(pts[a][2] + t * (pts[b][2] - pts[a][2]) - pts[k][2]); if (d > wd) { wd = d; wi = k; } }
        if (wi > 0) { keep[wi] = 1; st.push([a, wi], [wi, b]); }
      }
      return pts.filter((p, k) => keep[k]);
    };
    const levels = [];
    if (tp.type === 'rough3d') { const sd = Math.max(0.05, tp.stepdown); let d = 0; const bottom = m.depth; while (d < bottom - 1e-9) { d = Math.min(bottom, d + sd); levels.push(-d); } }
    else levels.push(-Infinity);
    const leave = tp.type === 'rough3d' ? Math.max(0, tp.leave == null ? 0.5 : tp.leave) : 0;
    let prev = 0;
    for (const L of levels) {
      let down = false;
      rows.forEach((y, r) => {
        let pts = row(y, r % 2 === 1).map(p => [p[0], p[1], Math.max(L, p[2] + leave)]);
        if (tp.type === 'rough3d' && pts.every(p => p[2] >= prev - 1e-6)) { // nothing left to cut on this row at this level
          if (down) { const e = moves[moves.length - 1]; mv('rapid', e.x, e.y, safe); down = false; }
          return;
        }
        pts = simplify(pts);
        if (!down) { mv('rapid', pts[0][0], pts[0][1], safe); mv('plunge', pts[0][0], pts[0][1], pts[0][2]); down = true; }
        else { // step over to the next row at the model edge, high enough to clear the surface in between
          const e = moves[moves.length - 1], zm = Math.max(L, at(pts[0][0], (e.y + pts[0][1]) / 2) + leave);
          const zl = Math.max(e.z, pts[0][2], zm); if (zl > e.z + 1e-9) mv('cut', e.x, e.y, zl);
          mv('cut', pts[0][0], pts[0][1], zl);
        }
        for (const p of pts) mv('cut', p[0], p[1], p[2]);
      });
      if (down) mv('rapid', moves[moves.length - 1].x, moves[moves.length - 1].y, safe);
      prev = L;
    }
  }
  return { moves, warnings };
}

/* ---------------- DXF import ---------------- */
// Reads the 2D outlines from an ASCII DXF: LINE, ARC, CIRCLE, LWPOLYLINE and POLYLINE (with bulges), ELLIPSE
// and SPLINE in the ENTITIES section. Lines and arcs that meet end to end are joined into chains. Returns
// { units: 'mm' | 'in' | null, scale (mm per drawing unit, or null), items: [{ layer, pts, closed }], skipped: { TYPE: count } }.
const DXF_UNITS = { 1: ['in', 25.4], 2: ['ft', 304.8], 4: ['mm', 1], 5: ['cm', 10], 6: ['m', 1000] };
function parseDXF(text, tol = 0.01) {
  const lines = String(text).split(/\r?\n/);
  const pairs = [];
  for (let i = 0; i + 1 < lines.length; i += 2) { const c = parseInt(lines[i].trim(), 10); if (!isFinite(c)) throw new Error('This does not look like a text DXF file (binary DXF is not supported).'); pairs.push([c, lines[i + 1].trim()]); }
  let units = null, scale = null;
  // header units
  for (let i = 0; i < pairs.length - 1; i++) if (pairs[i][0] === 9 && pairs[i][1] === '$INSUNITS') { const u = DXF_UNITS[parseInt(pairs[i + 1][1], 10)]; if (u) { units = u[0]; scale = u[1]; } break; }
  // entities section
  let k = pairs.findIndex((p, i) => p[0] === 2 && p[1] === 'ENTITIES' && i > 0 && pairs[i - 1][0] === 0 && pairs[i - 1][1] === 'SECTION');
  if (k < 0) throw new Error('No ENTITIES section found in this DXF.');
  const ents = []; let cur = null;
  for (k++; k < pairs.length; k++) {
    const [c, v] = pairs[k];
    if (c === 0) { if (v === 'ENDSEC') break; cur = { type: v, g: [] }; ents.push(cur); }
    else if (cur) cur.g.push([c, v]);
  }
  const num = (e, c, d = 0) => { const p = e.g.find(q => q[0] === c); return p ? parseFloat(p[1]) : d; };
  const all = (e, c) => e.g.filter(q => q[0] === c).map(q => parseFloat(q[1]));
  const arcPts = (cx, cy, r, a0, sweep) => { // sweep in radians, positive = counter-clockwise
    const n = Math.max(2, Math.ceil(Math.abs(sweep) / (2 * Math.acos(Math.max(-1, 1 - tol / Math.max(r, tol))))));
    const o = []; for (let i = 0; i <= n; i++) { const a = a0 + sweep * i / n; o.push([cx + r * Math.cos(a), cy + r * Math.sin(a)]); } return o;
  };
  const bulgePts = (p1, p2, b) => {
    if (Math.abs(b) < 1e-9) return [p1, p2];
    const s = (1 / b - b) / 2, cx = (p1[0] + p2[0]) / 2 - s * (p2[1] - p1[1]) / 2, cy = (p1[1] + p2[1]) / 2 + s * (p2[0] - p1[0]) / 2;
    const r = Math.hypot(p1[0] - cx, p1[1] - cy), a0 = Math.atan2(p1[1] - cy, p1[0] - cx);
    const o = arcPts(cx, cy, r, a0, 4 * Math.atan(b)); o[o.length - 1] = p2.slice(); return o;
  };
  const vertsToPts = (vs, closed) => { // vs: [{ x, y, b }]
    const o = [];
    const n = vs.length, lim = closed ? n : n - 1;
    if (n === 1) return [[vs[0].x, vs[0].y]];
    for (let i = 0; i < lim; i++) { const a = vs[i], b = vs[(i + 1) % n]; const seg = bulgePts([a.x, a.y], [b.x, b.y], a.b || 0); if (o.length) seg.shift(); o.push(...seg); }
    if (closed && o.length > 1 && Math.hypot(o[0][0] - o[o.length - 1][0], o[0][1] - o[o.length - 1][1]) < 1e-9) o.pop();
    return o;
  };
  const pieces = [], closedItems = [], skipped = {};
  const layerOf = e => { const p = e.g.find(q => q[0] === 8); return p ? p[1] : '0'; };
  for (let i = 0; i < ents.length; i++) {
    const e = ents[i], L = layerOf(e);
    switch (e.type) {
      case 'LINE': pieces.push({ layer: L, pts: [[num(e, 10), num(e, 20)], [num(e, 11), num(e, 21)]] }); break;
      case 'CIRCLE': { const r = num(e, 40); if (r > 0) { const p = arcPts(num(e, 10), num(e, 20), r, 0, 2 * Math.PI); p.pop(); closedItems.push({ layer: L, pts: p, closed: true }); } break; }
      case 'ARC': {
        const r = num(e, 40); if (!(r > 0)) break;
        const a0 = num(e, 50) * Math.PI / 180; let a1 = num(e, 51) * Math.PI / 180; while (a1 <= a0) a1 += 2 * Math.PI;
        pieces.push({ layer: L, pts: arcPts(num(e, 10), num(e, 20), r, a0, a1 - a0) }); break;
      }
      case 'LWPOLYLINE': {
        const closed = (num(e, 70) & 1) === 1, vs = []; let v = null;
        for (const [c, val] of e.g) { if (c === 10) { v = { x: parseFloat(val), y: 0, b: 0 }; vs.push(v); } else if (c === 20 && v) v.y = parseFloat(val); else if (c === 42 && v) v.b = parseFloat(val); }
        if (vs.length < 2) break;
        const pts = vertsToPts(vs, closed);
        (closed ? closedItems : pieces).push({ layer: L, pts, closed });
        break;
      }
      case 'POLYLINE': {
        const flags = num(e, 70); if (flags & (16 | 64)) { skipped.MESH = (skipped.MESH || 0) + 1; break; }
        const closed = (flags & 1) === 1, vs = [];
        while (i + 1 < ents.length && ents[i + 1].type === 'VERTEX') { i++; const ve = ents[i]; if (num(ve, 70) & 16) continue; vs.push({ x: num(ve, 10), y: num(ve, 20), b: num(ve, 42) }); }
        if (i + 1 < ents.length && ents[i + 1].type === 'SEQEND') i++;
        if (vs.length < 2) break;
        (closed ? closedItems : pieces).push({ layer: L, pts: vertsToPts(vs, closed), closed });
        break;
      }
      case 'ELLIPSE': {
        const cx = num(e, 10), cy = num(e, 20), mx = num(e, 11), my = num(e, 21), ratio = num(e, 40, 1);
        let t0 = num(e, 41, 0), t1 = num(e, 42, 2 * Math.PI); while (t1 <= t0) t1 += 2 * Math.PI;
        const a = Math.hypot(mx, my), rot = Math.atan2(my, mx), b = a * ratio;
        const full = Math.abs(t1 - t0 - 2 * Math.PI) < 1e-6;
        const n = Math.max(8, Math.ceil((t1 - t0) / (2 * Math.acos(Math.max(-1, 1 - tol / Math.max(a, tol))))));
        const pts = []; for (let j = 0; j <= n; j++) { const t = t0 + (t1 - t0) * j / n, x = a * Math.cos(t), y = b * Math.sin(t); pts.push([cx + x * Math.cos(rot) - y * Math.sin(rot), cy + x * Math.sin(rot) + y * Math.cos(rot)]); }
        if (full) { pts.pop(); closedItems.push({ layer: L, pts, closed: true }); } else pieces.push({ layer: L, pts });
        break;
      }
      case 'SPLINE': {
        const deg = num(e, 71, 3), knots = all(e, 40), wts = all(e, 41);
        const cx = all(e, 10), cy = all(e, 20), fx = all(e, 11), fy = all(e, 21);
        let pts;
        if (cx.length > deg && knots.length === cx.length + deg + 1) pts = nurbsPts(deg, knots, cx.map((x, j) => [x, cy[j]]), wts.length === cx.length ? wts : null, tol);
        else if (fx.length >= 2) pts = fx.map((x, j) => [x, fy[j]]);
        else { skipped.SPLINE = (skipped.SPLINE || 0) + 1; break; }
        const closed = (num(e, 70) & 1) === 1 || Math.hypot(pts[0][0] - pts[pts.length - 1][0], pts[0][1] - pts[pts.length - 1][1]) < 1e-9;
        if (closed) { if (Math.hypot(pts[0][0] - pts[pts.length - 1][0], pts[0][1] - pts[pts.length - 1][1]) < 1e-9) pts.pop(); closedItems.push({ layer: L, pts, closed: true }); }
        else pieces.push({ layer: L, pts });
        break;
      }
      case 'VERTEX': case 'SEQEND': case 'POINT': break;
      default: skipped[e.type] = (skipped[e.type] || 0) + 1;
    }
  }
  // join open pieces end to end (per layer)
  let ext = 0; for (const p of pieces) for (const q of p.pts) ext = Math.max(ext, Math.abs(q[0]), Math.abs(q[1]));
  const eps = Math.max(1e-6, ext * 1e-6, tol / 10);
  const same = (a, b) => Math.abs(a[0] - b[0]) <= eps && Math.abs(a[1] - b[1]) <= eps;
  const used = new Uint8Array(pieces.length), items = closedItems.slice();
  for (let i = 0; i < pieces.length; i++) {
    if (used[i]) continue; used[i] = 1;
    let chain = pieces[i].pts.slice(); const L = pieces[i].layer;
    for (let grow = true; grow;) {
      grow = false;
      for (let j = 0; j < pieces.length; j++) {
        if (used[j] || pieces[j].layer !== L) continue;
        const q = pieces[j].pts, end = chain[chain.length - 1], st = chain[0];
        if (same(end, q[0])) chain = chain.concat(q.slice(1));
        else if (same(end, q[q.length - 1])) chain = chain.concat(q.slice(0, -1).reverse());
        else if (same(st, q[q.length - 1])) chain = q.slice(0, -1).concat(chain);
        else if (same(st, q[0])) chain = q.slice(1).reverse().concat(chain);
        else continue;
        used[j] = 1; grow = true;
      }
    }
    const closed = chain.length > 2 && same(chain[0], chain[chain.length - 1]);
    if (closed) chain.pop();
    items.push({ layer: L, pts: chain, closed });
  }
  return { units, scale, items: items.filter(it => it.pts.length >= (it.closed ? 3 : 2)), skipped };
}
// Points along a (rational) B-spline, de Boor's algorithm, sampled finely enough for tol.
function nurbsPts(p, U, P, W, tol) {
  const n = P.length - 1, w = W || P.map(() => 1);
  const t0 = U[p], t1 = U[n + 1];
  const H = P.map((q, i) => [q[0] * w[i], q[1] * w[i], w[i]]);
  const at = t => {
    let k = p; while (k < n && U[k + 1] <= t) k++;
    const d = []; for (let j = 0; j <= p; j++) d.push(H[j + k - p].slice());
    for (let r = 1; r <= p; r++) for (let j = p; j >= r; j--) {
      const i = j + k - p, den = U[i + p - r + 1] - U[i], a = den > 0 ? (t - U[i]) / den : 0;
      for (let c = 0; c < 3; c++) d[j][c] = (1 - a) * d[j - 1][c] + a * d[j][c];
    }
    return [d[p][0] / d[p][2], d[p][1] / d[p][2]];
  };
  let len = 0; for (let i = 1; i <= n; i++) len += Math.hypot(P[i][0] - P[i - 1][0], P[i][1] - P[i - 1][1]);
  const N = Math.min(5000, Math.max(8 * n, Math.ceil(len / Math.max(tol * 20, 1e-3))));
  const o = []; for (let i = 0; i <= N; i++) o.push(at(i === N ? t1 - 1e-12 * (t1 - t0) : t0 + (t1 - t0) * i / N));
  o[N] = at(t1 - 1e-9 * (t1 - t0));
  return rdp(o, tol / 2);
}

// Group closed outlines into shapes: each outer outline with the holes directly inside it.
function groupContours(contours) {
  const A = c => { let a = 0; for (let i = 0, j = c.length - 1; i < c.length; j = i++) a += c[j][0] * c[i][1] - c[i][0] * c[j][1]; return Math.abs(a / 2); };
  const inside = (pt, c) => { let ins = false; for (let i = 0, j = c.length - 1; i < c.length; j = i++) { const [xi, yi] = c[i], [xj, yj] = c[j]; if ((yi > pt[1]) !== (yj > pt[1]) && pt[0] < (xj - xi) * (pt[1] - yi) / (yj - yi) + xi) ins = !ins; } return ins; };
  const order = contours.map((c, i) => ({ c, i, a: A(c) })).sort((x, y) => y.a - x.a);
  const parent = new Map(), depth = new Map();
  order.forEach((o, k) => {
    let par = null;
    for (let m = k - 1; m >= 0; m--) if (inside(o.c[0], order[m].c)) { par = order[m]; break; }
    parent.set(o.i, par ? par.i : null); depth.set(o.i, par ? depth.get(par.i) + 1 : 0);
  });
  const groups = new Map();
  for (const o of order) { const d = depth.get(o.i); if (d % 2 === 0) groups.set(o.i, [o.c]); else groups.get(parent.get(o.i)).push(o.c); }
  return [...groups.values()];
}

// Trace a grayscale image (0 = black, 255 = white) into outlines in pixel units (Y down). Dark pixels are
// solid unless invert is set. Specks smaller than minArea square pixels are dropped.
function traceImage(gray, W, H, opts = {}) {
  const thr = opts.threshold == null ? 128 : opts.threshold, inv = !!opts.invert;
  const fill = new Uint8Array(W * H);
  for (let k = 0; k < W * H; k++) fill[k] = (gray[k] < thr) !== inv ? 1 : 0;
  const loops = traceBitmap(fill, W, H);
  const min = opts.minArea == null ? 16 : opts.minArea;
  const area = c => { let a = 0; for (let i = 0, j = c.length - 1; i < c.length; j = i++) a += c[j][0] * c[i][1] - c[i][0] * c[j][1]; return Math.abs(a / 2); };
  return loops.filter(l => area(l) >= min).map(l => simplifyClosed(l, opts.smooth == null ? 0.75 : opts.smooth)).filter(l => l.length >= 3);
}
// Otsu's threshold for a grayscale image.
function otsu(gray) {
  const h = new Array(256).fill(0); for (const v of gray) h[v]++;
  const N = gray.length; let sum = 0; for (let i = 0; i < 256; i++) sum += i * h[i];
  let sB = 0, wB = 0, best = 0, thr = 128;
  for (let t = 0; t < 256; t++) { wB += h[t]; if (!wB) continue; const wF = N - wB; if (!wF) break; sB += t * h[t]; const mB = sB / wB, mF = (sum - sB) / wF, v = wB * wF * (mB - mF) ** 2; if (v > best) { best = v; thr = t + 1; } }
  return thr;
}

/* ---------------- nesting ---------------- */
// Packs parts onto the stock, largest first, each at the lowest then leftmost spot where it fits
// (no-fit polygons from Minkowski sums). parts: [{ id, contours }] in mm. Each part keeps at least gap from
// the others and margin from the stock edge, and may turn by any of the given angles.
// Returns { placed: [{ id, rot, tx, ty }], unplaced: [id] }: a point p of a part moves to R(rot) p + (tx, ty).
function nest(parts, opts) {
  const W = opts.w, H = opts.h, gap = Math.max(0, opts.gap || 0), margin = Math.max(0, opts.margin || 0);
  const rots = opts.rotations && opts.rotations.length ? opts.rotations : [0];
  const simp = Math.max(0.05, opts.simplify || 0.4);
  const outerOf = cs => { // solid footprint: outer outlines only, grown by half the gap
    const reg = unionPaths(cs.filter(c => c.length >= 3).map(toCl));
    const outs = reg.filter(p => CL.Clipper.Orientation(p));
    const grown = offsetPaths(outs.length ? outs : reg, gap / 2 + simp);
    return unionPaths(grown).filter(p => CL.Clipper.Orientation(p)).map(p => toCl(simplifyClosed(fromCl(p), simp)));
  };
  const cross = (o, a, b) => (a.X - o.X) * (b.Y - o.Y) - (a.Y - o.Y) * (b.X - o.X);
  const isConvex = p => { let sg = 0; for (let i = 0; i < p.length; i++) { const c = cross(p[i], p[(i + 1) % p.length], p[(i + 2) % p.length]); if (c) { if (sg && Math.sign(c) !== sg) return false; sg = Math.sign(c); } } return true; };
  const hull = pts => { // Andrew's monotone chain, counter-clockwise
    pts.sort((a, b) => a.X - b.X || a.Y - b.Y); const lo = [], up = [];
    for (const p of pts) { while (lo.length > 1 && cross(lo[lo.length - 2], lo[lo.length - 1], p) <= 0) lo.pop(); lo.push(p); }
    for (let i = pts.length - 1; i >= 0; i--) { const p = pts[i]; while (up.length > 1 && cross(up[up.length - 2], up[up.length - 1], p) <= 0) up.pop(); up.push(p); }
    return lo.slice(0, -1).concat(up.slice(0, -1));
  };
  const rot = (pts, deg) => { const a = deg * Math.PI / 180, c = Math.cos(a), s = Math.sin(a); return pts.map(([x, y]) => [x * c - y * s, x * s + y * c]); };
  const area = paths => paths.reduce((t, p) => t + Math.abs(CL.Clipper.Area(p)), 0);
  const items = parts.map(pt => ({ id: pt.id, contours: pt.contours, a: area(outerOf(pt.contours)) })).sort((x, y) => y.a - x.a);
  const placed = [], unplaced = [], fixed = []; // fixed: footprints already on the stock (clipper ints)
  const lo = margin - gap / 2 - simp + 0.05;
  for (const it of items) {
    let best = null;
    for (const deg of rots) {
      const fp = outerOf(it.contours.map(c => rot(c, deg)));
      if (!fp.length) continue;
      let x0 = Infinity, y0 = Infinity, x1 = -Infinity, y1 = -Infinity;
      for (const p of fp) for (const q of p) { x0 = Math.min(x0, q.X); y0 = Math.min(y0, q.Y); x1 = Math.max(x1, q.X); y1 = Math.max(y1, q.Y); }
      // inner-fit rectangle: where the reference point can go with the footprint inside the stock
      const ix0 = Math.round(lo * SC) - x0, iy0 = Math.round(lo * SC) - y0, ix1 = Math.round((W - lo) * SC) - x1, iy1 = Math.round((H - lo) * SC) - y1;
      if (ix1 < ix0 || iy1 < iy0) continue;
      const ifp = [[{ X: ix0, Y: iy0 }, { X: ix1, Y: iy0 }, { X: ix1, Y: iy1 }, { X: ix0, Y: iy1 }]];
      let feasible = ifp;
      if (fixed.length) {
        const neg = fp.map(p => p.map(q => ({ X: -q.X, Y: -q.Y })));
        const nfps = [];
        for (const f of fixed) for (const a of f) for (const b of neg) {
          if (isConvex(a) && isConvex(b)) { const pts = []; for (const p of a) for (const q of b) pts.push({ X: p.X + q.X, Y: p.Y + q.Y }); nfps.push(hull(pts)); continue; }
          const sum = CL.Clipper.MinkowskiSum(b, a, true);
          sum.push(a.map(q => ({ X: q.X + b[0].X, Y: q.Y + b[0].Y }))); // fill the inside of the sweep
          nfps.push(...unionPaths(sum));
        }
        const blocked = nfps;
        const c = new CL.Clipper(); c.AddPaths(ifp, CL.PolyType.ptSubject, true); c.AddPaths(blocked, CL.PolyType.ptClip, true);
        feasible = new CL.Paths(); c.Execute(CL.ClipType.ctDifference, feasible, CL.PolyFillType.pftNonZero, CL.PolyFillType.pftNonZero);
      }
      for (const p of feasible) for (const q of p) {
        const top = q.Y + y1, right = q.X + x1;
        const score = top * 4 + right;
        if (!best || score < best.score) best = { score, deg, tx: q.X, ty: q.Y, fp };
      }
    }
    if (!best) { unplaced.push(it.id); continue; }
    fixed.push(best.fp.map(p => p.map(q => ({ X: q.X + best.tx, Y: q.Y + best.ty }))));
    placed.push({ id: it.id, rot: best.deg, tx: best.tx / SC, ty: best.ty / SC });
  }
  return { placed, unplaced };
}

/* ---------------- machines ---------------- */
// Travel and speed limits. Values are starting guesses: check them against your machine ($110-$112 and $130-$132 in GRBL).
const MACHINES = [
  { id: 's3xxl', name: 'Shapeoko 3 XXL', x: 838.2, y: 838.2, z: 95.25, maxXY: 5000, maxZ: 2500, rapid: 5000 },
  { id: 's4xxl', name: 'Shapeoko 4 XXL', x: 838.2, y: 838.2, z: 95.25, maxXY: 5000, maxZ: 2500, rapid: 5000 },
  { id: 'custom', name: 'Custom machine', x: 838.2, y: 838.2, z: 95.25, maxXY: 5000, maxZ: 2500, rapid: 5000 }
];

/* ---------------- export ---------------- */
// items: [{ name, closed, contours, circle? {cx, cy, r} }] in mm, Y up. units: 'mm' or 'in'.
const fmtNum = v => String(+v.toFixed(4));
function exportSVG(items, stock, units = 'mm') {
  const f = units === 'in' ? 1 / 25.4 : 1, W = stock.w * f, H = stock.h * f;
  const P = ([x, y]) => `${fmtNum(x * f)} ${fmtNum((stock.h - y) * f)}`;
  const esc = t => String(t).replace(/[&<>"]/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c]));
  const body = items.map(it => {
    if (it.circle) return `  <circle id="${esc(it.name)}" cx="${fmtNum(it.circle.cx * f)}" cy="${fmtNum((stock.h - it.circle.cy) * f)}" r="${fmtNum(it.circle.r * f)}"/>`;
    const d = it.contours.filter(c => c.length >= 2).map(c => 'M' + c.map(P).join(' L') + (it.closed ? ' Z' : '')).join(' ');
    return `  <path id="${esc(it.name)}" d="${d}"${it.closed ? ' fill-rule="evenodd"' : ''}/>`;
  });
  return `<?xml version="1.0" encoding="UTF-8"?>
<svg xmlns="http://www.w3.org/2000/svg" width="${fmtNum(W)}${units}" height="${fmtNum(H)}${units}" viewBox="0 0 ${fmtNum(W)} ${fmtNum(H)}">
<g fill="none" stroke="#000" stroke-width="${units === 'in' ? 0.01 : 0.25}">
${body.join('\n')}
</g>
</svg>
`;
}
// A small DXF (AutoCAD 2000 text) with one LWPOLYLINE per outline and true CIRCLEs. Layers are the shape names.
function exportDXF(items, units = 'mm') {
  const f = units === 'in' ? 1 / 25.4 : 1, L = [];
  const g = (c, v) => L.push(String(c), String(v));
  const layer = t => (String(t).replace(/[<>\/\\":;?*|=',]/g, '_').trim() || '0').slice(0, 60);
  g(0, 'SECTION'); g(2, 'HEADER'); g(9, '$ACADVER'); g(1, 'AC1015'); g(9, '$INSUNITS'); g(70, units === 'in' ? 1 : 4); g(0, 'ENDSEC');
  g(0, 'SECTION'); g(2, 'ENTITIES');
  for (const it of items) {
    if (it.circle) { g(0, 'CIRCLE'); g(8, layer(it.name)); g(10, fmtNum(it.circle.cx * f)); g(20, fmtNum(it.circle.cy * f)); g(30, 0); g(40, fmtNum(it.circle.r * f)); continue; }
    for (const c of it.contours) {
      if (c.length < 2) continue;
      g(0, 'LWPOLYLINE'); g(100, 'AcDbEntity'); g(8, layer(it.name)); g(100, 'AcDbPolyline'); g(90, c.length); g(70, it.closed ? 1 : 0);
      for (const [x, y] of c) { g(10, fmtNum(x * f)); g(20, fmtNum(y * f)); }
    }
  }
  g(0, 'ENDSEC'); g(0, 'EOF');
  return L.join('\n') + '\n';
}

/* ---------------- arrange: align, distribute, arrays ---------------- */
// boxes: [{x0,y0,x1,y1}]. ref: the box to align to (the selection's box, or the stock). mode: left, hcenter,
// right, bottom, vcenter, top. Returns [dx, dy] for each box.
function alignOffsets(boxes, mode, ref) {
  return boxes.map(b => {
    if (mode === 'left') return [ref.x0 - b.x0, 0];
    if (mode === 'right') return [ref.x1 - b.x1, 0];
    if (mode === 'hcenter') return [(ref.x0 + ref.x1) / 2 - (b.x0 + b.x1) / 2, 0];
    if (mode === 'bottom') return [0, ref.y0 - b.y0];
    if (mode === 'top') return [0, ref.y1 - b.y1];
    if (mode === 'vcenter') return [0, (ref.y0 + ref.y1) / 2 - (b.y0 + b.y1) / 2];
    return [0, 0];
  });
}
// Equal gaps between boxes along x or y, keeping the first and last in place. Returns [dx, dy] per box.
function distributeOffsets(boxes, axis) {
  const out = boxes.map(() => [0, 0]); if (boxes.length < 3) return out;
  const lo = axis === 'x' ? 'x0' : 'y0', hi = axis === 'x' ? 'x1' : 'y1', k = axis === 'x' ? 0 : 1;
  const order = boxes.map((b, i) => i).sort((a, b) => (boxes[a][lo] + boxes[a][hi]) - (boxes[b][lo] + boxes[b][hi]));
  const first = boxes[order[0]], last = boxes[order[order.length - 1]];
  const total = order.reduce((s, i) => s + boxes[i][hi] - boxes[i][lo], 0);
  const gap = (last[hi] - first[lo] - total) / (order.length - 1);
  let at = first[hi] + gap;
  for (let j = 1; j < order.length - 1; j++) { const b = boxes[order[j]]; out[order[j]][k] = at - b[lo]; at += b[hi] - b[lo] + gap; }
  return out;
}
// Copies in a grid: the original stays at the bottom left. gx, gy are the gaps between copies.
// Returns [dx, dy] for every copy (not the original), row by row.
function gridOffsets(box, cols, rows, gx, gy) {
  const w = box.x1 - box.x0 + gx, h = box.y1 - box.y0 + gy, out = [];
  for (let r = 0; r < rows; r++) for (let c = 0; c < cols; c++) if (r || c) out.push([c * w, r * h]);
  return out;
}
// Copies turned around (cx, cy): count items in all, spread over sweep degrees (360 = full circle, the last
// copy not landing on the first). Returns the angle in degrees for every copy (not the original).
function circleAngles(count, sweep = 360) {
  const n = Math.max(1, Math.round(count)), full = Math.abs(Math.abs(sweep) - 360) < 1e-9;
  const step = n > 1 ? sweep / (full ? n : n - 1) : 0, out = [];
  for (let i = 1; i < n; i++) out.push(i * step);
  return out;
}

/* ---------------- feeds and speeds ---------------- */
// Conservative starting points for a hobby router (Shapeoko-class, belt drive, trim router spindle).
// chip: chip load per tooth in mm for a 1/4" (6.35 mm) bit; doc: depth per pass as a fraction of the diameter;
// so: pocket stepover in percent. Smaller bits take a smaller chip (scaled by diameter^0.8).
const MATERIALS = [
  { id: 'softwood', name: 'Softwood (pine, cedar)', chip: 0.055, doc: 0.5, so: 45 },
  { id: 'hardwood', name: 'Hardwood (oak, maple, walnut)', chip: 0.04, doc: 0.25, so: 40 },
  { id: 'plywood', name: 'Plywood, MDF', chip: 0.05, doc: 0.4, so: 40 },
  { id: 'plastic', name: 'Plastic (acrylic, HDPE)', chip: 0.05, doc: 0.25, so: 40 },
  { id: 'foam', name: 'Foam, tooling board', chip: 0.08, doc: 1, so: 50 },
  { id: 'aluminum', name: 'Aluminum', chip: 0.025, doc: 0.06, so: 25 }
];
// t: {kind:'flat'|'vbit', dia, angle, flutes}; o: {material, rpm, maxFeed, maxPlunge}.
// Returns {feed, plunge, stepdown, stepover, rpm, chip, capped} in mm and mm/min.
function feedsSpeeds(t, o = {}) {
  const m = MATERIALS.find(x => x.id === o.material) || MATERIALS[1];
  const rpm = Math.max(1000, o.rpm || 18000), flutes = Math.max(1, Math.round(t.flutes || (m.id === 'aluminum' ? 1 : 2)));
  // A V-bit cuts with its tip most of the time, so treat it like an end mill half its width.
  const eff = Math.max(0.2, t.kind === 'vbit' ? t.dia / 2 : t.dia);
  const chip = m.chip * Math.pow(eff / 6.35, 0.8);
  let feed = chip * flutes * rpm, capped = false;
  if (o.maxFeed && feed > o.maxFeed) { feed = o.maxFeed; capped = true; }
  let plunge = feed / 3; if (o.maxPlunge && plunge > o.maxPlunge) plunge = o.maxPlunge;
  const stepdown = t.kind === 'vbit' ? Math.max(0.2, Math.min(eff * m.doc * 1.2, 3)) : Math.max(0.1, t.dia * m.doc);
  const r = v => Math.round(v * 100) / 100;
  return { feed: Math.round(feed), plunge: Math.round(plunge), stepdown: r(stepdown), stepover: m.so, rpm, chip: Math.round(chip * 10000) / 10000, flutes, capped, material: m.id };
}

/* Checks a job against the machine and stock. Returns [{level: 'error'|'warn', msg}]. */
function checkJob(job, machine, fmtLen) {
  fmtLen = fmtLen || (mm => `${+mm.toFixed(2)} mm`);
  const out = [], st = job.stock;
  if (st.w > machine.x + 1e-6 || st.h > machine.y + 1e-6) out.push({ level: 'error', msg: `The stock (${fmtLen(st.w)} x ${fmtLen(st.h)}) is bigger than the ${machine.name} travel (${fmtLen(machine.x)} x ${fmtLen(machine.y)}).` });
  let x0 = Infinity, y0 = Infinity, x1 = -Infinity, y1 = -Infinity, zMin = Infinity;
  for (const { tp, moves } of job.toolpaths) {
    if (tp.feed > machine.maxXY + 1e-6) out.push({ level: 'error', msg: `${tp.name}: feed rate ${fmtLen(tp.feed)}/min is above the machine maximum of ${fmtLen(machine.maxXY)}/min.` });
    if (tp.plunge > machine.maxZ + 1e-6) out.push({ level: 'error', msg: `${tp.name}: plunge rate ${fmtLen(tp.plunge)}/min is above the Z maximum of ${fmtLen(machine.maxZ)}/min.` });
    const r = tp.toolDia / 2;
    let ox0 = Infinity, ox1 = -Infinity, oy0 = Infinity, oy1 = -Infinity;
    for (const m of moves) {
      if (m.z < 0) { ox0 = Math.min(ox0, m.x - r); ox1 = Math.max(ox1, m.x + r); oy0 = Math.min(oy0, m.y - r); oy1 = Math.max(oy1, m.y + r); }
      x0 = Math.min(x0, m.x); x1 = Math.max(x1, m.x); y0 = Math.min(y0, m.y); y1 = Math.max(y1, m.y); zMin = Math.min(zMin, m.z);
    }
    const slop = 0.5;
    if (ox0 < -slop || oy0 < -slop || ox1 > st.w + slop || oy1 > st.h + slop) out.push({ level: 'warn', msg: `${tp.name}: the bit cuts past the edge of the stock.` });
  }
  if (isFinite(x0)) {
    if (x1 - x0 > machine.x + 1e-6 || y1 - y0 > machine.y + 1e-6) out.push({ level: 'error', msg: `The job spans ${fmtLen(x1 - x0)} x ${fmtLen(y1 - y0)}, more than the machine can travel.` });
    if (st.safeZ - zMin > machine.z + 1e-6) out.push({ level: 'error', msg: `The job needs ${fmtLen(st.safeZ - zMin)} of Z travel; the machine has ${fmtLen(machine.z)}.` });
  }
  return out;
}

/* ---------------- arc fitting ---------------- */
function circumcenter(a, b, c) {
  const d = 2 * (a[0] * (b[1] - c[1]) + b[0] * (c[1] - a[1]) + c[0] * (a[1] - b[1]));
  if (Math.abs(d) < 1e-12) return null;
  const a2 = a[0] * a[0] + a[1] * a[1], b2 = b[0] * b[0] + b[1] * b[1], c2 = c[0] * c[0] + c[1] * c[1];
  return [(a2 * (b[1] - c[1]) + b2 * (c[1] - a[1]) + c2 * (a[1] - b[1])) / d, (a2 * (c[0] - b[0]) + b2 * (a[0] - c[0]) + c2 * (b[0] - a[0])) / d];
}
/* Does the polyline P[0..b] lie on one arc? Returns {cx, cy, r, cw, sweep} or null. */
function arcFit(P, b, tol, rMax) {
  const c = circumcenter(P[0], P[b >> 1], P[b]); if (!c) return null;
  const r = Math.hypot(P[0][0] - c[0], P[0][1] - c[1]);
  if (!(r > 0.05) || r > rMax) return null;
  let sweep = 0, sign = 0;
  for (let i = 0; i <= b; i++) {
    if (Math.abs(Math.hypot(P[i][0] - c[0], P[i][1] - c[1]) - r) > tol) return null;
    if (i === b) break;
    const ax = P[i][0] - c[0], ay = P[i][1] - c[1], bx = P[i + 1][0] - c[0], by = P[i + 1][1] - c[1];
    const da = Math.atan2(ax * by - ay * bx, ax * bx + ay * by);
    if (Math.abs(da) < 1e-9) return null;
    const sg = Math.sign(da); if (sign && sg !== sign) return null; sign = sg;
    if (r * (1 - Math.cos(Math.abs(da) / 2)) > tol) return null; // arc must stay close to each original segment
    sweep += Math.abs(da);
  }
  if (sweep > Math.PI + 1e-9) return null;
  return { cx: c[0], cy: c[1], r, cw: sign < 0, sweep };
}
/* Groups runs of flat cut moves into arcs. start = position before moves[0].
   Returns ops: {m} for a plain move, or {arc, moves: [...], end} for an arc. */
function fitArcs(moves, start, opts) {
  const tol = (opts && opts.tol) || 0.01, minSegs = (opts && opts.minSegs) || 4, rMax = (opts && opts.rMax) || 1000;
  const ops = []; let px = start.x, py = start.y, pz = start.z, i = 0;
  while (i < moves.length) {
    const m = moves[i];
    if (m.t === 'cut' && px !== null && Math.abs(m.z - pz) < 1e-9) {
      let k = i; while (k < moves.length && moves[k].t === 'cut' && Math.abs(moves[k].z - pz) < 1e-9 && k - i < 600) k++;
      if (k - i >= minSegs) {
        const P = [[px, py]]; for (let q = i; q < k; q++) P.push([moves[q].x, moves[q].y]);
        let best = null, bestB = 0;
        for (let b = minSegs; b < P.length; b++) { const f = arcFit(P, b, tol, rMax); if (f) { best = f; bestB = b; } else if (best) break; }
        if (best) {
          ops.push({ arc: best, moves: moves.slice(i, i + bestB) });
          px = P[bestB][0]; py = P[bestB][1]; i += bestB; continue;
        }
      }
    }
    ops.push({ m }); px = m.x; py = m.y; pz = m.z; i++;
  }
  return ops;
}

/* ---------------- G-code ---------------- */
function cleanComment(s) { return String(s).replace(/°/g, ' deg').replace(/[()\r\n;]/g, ' ').replace(/[^\x20-\x7e]/g, '').trim().slice(0, 60); }
/*
 * job = { appName, name, units: 'mm'|'in', stock, settings: {toolChange: 'm0'|'m6', arcs: bool},
 *         rapid (mm/min, for the time estimate), toolpaths: [{tp, moves, label}] }
 */
function buildGcode(job) {
  const inch = job.units === 'in', f = inch ? 25.4 : 1, dp = inch ? 4 : 3, U = inch ? 'in' : 'mm';
  const n = v => { let s = (v / f).toFixed(dp); s = s.replace(/(\.\d*?)0+$/, '$1').replace(/\.$/, ''); return s === '-0' ? '0' : s; };
  const q = v => +(Math.round(v / f * Math.pow(10, dp)) / Math.pow(10, dp) * f); // value as the controller will see it
  const fr = v => (v / f).toFixed(1).replace(/\.0$/, '');
  const st = job.stock, safe = st.safeZ, rapidRate = job.rapid || 5000;
  const settings = job.settings || {}, app = job.appName || 'CAM';
  const L = [];
  L.push(`(${cleanComment(job.name) || app + ' job'})`, `(Made with ${cleanComment(app)}, GRBL dialect)`);
  L.push(`(Stock ${n(st.w)} x ${n(st.h)} x ${n(st.t)} ${U})`);
  L.push('(Zero: X0 Y0 at the lower-left corner of the stock, Z0 on the top surface)');
  const active = job.toolpaths.filter(t => t.moves && t.moves.length);
  const seen = new Set();
  for (const { tp, label } of active) { const lbl = `T${tp.toolNum} ${label}`; if (!seen.has(lbl)) { seen.add(lbl); L.push(`(Uses ${cleanComment(lbl)})`); } }
  L.push('G90 G17 G94', inch ? 'G20' : 'G21', `G0 Z${n(safe)}`);
  const cur = { x: null, y: null, z: safe, f: null };
  let prevKey = null, rpm = null;
  const stats = { cut: 0, rapid: 0, time: 0, tps: 0, changes: 0, arcs: 0 };
  const segs = [], changes = [];
  const m6 = settings.toolChange === 'm6';
  for (const { tp, moves, label } of active) {
    stats.tps++;
    L.push('', `(Toolpath: ${cleanComment(tp.name)})`);
    const key = [tp.toolKind, tp.toolDia, tp.vAngle, tp.toolNum].join('|');
    if (key !== prevKey) {
      const lbl = cleanComment(`T${tp.toolNum} ${label}`);
      if (cur.z < safe) { L.push(`G0 Z${n(safe)}`); cur.z = safe; }
      if (prevKey !== null) changes.push({ t: stats.time * 60, label: `T${tp.toolNum} ${label}`, line: L.length });
      if (m6) { L.push(`(Tool: ${lbl})`, 'M5', `M6 T${Math.round(tp.toolNum)}`); rpm = null; if (prevKey !== null) stats.changes++; }
      else if (prevKey !== null) { L.push('M5', `(Tool change: load ${lbl} and re-zero Z, then resume)`, 'M0'); rpm = null; stats.changes++; }
      else L.push(`(Tool: ${lbl})`);
      if (prevKey !== null || m6) cur.z = NaN; // Z may have moved during the change: always lift before moving XY
      prevKey = key;
    }
    if (rpm !== tp.rpm) { L.push(`M3 S${Math.round(tp.rpm)}`, 'G4 P2'); rpm = tp.rpm; }
    if (!(cur.z === safe)) { L.push(`G0 Z${n(safe)}`); cur.z = safe; }
    const ops = settings.arcs ? fitArcs(moves, { x: cur.x, y: cur.y, z: cur.z }, { tol: inch ? 0.0127 : 0.01 }) : moves.map(m => ({ m }));
    const seg = (x0, y0, z0, m, t0, line, rapid) => segs.push({ x0, y0, z0, x1: m.x, y1: m.y, z1: m.z, t0: t0 * 60, dur: (stats.time - t0) * 60, line, rapid, dia: tp.toolDia, tan: tp.toolKind === 'vbit' ? Math.tan(tp.vAngle / 2 * Math.PI / 180) : 0, ball: tp.toolKind === 'ball', tp: tp.name });
    for (const op of ops) {
      if (op.arc) {
        const a = op.arc, last = op.moves[op.moves.length - 1];
        const sx = q(cur.x), sy = q(cur.y);
        const w = ['X' + n(last.x), 'Y' + n(last.y), 'I' + n(a.cx - sx), 'J' + n(a.cy - sy)];
        if (cur.f !== tp.feed) { w.push('F' + fr(tp.feed)); cur.f = tp.feed; }
        L.push((a.cw ? 'G2 ' : 'G3 ') + w.join(' ')); stats.arcs++;
        const line = L.length - 1;
        for (const m of op.moves) {
          const x0 = cur.x, y0 = cur.y, z0 = cur.z, t0 = stats.time;
          const d = Math.hypot(m.x - x0, m.y - y0); stats.cut += d; stats.time += d / Math.max(1, tp.feed);
          seg(x0, y0, z0, m, t0, line, false);
          cur.x = m.x; cur.y = m.y;
        }
        continue;
      }
      const m = op.m, w = [];
      if (cur.x === null || Math.abs(m.x - cur.x) > 1e-7) w.push('X' + n(m.x));
      if (cur.y === null || Math.abs(m.y - cur.y) > 1e-7) w.push('Y' + n(m.y));
      if (!(Math.abs(m.z - cur.z) <= 1e-7)) w.push('Z' + n(m.z));
      if (!w.length) continue;
      const x0 = cur.x === null ? m.x : cur.x, y0 = cur.y === null ? m.y : cur.y, z0 = isFinite(cur.z) ? cur.z : safe;
      const dist = Math.hypot(m.x - x0, m.y - y0, m.z - z0);
      const t0 = stats.time;
      if (m.t === 'rapid') { L.push('G0 ' + w.join(' ')); stats.rapid += dist; stats.time += dist / rapidRate; }
      else {
        const feed = m.t === 'cut' ? tp.feed : tp.plunge;
        if (cur.f !== feed) { w.push('F' + fr(feed)); cur.f = feed; }
        L.push('G1 ' + w.join(' ')); stats.cut += dist; stats.time += dist / Math.max(1, feed);
      }
      seg(x0, y0, z0, m, t0, L.length - 1, m.t === 'rapid');
      cur.x = m.x; cur.y = m.y; cur.z = m.z;
    }
  }
  L.push('', `G0 Z${n(safe)}`, 'M5', 'G0 X0 Y0', 'M30', '');
  return { text: L.join('\n'), stats, lines: L.length, arr: L, segs, changes, total: stats.time * 60 };
}

/* ---------------- SVG helpers ---------------- */
function mmul(A, B) { return [A[0] * B[0] + A[2] * B[1], A[1] * B[0] + A[3] * B[1], A[0] * B[2] + A[2] * B[3], A[1] * B[2] + A[3] * B[3], A[0] * B[4] + A[2] * B[5] + A[4], A[1] * B[4] + A[3] * B[5] + A[5]]; }
function parseTransform(str) {
  let m = [1, 0, 0, 1, 0, 0]; if (!str) return m;
  const re = /(matrix|translate|scale|rotate|skewX|skewY)\s*\(([^)]*)\)/g; let r;
  while ((r = re.exec(str))) {
    const a = r[2].trim().split(/[\s,]+/).filter(Boolean).map(Number); let t = [1, 0, 0, 1, 0, 0];
    if (r[1] === 'matrix' && a.length >= 6) t = a.slice(0, 6);
    else if (r[1] === 'translate') t = [1, 0, 0, 1, a[0] || 0, a[1] || 0];
    else if (r[1] === 'scale') t = [a[0], 0, 0, a.length > 1 ? a[1] : a[0], 0, 0];
    else if (r[1] === 'rotate') { const g = a[0] * Math.PI / 180, c = Math.cos(g), s = Math.sin(g); t = [c, s, -s, c, 0, 0]; if (a.length >= 3) t = mmul(mmul([1, 0, 0, 1, a[1], a[2]], t), [1, 0, 0, 1, -a[1], -a[2]]); }
    else if (r[1] === 'skewX') t = [1, 0, Math.tan(a[0] * Math.PI / 180), 1, 0, 0];
    else if (r[1] === 'skewY') t = [1, Math.tan(a[0] * Math.PI / 180), 0, 1, 0, 0];
    if (t.every(isFinite)) m = mmul(m, t);
  }
  return m;
}
function parsePathD(d, tol) {
  const subs = []; let i = 0; const n = d.length;
  const skip = () => { while (i < n && /[\s,]/.test(d[i])) i++; };
  const num = () => { skip(); const m = /^[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?/.exec(d.slice(i, i + 40)); if (!m) throw new Error('bad path data'); i += m[0].length; return parseFloat(m[0]); };
  const flag = () => { skip(); const c = d[i]; if (c !== '0' && c !== '1') throw new Error('bad arc flag'); i++; return c === '1'; };
  let cx = 0, cy = 0, sx = 0, sy = 0, cur = null, cmd = null, lc = null;
  const start = (x, y) => { if (cur && cur.pts.length > 1) subs.push(cur); cur = { pts: [[x, y]], closed: false }; sx = x; sy = y; };
  const line = (x, y) => { if (!cur) start(cx, cy); cur.pts.push([x, y]); };
  const segs = L => Math.max(2, Math.min(200, Math.ceil(Math.sqrt(L / tol) / 1.5)));
  const cubic = (x1, y1, x2, y2, x, y) => {
    const x0 = cx, y0 = cy, N = segs(Math.hypot(x1 - x0, y1 - y0) + Math.hypot(x2 - x1, y2 - y1) + Math.hypot(x - x2, y - y2));
    for (let k = 1; k <= N; k++) { const t = k / N, u = 1 - t; line(u * u * u * x0 + 3 * u * u * t * x1 + 3 * u * t * t * x2 + t * t * t * x, u * u * u * y0 + 3 * u * u * t * y1 + 3 * u * t * t * y2 + t * t * t * y); }
  };
  const quad = (x1, y1, x, y) => {
    const x0 = cx, y0 = cy, N = segs(Math.hypot(x1 - x0, y1 - y0) + Math.hypot(x - x1, y - y1));
    for (let k = 1; k <= N; k++) { const t = k / N, u = 1 - t; line(u * u * x0 + 2 * u * t * x1 + t * t * x, u * u * y0 + 2 * u * t * y1 + t * t * y); }
  };
  const arc = (rx, ry, phi, fa, fs, x2, y2) => {
    const x1 = cx, y1 = cy;
    if (x1 === x2 && y1 === y2) return;
    rx = Math.abs(rx); ry = Math.abs(ry); if (!rx || !ry) { line(x2, y2); return; }
    const cp = Math.cos(phi * Math.PI / 180), sp = Math.sin(phi * Math.PI / 180);
    const dx = (x1 - x2) / 2, dy = (y1 - y2) / 2, xp = cp * dx + sp * dy, yp = -sp * dx + cp * dy;
    const lam = xp * xp / (rx * rx) + yp * yp / (ry * ry); if (lam > 1) { rx *= Math.sqrt(lam); ry *= Math.sqrt(lam); }
    const num_ = rx * rx * ry * ry - rx * rx * yp * yp - ry * ry * xp * xp, den = rx * rx * yp * yp + ry * ry * xp * xp;
    let co = Math.sqrt(Math.max(0, num_ / den)); if (fa === fs) co = -co;
    const cxp = co * rx * yp / ry, cyp = -co * ry * xp / rx;
    const ccx = cp * cxp - sp * cyp + (x1 + x2) / 2, ccy = sp * cxp + cp * cyp + (y1 + y2) / 2;
    const ang = (ux, uy, vx, vy) => Math.atan2(ux * vy - uy * vx, ux * vx + uy * vy);
    const t1 = ang(1, 0, (xp - cxp) / rx, (yp - cyp) / ry);
    let dt = ang((xp - cxp) / rx, (yp - cyp) / ry, (-xp - cxp) / rx, (-yp - cyp) / ry);
    if (!fs && dt > 0) dt -= 2 * Math.PI; else if (fs && dt < 0) dt += 2 * Math.PI;
    const R = Math.max(rx, ry), step = 2 * Math.acos(Math.max(-1, 1 - Math.min(tol, R) / R));
    const N = Math.max(2, Math.min(360, Math.ceil(Math.abs(dt) / step)));
    for (let k = 1; k <= N; k++) { const t = t1 + dt * k / N; line(ccx + rx * Math.cos(t) * cp - ry * Math.sin(t) * sp, ccy + rx * Math.cos(t) * sp + ry * Math.sin(t) * cp); }
  };
  while (true) {
    skip(); if (i >= n) break;
    if (/[MmLlHhVvCcSsQqTtAaZz]/.test(d[i])) cmd = d[i++];
    else if (!cmd) throw new Error('bad path data');
    const rel = cmd === cmd.toLowerCase(), C = cmd.toUpperCase(), ox = rel ? cx : 0, oy = rel ? cy : 0;
    if (C === 'M') { const x = num() + ox, y = num() + oy; start(x, y); cx = x; cy = y; cmd = rel ? 'l' : 'L'; lc = null; }
    else if (C === 'L') { const x = num() + ox, y = num() + oy; line(x, y); cx = x; cy = y; lc = null; }
    else if (C === 'H') { const x = num() + ox; line(x, cy); cx = x; lc = null; }
    else if (C === 'V') { const y = num() + oy; line(cx, y); cy = y; lc = null; }
    else if (C === 'Z') { if (cur) { cur.closed = true; if (cur.pts.length > 1) subs.push(cur); } cur = null; cx = sx; cy = sy; lc = null; cmd = null; }
    else if (C === 'C') { const x1 = num() + ox, y1 = num() + oy, x2 = num() + ox, y2 = num() + oy, x = num() + ox, y = num() + oy; cubic(x1, y1, x2, y2, x, y); lc = ['C', x2, y2]; cx = x; cy = y; }
    else if (C === 'S') { const x2 = num() + ox, y2 = num() + oy, x = num() + ox, y = num() + oy; const x1 = lc && lc[0] === 'C' ? 2 * cx - lc[1] : cx, y1 = lc && lc[0] === 'C' ? 2 * cy - lc[2] : cy; cubic(x1, y1, x2, y2, x, y); lc = ['C', x2, y2]; cx = x; cy = y; }
    else if (C === 'Q') { const x1 = num() + ox, y1 = num() + oy, x = num() + ox, y = num() + oy; quad(x1, y1, x, y); lc = ['Q', x1, y1]; cx = x; cy = y; }
    else if (C === 'T') { const x = num() + ox, y = num() + oy; const x1 = lc && lc[0] === 'Q' ? 2 * cx - lc[1] : cx, y1 = lc && lc[0] === 'Q' ? 2 * cy - lc[2] : cy; quad(x1, y1, x, y); lc = ['Q', x1, y1]; cx = x; cy = y; }
    else if (C === 'A') { const rx = num(), ry = num(), ph = num(), fa = flag(), fs = flag(), x = num() + ox, y = num() + oy; arc(rx, ry, ph, fa, fs, x, y); cx = x; cy = y; lc = null; }
  }
  if (cur && cur.pts.length > 1) subs.push(cur);
  return subs;
}

return {
  SC, arcN, rectPts, circlePts, geometry, bboxOf, translate,
  traceBitmap, rdp, simplifyClosed,
  toCl, fromCl, shapeRegion, unionPaths, offsetPaths, insideRegion,
  computeToolpath, tabbed, rotateNearest, genMoves, rampClosed, rampOpen, drillToolpath, simulate, newSim, carveMove, booleanShapes, offsetShapes, roundShapes, sharpCorners, dogbone, rasterChains, clipOpen, parseSTL, stlHeightmap, toolLimit, model3dToolpath,
  MACHINES, checkJob, MATERIALS, feedsSpeeds, alignOffsets, distributeOffsets, gridOffsets, circleAngles,
  circumcenter, arcFit, fitArcs, cleanComment, buildGcode,
  mmul, parseTransform, parsePathD,
  parseDXF, nurbsPts, exportSVG, exportDXF, groupContours, traceImage, otsu, nest
};
});

// node pack.js <rawdir> <outdir> <base> <errAbsIn> <config.json>
// config: { m: [[a,b,c,tx],[d,e,f,ty],[g,h,i,tz]] (row-major affine, applied to CAD inches),
//           drop: [regex on part path], tags: [{tag, re, near:[[x,y,r],...]}], minTris }
const fs = require('fs'), path = require('path');
const { MeshoptSimplifier } = require('meshoptimizer');
const { MeshoptEncoder } = require('meshoptimizer');
const [rawDir, outDir, base, errAbs, cfgFile] = process.argv.slice(2);
const cfg = cfgFile ? JSON.parse(fs.readFileSync(cfgFile, 'utf8')) : {};
(async () => {
  await MeshoptSimplifier.ready; await MeshoptEncoder.ready;
  const meta = JSON.parse(fs.readFileSync(path.join(rawDir, 'meta.json'), 'utf8'));
  const P = new Float32Array(fs.readFileSync(path.join(rawDir, 'pos.f32')).buffer.slice(0));
  const I = new Uint32Array(fs.readFileSync(path.join(rawDir, 'idx.u32')).buffer.slice(0));
  const M = cfg.m || [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0]];
  const drop = (cfg.drop || []).map(r => new RegExp(r, 'i'));
  const tags = (cfg.tags || []).map(t => ({ ...t, re: t.re ? new RegExp(t.re, 'i') : null }));
  const hex = h => [parseInt(h.slice(1, 3), 16), parseInt(h.slice(3, 5), 16), parseInt(h.slice(5, 7), 16)];
  const rules = (cfg.rules || []).map(r => ({ ...r, re: new RegExp(r.re, 'i') }));
  const groups = new Map(); let inTris = 0, outTris = 0, dropped = 0;
  meta.forEach(m => {
    const full = m.path + '/' + m.name;
    inTris += m.i / 3;
    if (drop.some(r => r.test(full))) { dropped += m.i / 3; return; }
    // transform + weld by position
    const map = new Map(), pos = [], remap = new Uint32Array(m.v);
    let cx = 0, cy = 0, cz = 0;
    for (let k = 0; k < m.v; k++) {
      const x0 = P[(m.vOff + k) * 3], y0 = P[(m.vOff + k) * 3 + 1], z0 = P[(m.vOff + k) * 3 + 2];
      const x = M[0][0] * x0 + M[0][1] * y0 + M[0][2] * z0 + M[0][3];
      const y = M[1][0] * x0 + M[1][1] * y0 + M[1][2] * z0 + M[1][3];
      const z = M[2][0] * x0 + M[2][1] * y0 + M[2][2] * z0 + M[2][3];
      cx += x; cy += y; cz += z;
      const key = Math.round(x * 2000) + ',' + Math.round(y * 2000) + ',' + Math.round(z * 2000);
      let id = map.get(key); if (id === undefined) { id = pos.length / 3; map.set(key, id); pos.push(x, y, z); }
      remap[k] = id;
    }
    cx /= m.v; cy /= m.v; cz /= m.v;
    if (cfg.inside) { const [x0, x1, y0, y1] = cfg.inside; if (cx < x0 || cx > x1 || cy < y0 || cy > y1) { dropped += m.i / 3; return; } }
    if (cfg.dropBelowZ != null) { let zmin = 1e9; for (let k = 0; k < pos.length; k += 3) zmin = Math.min(zmin, pos[k + 2]); if (zmin < cfg.dropBelowZ) { dropped += m.i / 3; return; } }
    let idx = new Uint32Array(m.i); for (let k = 0; k < m.i; k++) idx[k] = remap[I[m.iOff + k]];
    // drop degenerate triangles left by welding
    const keep = []; for (let k = 0; k < idx.length; k += 3) if (idx[k] !== idx[k + 1] && idx[k + 1] !== idx[k + 2] && idx[k] !== idx[k + 2]) keep.push(idx[k], idx[k + 1], idx[k + 2]);
    idx = Uint32Array.from(keep);
    const fp = Float32Array.from(pos);
    if (idx.length >= 3 * (cfg.minTris || 8) && +errAbs > 0) {
      const [s] = MeshoptSimplifier.simplify(idx, fp, 3, 0, +errAbs, ['ErrorAbsolute']);
      if (s.length >= 3) idx = s;
    }
    if (!idx.length) return;
    let tag = '';
    for (const t of tags) {
      if (t.re && !t.re.test(full)) continue;
      if (t.near && !t.near.some(([nx, ny, r]) => Math.hypot(cx - nx, cy - ny) < r)) continue;
      if (t.zmin != null && cz < t.zmin) continue;
      tag = t.tag; break;
    }
    let c = m.color ? m.color.map(v => Math.round(v * 255)) : [150, 155, 162], o = 1;
    const rule = rules.find(r => r.re.test(full));
    if (rule) {
      if (rule.parity) c = hex(rule.parity[(Math.floor(cx / 24) + Math.floor(cy / 24)) % 2 ? 1 : 0]);
      else if (rule.color) c = hex(rule.color);
      if (rule.o != null) o = rule.o;
    }
    const key = c.join(',') + '|' + tag + '|' + o;
    if (!groups.has(key)) groups.set(key, { c, tag, o, pos: [], idx: [], n: 0 });
    const g = groups.get(key);
    // keep only referenced vertices
    const used = new Map(), loc = [];
    const out = new Uint32Array(idx.length);
    for (let k = 0; k < idx.length; k++) { let u = used.get(idx[k]); if (u === undefined) { u = loc.length / 3; used.set(idx[k], u); loc.push(fp[idx[k] * 3], fp[idx[k] * 3 + 1], fp[idx[k] * 3 + 2]); } out[k] = u + g.n; }
    g.pos.push(Float32Array.from(loc)); g.idx.push(out); g.n += loc.length / 3; outTris += idx.length / 3;
  });
  fs.mkdirSync(outDir, { recursive: true });
  const manifest = { groups: [], files: [] }; let chunks = [], fileSize = 0, fileNo = 0;
  const flush = () => { if (!chunks.length) return; const name = `${base}.${fileNo}.bin`; fs.writeFileSync(path.join(outDir, name), Buffer.concat(chunks)); manifest.files.push(name); chunks = []; fileSize = 0; fileNo++; };
  const add = b => { if (fileSize + b.length > 14 * 1048576) flush(); const at = { file: fileNo, off: fileSize, len: b.length }; chunks.push(Buffer.from(b)); fileSize += b.length; return at; };
  let totalV = 0;
  for (const g of groups.values()) {
    const n = g.n, pos = new Float32Array(n * 3); let o = 0; g.pos.forEach(a => { pos.set(a, o); o += a.length; });
    const icount = g.idx.reduce((s, a) => s + a.length, 0), idx = new Uint32Array(icount); o = 0; g.idx.forEach(a => { idx.set(a, o); o += a.length; });
    const [remap, unique] = MeshoptEncoder.reorderMesh(idx, true, false);
    const mn = [1e9, 1e9, 1e9], mx = [-1e9, -1e9, -1e9];
    for (let k = 0; k < n * 3; k++) { const a = k % 3; mn[a] = Math.min(mn[a], pos[k]); mx[a] = Math.max(mx[a], pos[k]); }
    const ctr = mn.map((v, a) => (v + mx[a]) / 2), half = mn.map((v, a) => Math.max((mx[a] - v) / 2, 1e-6));
    const q = new Int16Array(unique * 4);
    for (let k = 0; k < n; k++) { const t = remap[k]; if (t === 0xffffffff) continue; for (let a = 0; a < 3; a++) q[t * 4 + a] = Math.round((pos[k * 3 + a] - ctr[a]) / half[a] * 32767); }
    const isize = unique < 65536 ? 2 : 4;
    const ib = isize === 2 ? new Uint16Array(idx) : idx;
    const vEnc = MeshoptEncoder.encodeVertexBuffer(new Uint8Array(q.buffer), unique, 8);
    const iEnc = MeshoptEncoder.encodeIndexBuffer(new Uint8Array(ib.buffer, ib.byteOffset, ib.byteLength), icount, isize);
    manifest.groups.push({ c: g.c, tag: g.tag, o: g.o, vcount: unique, icount, isize, ctr, half, v: add(vEnc), i: add(iEnc) });
    totalV += unique;
  }
  flush();
  if (cfg.manifest) Object.assign(manifest, cfg.manifest);
  fs.writeFileSync(path.join(outDir, `${base}.json`), JSON.stringify(manifest));
  const bytes = manifest.files.reduce((s, f) => s + fs.statSync(path.join(outDir, f)).size, 0);
  console.log(JSON.stringify({ inTris, dropped, outTris, groups: manifest.groups.length, verts: totalV, files: manifest.files.length, MB: +(bytes / 1048576).toFixed(2) }));
})();

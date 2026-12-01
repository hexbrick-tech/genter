// The manifold-3d side of BenchmarkSphereBoolean: node bench.mjs
// (MANIFOLD3D as for run.mjs). With a case file (a program, as for
// run.mjs), it times that instead: TestDiffChain does so for
// BenchmarkChain.
import { readFileSync } from "node:fs";
import { pathToFileURL } from "node:url";

const { default: Module } = await import(pathToFileURL(process.env.MANIFOLD3D + "/manifold.js").href);
const wasm = await Module();
wasm.setup();
const { Manifold, Mesh } = wasm;

function sphere(n, c, radius) {
  const v = [], t = [];
  const add = (x, y, z) => v.push(Math.fround(x * radius + c[0]), Math.fround(y * radius + c[1]), Math.fround(z * radius + c[2]));
  add(0, 0, 1);
  for (let i = 1; i < n; i++) {
    const th = Math.PI * i / n;
    for (let j = 0; j < 2 * n; j++) {
      const ph = Math.PI * j / n;
      add(Math.sin(th) * Math.cos(ph), Math.sin(th) * Math.sin(ph), Math.cos(th));
    }
  }
  add(0, 0, -1);
  const south = 1 + (n - 1) * 2 * n;
  const ring = (i, j) => 1 + (i - 1) * 2 * n + (j % (2 * n));
  for (let j = 0; j < 2 * n; j++) {
    t.push(0, ring(1, j), ring(1, j + 1));
    t.push(south, ring(n - 1, j + 1), ring(n - 1, j));
  }
  for (let i = 1; i < n - 1; i++)
    for (let j = 0; j < 2 * n; j++) {
      const a = ring(i, j), b = ring(i, j + 1), c2 = ring(i + 1, j), d = ring(i + 1, j + 1);
      t.push(a, c2, b, b, c2, d);
    }
  return { numProp: 3, vertProperties: new Float32Array(v), triVerts: new Uint32Array(t) };
}

function time(name, run) {
  for (let i = 0; i < 20; i++) run();
  let iters = 0;
  const t0 = performance.now();
  while (performance.now() - t0 < 2000) { run(); iters++; }
  const ns = (performance.now() - t0) * 1e6 / iters;
  console.log(`manifold-3d ${name}: ${Math.round(ns)} ns/op`);
}

if (process.argv[2]) {
  const c = JSON.parse(readFileSync(process.argv[2], "utf8"));
  // as karabako's kernel.ts: inputs from MeshGL, a chain, getMesh and
  // volume; intermediates are dropped after use
  const meshes = c.steps.map((s) => s.mesh && { numProp: s.mesh.numProp,
    vertProperties: new Float32Array(s.mesh.vertProperties), triVerts: new Uint32Array(s.mesh.triVerts),
    faceID: s.mesh.faceID && new Uint32Array(s.mesh.faceID) });
  time("chain", () => {
    const h = [];
    for (const [k, s] of c.steps.entries()) {
      h.push(s.op === "mesh" ? new Manifold(new Mesh(meshes[k])) : h[s.args[0]][s.op](h[s.args[1]]));
      for (const i of s.args || []) { h[i].delete(); h[i] = null; }
    }
    const r = h[h.length - 1];
    r.getMesh();
    r.volume();
    r.delete();
  });
  process.exit(0);
}

for (const n of [16, 64]) {
  const sa = sphere(n, [0, 0, 0], 1), sb = sphere(n, [0.5, 0.3, 0.2], 1);
  const run = () => {
    const a = new Manifold(new Mesh(sa)), b = new Manifold(new Mesh(sb));
    const r = a.subtract(b);
    r.getMesh();
    a.delete(); b.delete(); r.delete();
  };
  for (let i = 0; i < 20; i++) run();
  let iters = 0;
  const t0 = performance.now();
  while (performance.now() - t0 < 2000) { run(); iters++; }
  const ns = (performance.now() - t0) * 1e6 / iters;
  console.log(`manifold-3d n=${n}: ${Math.round(ns)} ns/op`);
}

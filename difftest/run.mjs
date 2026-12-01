// Runs the cases in argv[2] (JSON) through manifold-3d and writes the
// results to argv[3]. MANIFOLD3D is the directory of the manifold-3d
// package.
import { readFileSync, writeFileSync } from "node:fs";
import { pathToFileURL } from "node:url";

const { default: Module } = await import(pathToFileURL(process.env.MANIFOLD3D + "/manifold.js").href);
const wasm = await Module();
wasm.setup();
const { Manifold, Mesh } = wasm;

function toMesh(m) {
  const o = { numProp: m.numProp, vertProperties: new Float32Array(m.vertProperties), triVerts: new Uint32Array(m.triVerts) };
  if (m.faceID) o.faceID = new Uint32Array(m.faceID);
  if (m.mergeFromVert) {
    o.mergeFromVert = new Uint32Array(m.mergeFromVert);
    o.mergeToVert = new Uint32Array(m.mergeToVert);
  }
  return new Mesh(o);
}

const arr = (a) => (a ? Array.from(a) : []);

const cases = JSON.parse(readFileSync(process.argv[2], "utf8"));
const results = [];
for (const c of cases) {
  const made = [];
  try {
    // the ID each input reserves
    const idA = Manifold.reserveIDs(0);
    const a = new Manifold(toMesh(c.a));
    made.push(a);
    const idB = Manifold.reserveIDs(0);
    const b = new Manifold(toMesh(c.b));
    made.push(b);
    const r = c.op === "add" ? a.add(b) : c.op === "subtract" ? a.subtract(b) : a.intersect(b);
    made.push(r);
    const m = r.getMesh();
    results.push({
      idA, idB,
      status: String(r.status()), volume: r.volume(), surfaceArea: r.surfaceArea(), genus: r.genus(),
      numVert: r.numVert(), numTri: r.numTri(),
      mesh: {
        numProp: m.numProp, vertProperties: arr(m.vertProperties), triVerts: arr(m.triVerts),
        mergeFromVert: arr(m.mergeFromVert), mergeToVert: arr(m.mergeToVert),
        runIndex: arr(m.runIndex), runOriginalID: arr(m.runOriginalID), faceID: arr(m.faceID),
      },
    });
  } catch (e) {
    results.push({ error: String(e) });
  } finally {
    for (const x of made) x.delete();
  }
}
writeFileSync(process.argv[3], JSON.stringify(results));

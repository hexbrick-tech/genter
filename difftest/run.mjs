// Runs the cases in argv[2] (JSON) through manifold-3d and writes the
// results to argv[3]. MANIFOLD3D is the directory of the manifold-3d
// package.
//
// A case is a list of steps, each an input mesh or an operation on
// earlier steps; the last is the result. As in genter, the intermediate
// Manifolds are dropped after their last use, so the CSG tree is free to
// flatten them.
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

const binary = { add: "add", subtract: "subtract", intersect: "intersect" };
const batch = { union: "union", difference: "difference", intersection: "intersection" };

const cases = JSON.parse(readFileSync(process.argv[2], "utf8"));
const results = [];
for (const c of cases) {
  const h = [];
  const ids = [];
  // a handle is deleted after the last step that uses it
  const lastUse = c.steps.map(() => -1);
  c.steps.forEach((s, k) => (s.args || []).forEach((i) => (lastUse[i] = k)));
  try {
    for (const [k, s] of c.steps.entries()) {
      let m;
      if (s.op === "mesh") {
        // the ID the input reserves
        ids.push(Manifold.reserveIDs(0));
        m = new Manifold(toMesh(s.mesh));
      } else if (binary[s.op]) {
        m = h[s.args[0]][binary[s.op]](h[s.args[1]]);
      } else {
        m = Manifold[batch[s.op]](s.args.map((i) => h[i]));
      }
      h.push(m);
      for (const i of s.args || []) {
        if (lastUse[i] === k && h[i]) {
          h[i].delete();
          h[i] = null;
        }
      }
      if (s.eval) m.volume();
    }
    const r = h.pop();
    for (const x of h) if (x) x.delete();
    h.length = 0;
    h.push(r);
    const m = r.getMesh();
    results.push({
      ids,
      status: String(r.status()), volume: r.volume(), surfaceArea: r.surfaceArea(), genus: r.genus(),
      numVert: r.numVert(), numTri: r.numTri(),
      mesh: {
        numProp: m.numProp, vertProperties: arr(m.vertProperties), triVerts: arr(m.triVerts),
        mergeFromVert: arr(m.mergeFromVert), mergeToVert: arr(m.mergeToVert),
        runIndex: arr(m.runIndex), runOriginalID: arr(m.runOriginalID), runTransform: arr(m.runTransform),
        faceID: arr(m.faceID), halfedgeTangent: arr(m.halfedgeTangent),
      },
    });
  } catch (e) {
    results.push({ error: String(e) });
  } finally {
    for (const x of h) if (x) x.delete();
  }
}
writeFileSync(process.argv[3], JSON.stringify(results));

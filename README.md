# genter

A pure-Go port of [Manifold](https://github.com/elalish/manifold), the
robust mesh Boolean library. The name blends *sinter* and *genus*.

genter is a derivative work of Manifold, which is © The Manifold Authors
and licensed under the Apache License, Version 2.0. genter is distributed
under the same license; see [LICENSE](LICENSE). Files ported from Manifold
name their source file in a `// Ported from manifold/...` comment. The port
tracks Manifold **v3.5.5**.

## Status

Work in progress. Implemented so far:

- `MeshGL` / `MeshGL64` input and output, with runs, `faceID`, merge
  vectors and vertex properties
- halfedge construction, pinched-vertex splitting, duplicate-edge removal,
  degenerate-triangle collapse, Morton sorting and the face BVH (collider)
- `Cube`, `Tetrahedron`, `Octahedron`, volume, surface area and genus
- Booleans (`Add`, `Subtract`, `Intersect`) and the polygon triangulator

A single Boolean of two meshes gives output identical, bit for bit, to
manifold-3d 3.5.5's (see `difftest/`). Not yet: transforms, the CSG tree
(so chained operations and unions of disjoint meshes can differ from
Manifold's output), and everything after that. Not yet optimized: it is
about 3 to 4 times slower than manifold-3d.

## Goals

- the same code in the browser (`GOOS=js GOARCH=wasm`) and natively, with no
  cgo and no JavaScript glue
- memory managed by the Go GC: no `.delete()`
- results consistent with Manifold: the geometric predicates are written in
  the same operation order as the C++ code, and are not fused into FMA

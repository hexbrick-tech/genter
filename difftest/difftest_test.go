// Package difftest compares genter with manifold-3d (the C++ Manifold
// compiled to wasm) on random inputs: the outputs must be identical, bit
// for bit.
//
// It needs node and the manifold-3d package: set MANIFOLD3D to the
// package's directory (by default, karabako's node_modules).
package difftest

import (
	"encoding/json"
	"fmt"
	"math"
	"math/rand/v2"
	"os"
	"os/exec"
	"path/filepath"
	"strconv"
	"testing"

	"github.com/hexbrick-tech/genter"
	"github.com/hexbrick-tech/genter/internal/la"
	"github.com/hexbrick-tech/genter/internal/mesh"
)

type glMesh struct {
	NumProp        uint32    `json:"numProp"`
	VertProperties []float32 `json:"vertProperties"`
	TriVerts       []uint32  `json:"triVerts"`
	FaceID         []uint32  `json:"faceID,omitempty"`
	MergeFromVert  []uint32  `json:"mergeFromVert,omitempty"`
	MergeToVert    []uint32  `json:"mergeToVert,omitempty"`
	RunIndex       []uint32  `json:"runIndex,omitempty"`
	RunOriginalID  []uint32  `json:"runOriginalID,omitempty"`
}

type testCase struct {
	Name string `json:"name"`
	A    glMesh `json:"a"`
	B    glMesh `json:"b"`
	Op   string `json:"op"`
}

type result struct {
	Error       string  `json:"error"`
	IDA         int     `json:"idA"`
	IDB         int     `json:"idB"`
	Status      string  `json:"status"`
	Volume      float64 `json:"volume"`
	SurfaceArea float64 `json:"surfaceArea"`
	Genus       int     `json:"genus"`
	NumVert     int     `json:"numVert"`
	NumTri      int     `json:"numTri"`
	Mesh        glMesh  `json:"mesh"`
}

func manifold3D(t *testing.T) string {
	t.Helper()
	if _, err := exec.LookPath("node"); err != nil {
		t.Skip("node not found")
	}
	dir := os.Getenv("MANIFOLD3D")
	if dir == "" {
		home, _ := os.UserHomeDir()
		dir = filepath.Join(home, "src/karabako/web/node_modules/manifold-3d")
	}
	if _, err := os.Stat(filepath.Join(dir, "manifold.js")); err != nil {
		t.Skipf("manifold-3d not found in %s (set MANIFOLD3D)", dir)
	}
	return dir
}

// runCpp runs the cases through manifold-3d.
func runCpp(t *testing.T, cases []testCase) []result {
	t.Helper()
	dir := manifold3D(t)
	tmp := t.TempDir()
	in := filepath.Join(tmp, "cases.json")
	out := filepath.Join(tmp, "results.json")
	data, err := json.Marshal(cases)
	if err != nil {
		t.Fatal(err)
	}
	if err := os.WriteFile(in, data, 0o644); err != nil {
		t.Fatal(err)
	}
	cmd := exec.Command("node", "run.mjs", in, out)
	cmd.Env = append(os.Environ(), "MANIFOLD3D="+dir)
	if b, err := cmd.CombinedOutput(); err != nil {
		t.Fatalf("node: %v\n%s", err, b)
	}
	data, err = os.ReadFile(out)
	if err != nil {
		t.Fatal(err)
	}
	var results []result
	if err := json.Unmarshal(data, &results); err != nil {
		t.Fatal(err)
	}
	if len(results) != len(cases) {
		t.Fatalf("%d results for %d cases", len(results), len(cases))
	}
	return results
}

func toMeshGL(m glMesh) genter.MeshGL {
	return genter.MeshGL{
		NumProp:        m.NumProp,
		VertProperties: m.VertProperties,
		TriVerts:       m.TriVerts,
		FaceID:         m.FaceID,
		MergeFromVert:  m.MergeFromVert,
		MergeToVert:    m.MergeToVert,
	}
}

// runGo runs a case through genter, as run.mjs does.
func runGo(c testCase) result {
	a := toMeshGL(c.A)
	b := toMeshGL(c.B)
	idA := genter.ReserveIDs(0)
	ma := genter.FromMeshGL(&a)
	idB := genter.ReserveIDs(0)
	mb := genter.FromMeshGL(&b)
	if ma.Status() != genter.NoError || mb.Status() != genter.NoError {
		return result{Error: fmt.Sprintf("Error: %v %v", ma.Status(), mb.Status())}
	}
	var r genter.Manifold
	switch c.Op {
	case "add":
		r = ma.Add(mb)
	case "subtract":
		r = ma.Subtract(mb)
	default:
		r = ma.Intersect(mb)
	}
	m := r.GetMeshGL()
	return result{
		IDA: int(idA), IDB: int(idB),
		Status: r.Status().String(), Volume: r.Volume(), SurfaceArea: r.SurfaceArea(), Genus: r.Genus(),
		NumVert: r.NumVert(), NumTri: r.NumTri(),
		Mesh: glMesh{
			NumProp: m.NumProp, VertProperties: m.VertProperties, TriVerts: m.TriVerts,
			MergeFromVert: m.MergeFromVert, MergeToVert: m.MergeToVert,
			RunIndex: m.RunIndex, RunOriginalID: m.RunOriginalID, FaceID: m.FaceID,
		},
	}
}

// diff describes the first difference between the results, or is "".
func diff(cpp, gor result) string {
	if cpp.Error != "" || gor.Error != "" {
		if cpp.Error != "" && gor.Error != "" {
			return ""
		}
		return fmt.Sprintf("error: C++ %q, Go %q", cpp.Error, gor.Error)
	}
	if cpp.Status != gor.Status {
		return fmt.Sprintf("status: C++ %s, Go %s", cpp.Status, gor.Status)
	}
	if cpp.NumVert != gor.NumVert || cpp.NumTri != gor.NumTri || cpp.Genus != gor.Genus {
		return fmt.Sprintf("C++ %d verts, %d tris, genus %d; Go %d verts, %d tris, genus %d",
			cpp.NumVert, cpp.NumTri, cpp.Genus, gor.NumVert, gor.NumTri, gor.Genus)
	}
	if math.Float64bits(cpp.Volume) != math.Float64bits(gor.Volume) {
		return fmt.Sprintf("volume: C++ %.17g, Go %.17g", cpp.Volume, gor.Volume)
	}
	if math.Float64bits(cpp.SurfaceArea) != math.Float64bits(gor.SurfaceArea) {
		return fmt.Sprintf("surface area: C++ %.17g, Go %.17g", cpp.SurfaceArea, gor.SurfaceArea)
	}
	cm, gm := cpp.Mesh, gor.Mesh
	if cm.NumProp != gm.NumProp {
		return fmt.Sprintf("numProp: C++ %d, Go %d", cm.NumProp, gm.NumProp)
	}
	if i := firstDiff(cm.TriVerts, gm.TriVerts); i >= 0 {
		return fmt.Sprintf("triVerts differ at %d (of %d, %d)", i, len(cm.TriVerts), len(gm.TriVerts))
	}
	if i := firstDiff(cm.VertProperties, gm.VertProperties); i >= 0 {
		return fmt.Sprintf("vertProperties differ at %d (of %d, %d)", i, len(cm.VertProperties), len(gm.VertProperties))
	}
	if i := firstDiff(cm.FaceID, gm.FaceID); i >= 0 {
		return fmt.Sprintf("faceID differs at %d", i)
	}
	if i := firstDiff(cm.RunIndex, gm.RunIndex); i >= 0 {
		return fmt.Sprintf("runIndex differs at %d: C++ %v, Go %v", i, cm.RunIndex, gm.RunIndex)
	}
	// original IDs differ by the processes' counters: compare which input
	// each run came from
	which := func(r result, id uint32) string {
		switch int(id) {
		case r.IDA:
			return "A"
		case r.IDB:
			return "B"
		}
		return fmt.Sprint(id)
	}
	if len(cm.RunOriginalID) != len(gm.RunOriginalID) {
		return fmt.Sprintf("runOriginalID: C++ %v, Go %v", cm.RunOriginalID, gm.RunOriginalID)
	}
	for i := range cm.RunOriginalID {
		if which(cpp, cm.RunOriginalID[i]) != which(gor, gm.RunOriginalID[i]) {
			return fmt.Sprintf("runOriginalID: C++ %v (inputs %d, %d), Go %v (inputs %d, %d)",
				cm.RunOriginalID, cpp.IDA, cpp.IDB, gm.RunOriginalID, gor.IDA, gor.IDB)
		}
	}
	if i := firstDiff(cm.MergeFromVert, gm.MergeFromVert); i >= 0 {
		return fmt.Sprintf("mergeFromVert differs at %d", i)
	}
	if i := firstDiff(cm.MergeToVert, gm.MergeToVert); i >= 0 {
		return fmt.Sprintf("mergeToVert differs at %d", i)
	}
	return ""
}

func firstDiff[T comparable](a, b []T) int {
	n := min(len(a), len(b))
	for i := range n {
		if a[i] != b[i] {
			return i
		}
	}
	if len(a) != len(b) {
		return n
	}
	return -1
}

// Inputs

func fromImpl(m *mesh.Impl) glMesh {
	gl := mesh.GetMeshGL[float32, uint32](m, -1)
	return glMesh{NumProp: gl.NumProp, VertProperties: gl.VertProperties, TriVerts: gl.TriVerts}
}

func randAffine(r *rand.Rand) la.Mat3x4 {
	var tr la.Mat3x4
	for c := range 3 {
		for k := range 3 {
			tr[c][k] = r.Float64() - 0.5
			if c == k {
				tr[c][k] += 1.5
			}
		}
	}
	tr[3] = la.Vec3{r.Float64() - 0.5, r.Float64() - 0.5, r.Float64() - 0.5}
	return tr
}

func gridBox(r *rand.Rand) la.Mat3x4 {
	var lo, size la.Vec3
	for k := range 3 {
		lo[k] = float64(r.IntN(4)) / 2
		size[k] = float64(1+r.IntN(4)) / 2
	}
	return la.Mat3x4{{size[0], 0, 0}, {0, size[1], 0}, {0, 0, size[2]}, lo}
}

// sphere is a UV sphere with n rings and 2n segments.
func sphere(n int, center la.Vec3, radius float64) glMesh {
	var m glMesh
	m.NumProp = 3
	add := func(p la.Vec3) {
		p = p.Scale(radius).Add(center)
		m.VertProperties = append(m.VertProperties, float32(p[0]), float32(p[1]), float32(p[2]))
	}
	add(la.Vec3{0, 0, 1})
	for i := 1; i < n; i++ {
		theta := math.Pi * float64(i) / float64(n)
		for j := range 2 * n {
			phi := math.Pi * float64(j) / float64(n)
			add(la.Vec3{math.Sin(theta) * math.Cos(phi), math.Sin(theta) * math.Sin(phi), math.Cos(theta)})
		}
	}
	add(la.Vec3{0, 0, -1})
	south := uint32(1 + (n-1)*2*n)
	ring := func(i, j int) uint32 { return uint32(1 + (i-1)*2*n + (j % (2 * n))) }
	for j := range 2 * n {
		m.TriVerts = append(m.TriVerts, 0, ring(1, j), ring(1, j+1))
		m.TriVerts = append(m.TriVerts, south, ring(n-1, j+1), ring(n-1, j))
	}
	for i := 1; i < n-1; i++ {
		for j := range 2 * n {
			a, b, c, d := ring(i, j), ring(i, j+1), ring(i+1, j), ring(i+1, j+1)
			m.TriVerts = append(m.TriVerts, a, c, b, b, c, d)
		}
	}
	return m
}

func randFaceIDs(r *rand.Rand, m *glMesh) {
	n := len(m.TriVerts) / 3
	k := 1 + r.IntN(n)
	m.FaceID = make([]uint32, n)
	for i := range m.FaceID {
		m.FaceID[i] = uint32(r.IntN(k))
	}
}

func bbox(m glMesh) la.Box {
	b := la.EmptyBox()
	for i := 0; i+2 < len(m.VertProperties); i += int(m.NumProp) {
		b.UnionPoint(la.Vec3{float64(m.VertProperties[i]), float64(m.VertProperties[i+1]), float64(m.VertProperties[i+2])})
	}
	return b
}

// concat puts two meshes in one, overlapping: a self-intersecting input,
// with winding numbers of 2.
func concat(a, b glMesh) glMesh {
	m := glMesh{NumProp: 3}
	m.VertProperties = append(append(m.VertProperties, a.VertProperties...), b.VertProperties...)
	m.TriVerts = append(m.TriVerts, a.TriVerts...)
	off := uint32(len(a.VertProperties) / 3)
	for _, v := range b.TriVerts {
		m.TriVerts = append(m.TriVerts, v+off)
	}
	return m
}

// prism extrudes a random star polygon (non-convex) along z through the
// transform tr, one faceID per face, as karabako's sketches.
func prism(r *rand.Rand, tr la.Mat3x4) glMesh {
	n := 3 + r.IntN(12)
	m := glMesh{NumProp: 3}
	h := 0.2 + r.Float64()
	add := func(p la.Vec3) {
		p = tr.MulPoint(p)
		m.VertProperties = append(m.VertProperties, float32(p[0]), float32(p[1]), float32(p[2]))
	}
	radii := make([]float64, n)
	for i := range radii {
		radii[i] = 0.3 + 0.7*r.Float64()
	}
	for _, z := range []float64{0, h} {
		for i := range n {
			a := 2 * math.Pi * float64(i) / float64(n)
			add(la.Vec3{radii[i] * math.Cos(a), radii[i] * math.Sin(a), z})
		}
	}
	add(la.Vec3{0, 0, 0})
	add(la.Vec3{0, 0, h})
	cb, ct := uint32(2*n), uint32(2*n+1)
	face := uint32(0)
	for i := range n {
		j := (i + 1) % n
		bi, bj, ti, tj := uint32(i), uint32(j), uint32(n+i), uint32(n+j)
		// bottom (a fan from the center, facing down), top, side
		m.TriVerts = append(m.TriVerts, cb, bj, bi)
		m.FaceID = append(m.FaceID, 0)
		m.TriVerts = append(m.TriVerts, ct, ti, tj)
		m.FaceID = append(m.FaceID, 1)
		m.TriVerts = append(m.TriVerts, bi, bj, tj, bi, tj, ti)
		m.FaceID = append(m.FaceID, 2+face, 2+face)
		face++
	}
	return m
}

func randMesh(r *rand.Rand) glMesh {
	var m glMesh
	switch r.IntN(7) {
	case 4:
		return concat(fromImpl(mesh.NewShape(mesh.Shape(r.IntN(3)), randAffine(r))),
			fromImpl(mesh.NewShape(mesh.Shape(r.IntN(3)), randAffine(r))))
	case 5:
		return prism(r, randAffine(r))
	case 6:
		// a box offset from the grid by about epsilon
		tr := gridBox(r)
		for k := range 3 {
			tr[3][k] += float64(r.IntN(3)-1) * 1e-7
		}
		m = fromImpl(mesh.NewShape(mesh.Cube, tr))
	case 0:
		m = fromImpl(mesh.NewShape(mesh.Shape(r.IntN(3)), randAffine(r)))
	case 1:
		m = fromImpl(mesh.NewShape(mesh.Cube, gridBox(r)))
	case 2:
		c := la.Vec3{r.Float64(), r.Float64(), r.Float64()}
		m = sphere(3+r.IntN(12), c, 0.3+r.Float64())
	default:
		// a Boolean result: non-convex
		a := mesh.NewShape(mesh.Cube, gridBox(r))
		b := mesh.NewShape(mesh.Shape(r.IntN(3)), randAffine(r))
		op := mesh.OpType(r.IntN(3))
		res := mesh.NewBoolean3(a, b, op).Result(op)
		if res.IsEmpty() {
			return randMesh(r)
		}
		m = fromImpl(res)
	}
	if r.IntN(2) == 0 {
		randFaceIDs(r, &m)
	}
	return m
}

func randCases(seed uint64, n int) []testCase {
	r := rand.New(rand.NewPCG(seed, 6))
	ops := []string{"add", "subtract", "intersect"}
	var cases []testCase
	for len(cases) < n {
		c := testCase{A: randMesh(r), B: randMesh(r), Op: ops[r.IntN(3)]}
		if r.IntN(5) == 0 {
			// nearly coplanar: the same rotation of two grid boxes
			tr := randAffine(r)
			c.A = fromImpl(mesh.NewShape(mesh.Cube, tr.Compose(gridBox(r))))
			c.B = fromImpl(mesh.NewShape(mesh.Cube, tr.Compose(gridBox(r))))
		}
		// TODO(step 4): Add of disjoint meshes goes through Compose
		if c.Op == "add" && !bbox(c.A).DoesOverlap(bbox(c.B)) {
			continue
		}
		c.Name = fmt.Sprintf("%d/%d", seed, len(cases))
		cases = append(cases, c)
	}
	return cases
}

func TestDiff(t *testing.T) {
	n, seed := 300, uint64(1)
	if testing.Short() {
		n = 30
	}
	// DIFFTEST_N and DIFFTEST_SEED run more, or other, cases
	if v, err := strconv.Atoi(os.Getenv("DIFFTEST_N")); err == nil {
		n = v
	}
	if v, err := strconv.ParseUint(os.Getenv("DIFFTEST_SEED"), 10, 64); err == nil {
		seed = v
	}
	cases := randCases(seed, n)
	cpp := runCpp(t, cases)
	failed := 0
	errors, empty, tris := 0, 0, 0
	for i, c := range cases {
		gor := runGo(c)
		switch {
		case cpp[i].Error != "":
			errors++
		case cpp[i].NumTri == 0:
			empty++
		default:
			tris += cpp[i].NumTri
		}
		if d := diff(cpp[i], gor); d != "" {
			failed++
			if failed <= 20 {
				t.Errorf("case %s (%s): %s", c.Name, c.Op, d)
			}
		}
	}
	t.Logf("%d cases: %d errors, %d empty results, %d triangles in the rest", len(cases), errors, empty, tris)
	if errors > len(cases)/10 {
		t.Errorf("too many invalid inputs")
	}
	if failed > 0 {
		t.Errorf("%d of %d cases differ", failed, len(cases))
	}
}

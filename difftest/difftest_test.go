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
	NumProp         uint32    `json:"numProp"`
	VertProperties  []float32 `json:"vertProperties"`
	TriVerts        []uint32  `json:"triVerts"`
	FaceID          []uint32  `json:"faceID,omitempty"`
	MergeFromVert   []uint32  `json:"mergeFromVert,omitempty"`
	MergeToVert     []uint32  `json:"mergeToVert,omitempty"`
	RunIndex        []uint32  `json:"runIndex,omitempty"`
	RunOriginalID   []uint32  `json:"runOriginalID,omitempty"`
	RunTransform    []float32 `json:"runTransform,omitempty"`
	HalfedgeTangent []float32 `json:"halfedgeTangent,omitempty"`
}

// step is an input mesh ("mesh") or an operation on earlier steps:
// "add", "subtract" and "intersect" on two, or "union", "difference" and
// "intersection" (BatchBoolean) on any number. With Eval, the step is
// evaluated as soon as it is built.
type step struct {
	Op   string  `json:"op"`
	Mesh *glMesh `json:"mesh,omitempty"`
	Args []int   `json:"args,omitempty"`
	Eval bool    `json:"eval,omitempty"`
}

// testCase is a program of steps; the last is the result. Every other
// step is used by a later one, so that Go, which cannot tell whether the
// caller still holds an intermediate Manifold, flattens the same
// operations as the C++.
type testCase struct {
	Name  string `json:"name"`
	Steps []step `json:"steps"`
}

// String is the case's program, without the meshes.
func (c testCase) String() string {
	s := ""
	for i, st := range c.Steps {
		if i > 0 {
			s += "; "
		}
		if st.Op == "mesh" {
			s += fmt.Sprintf("%d=mesh(%d tris)", i, len(st.Mesh.TriVerts)/3)
		} else {
			s += fmt.Sprintf("%d=%s%v", i, st.Op, st.Args)
		}
		if st.Eval {
			s += "!"
		}
	}
	return s
}

type result struct {
	Error       string  `json:"error"`
	IDs         []int   `json:"ids"`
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
	var res result
	h := make([]genter.Manifold, 0, len(c.Steps))
	for _, st := range c.Steps {
		var m genter.Manifold
		args := make([]genter.Manifold, len(st.Args))
		for k, a := range st.Args {
			args[k] = h[a]
		}
		switch st.Op {
		case "mesh":
			gl := toMeshGL(*st.Mesh)
			res.IDs = append(res.IDs, int(genter.ReserveIDs(0)))
			m = genter.FromMeshGL(&gl)
			if m.Status() != genter.NoError {
				return result{Error: fmt.Sprintf("Error: %v", m.Status())}
			}
		case "add":
			m = args[0].Add(args[1])
		case "subtract":
			m = args[0].Subtract(args[1])
		case "intersect":
			m = args[0].Intersect(args[1])
		case "union":
			m = genter.BatchBoolean(args, genter.OpAdd)
		case "difference":
			m = genter.BatchBoolean(args, genter.OpSubtract)
		case "intersection":
			m = genter.BatchBoolean(args, genter.OpIntersect)
		default:
			panic(st.Op)
		}
		h = append(h, m)
		if st.Eval {
			m.Volume()
		}
	}
	r := h[len(h)-1]
	m := r.GetMeshGL()
	res.Status = r.Status().String()
	res.Volume, res.SurfaceArea, res.Genus = r.Volume(), r.SurfaceArea(), r.Genus()
	res.NumVert, res.NumTri = r.NumVert(), r.NumTri()
	res.Mesh = glMesh{
		NumProp: m.NumProp, VertProperties: m.VertProperties, TriVerts: m.TriVerts,
		MergeFromVert: m.MergeFromVert, MergeToVert: m.MergeToVert,
		RunIndex: m.RunIndex, RunOriginalID: m.RunOriginalID, RunTransform: m.RunTransform,
		FaceID: m.FaceID, HalfedgeTangent: m.HalfedgeTangent,
	}
	return res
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
	if i := firstDiff(cm.RunTransform, gm.RunTransform); i >= 0 {
		return fmt.Sprintf("runTransform differs at %d", i)
	}
	if i := firstDiff(cm.HalfedgeTangent, gm.HalfedgeTangent); i >= 0 {
		return fmt.Sprintf("halfedgeTangent differs at %d (of %d, %d)", i, len(cm.HalfedgeTangent), len(gm.HalfedgeTangent))
	}
	// original IDs differ by the processes' counters: compare which input
	// each run came from
	which := func(r result, id uint32) string {
		for k, x := range r.IDs {
			if int(id) == x {
				return fmt.Sprint("input ", k)
			}
		}
		return fmt.Sprint(id)
	}
	if len(cm.RunOriginalID) != len(gm.RunOriginalID) {
		return fmt.Sprintf("runOriginalID: C++ %v, Go %v", cm.RunOriginalID, gm.RunOriginalID)
	}
	for i := range cm.RunOriginalID {
		if which(cpp, cm.RunOriginalID[i]) != which(gor, gm.RunOriginalID[i]) {
			return fmt.Sprintf("runOriginalID: C++ %v (inputs %v), Go %v (inputs %v)",
				cm.RunOriginalID, cpp.IDs, gm.RunOriginalID, gor.IDs)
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
			tr[c].Set(k, r.Float64()-0.5)
			if c == k {
				tr[c].Set(k, tr[c].At(k)+1.5)
			}
		}
	}
	tr[3] = la.Vec3{r.Float64() - 0.5, r.Float64() - 0.5, r.Float64() - 0.5}
	return tr
}

func gridBox(r *rand.Rand) la.Mat3x4 {
	var lo, size la.Vec3
	for k := range 3 {
		lo.Set(k, float64(r.IntN(4))/2)
		size.Set(k, float64(1+r.IntN(4))/2)
	}
	return la.Mat3x4{{size.X, 0, 0}, {0, size.Y, 0}, {0, 0, size.Z}, lo}
}

// sphere is a UV sphere with n rings and 2n segments.
func sphere(n int, center la.Vec3, radius float64) glMesh {
	var m glMesh
	m.NumProp = 3
	add := func(p la.Vec3) {
		p = p.Scale(radius).Add(center)
		m.VertProperties = append(m.VertProperties, float32(p.X), float32(p.Y), float32(p.Z))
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
		m.VertProperties = append(m.VertProperties, float32(p.X), float32(p.Y), float32(p.Z))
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
			tr[3].Set(k, tr[3].At(k)+float64(r.IntN(3)-1)*1e-7)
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

// translateGL moves a mesh by v.
func translateGL(m glMesh, v la.Vec3) glMesh {
	m.VertProperties = append([]float32(nil), m.VertProperties...)
	for i := 0; i+2 < len(m.VertProperties); i += int(m.NumProp) {
		for k := range 3 {
			m.VertProperties[i+k] = float32(float64(m.VertProperties[i+k]) + v.At(k))
		}
	}
	return m
}

// randInput is a random input mesh, sometimes moved far off so that its
// bounding box is disjoint from the others'.
func randInput(r *rand.Rand) glMesh {
	m := randMesh(r)
	if r.IntN(4) == 0 {
		m = translateGL(m, la.Vec3{float64(4 * r.IntN(3)), float64(4 * r.IntN(2)), 0})
	}
	return m
}

// randProgram builds a random program on 2 to 7 inputs. Most operations
// take the latest results, as karabako's chain of add and subtract does;
// some reuse an earlier step, which is then shared.
func randProgram(r *rand.Rand) []step {
	numInput := 2 + r.IntN(2)
	if r.IntN(3) == 0 {
		numInput = 2 + r.IntN(6)
	}
	var steps []step
	var pool []int // steps not yet used
	take := func() int {
		k := r.IntN(len(pool))
		if r.IntN(2) == 0 {
			// the latest
			k = len(pool) - 1
		}
		s := pool[k]
		pool = append(pool[:k], pool[k+1:]...)
		return s
	}
	op := func() {
		var st step
		if r.IntN(5) == 0 {
			st.Op = []string{"union", "union", "difference", "intersection"}[r.IntN(4)]
			n := 2 + r.IntN(len(pool)-1)
			for range n {
				st.Args = append(st.Args, take())
			}
		} else {
			st.Op = []string{"add", "add", "subtract", "subtract", "intersect"}[r.IntN(5)]
			// karabako's accumulator is the first operand
			a := take()
			b := take()
			if r.IntN(3) == 0 {
				a, b = b, a
			}
			st.Args = []int{a, b}
		}
		if r.IntN(8) == 0 && len(steps) > 0 {
			// share an earlier step instead of the last operand, which
			// goes back in the pool
			last := len(st.Args) - 1
			pool = append(pool, st.Args[last])
			st.Args[last] = r.IntN(len(steps))
		}
		st.Eval = r.IntN(10) == 0
		steps = append(steps, st)
		pool = append(pool, len(steps)-1)
	}
	for range numInput {
		m := randInput(r)
		steps = append(steps, step{Op: "mesh", Mesh: &m})
		pool = append(pool, len(steps)-1)
		for len(pool) >= 2 && r.IntN(3) != 0 {
			op()
		}
	}
	for len(pool) >= 2 {
		op()
	}
	// Evaluating step k flattens an operation j < k that only k's tree
	// uses yet, but the C++ does not if a later step still holds j's
	// handle: Go cannot tell, so such steps are not evaluated early.
	lastUse := make([]int, len(steps))
	for k, st := range steps {
		for _, a := range st.Args {
			lastUse[a] = k
		}
	}
	for k := range steps {
		for j := range k {
			if steps[k].Eval && steps[j].Op != "mesh" && lastUse[j] > k {
				steps[k].Eval = false
			}
		}
	}
	return steps
}

func randCases(seed uint64, n int) []testCase {
	r := rand.New(rand.NewPCG(seed, 6))
	var cases []testCase
	for len(cases) < n {
		var c testCase
		if r.IntN(5) == 0 {
			// nearly coplanar: the same rotation of two grid boxes
			tr := randAffine(r)
			a := fromImpl(mesh.NewShape(mesh.Cube, tr.Compose(gridBox(r))))
			b := fromImpl(mesh.NewShape(mesh.Cube, tr.Compose(gridBox(r))))
			op := []string{"add", "subtract", "intersect"}[r.IntN(3)]
			c.Steps = []step{{Op: "mesh", Mesh: &a}, {Op: "mesh", Mesh: &b}, {Op: op, Args: []int{0, 1}}}
		} else {
			c.Steps = randProgram(r)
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
				t.Errorf("case %s (%v): %s", c.Name, c, d)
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

// TestDiffLargeUnion unions more meshes than BatchUnion checks for
// disjointness at once (kMaxUnionSize), some overlapping.
func TestDiffLargeUnion(t *testing.T) {
	if testing.Short() {
		t.Skip("slow")
	}
	r := rand.New(rand.NewPCG(7, 7))
	var c testCase
	c.Name = "large union"
	var args []int
	for i := range 1100 {
		x, y := float64(i%40), float64(i/40)
		tr := la.Mat3x4{{0.6, 0, 0}, {0, 0.6, 0}, {0, 0, 0.6}, {x * 0.5, y * 0.5, float64(r.IntN(2)) * 0.3}}
		m := fromImpl(mesh.NewShape(mesh.Cube, tr))
		c.Steps = append(c.Steps, step{Op: "mesh", Mesh: &m})
		args = append(args, i)
	}
	c.Steps = append(c.Steps, step{Op: "union", Args: args})
	cpp := runCpp(t, []testCase{c})
	if d := diff(cpp[0], runGo(c)); d != "" {
		t.Error(d)
	}
	t.Logf("%d tris", cpp[0].NumTri)
}

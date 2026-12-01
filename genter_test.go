package genter_test

// Ported from manifold/test/manifold_test.cpp and manifold/test/test_main.cpp

import (
	"math"
	"slices"
	"testing"

	"github.com/hexbrick-tech/genter"
	"github.com/hexbrick-tech/genter/internal/la"
)

func tetGL() genter.MeshGL {
	return genter.MeshGL{
		NumProp: 5,
		VertProperties: []float32{
			-1, -1, 1, 0, 0,
			-1, 1, -1, 1, -1,
			1, -1, -1, 2, -2,
			1, 1, 1, 3, -3,
			-1, 1, -1, 4, -4,
			1, -1, -1, 5, -5,
			1, 1, 1, 6, -6,
		},
		TriVerts:      []uint32{2, 0, 1, 0, 3, 1, 2, 3, 0, 6, 5, 4},
		MergeFromVert: []uint32{4, 5, 6},
		MergeToVert:   []uint32{1, 2, 3},
	}
}

// cubeSTL is an STL-style MeshGL with face normals: not manifold until
// merged.
func cubeSTL() genter.MeshGL {
	in := genter.Cube(la.Vec3{1, 1, 1}, true).GetMeshGL()
	cube := genter.MeshGL{NumProp: 6}
	vert := uint32(0)
	for tri := range in.NumTri() {
		var triPos [3]la.Vec3
		for i := range 3 {
			cube.TriVerts = append(cube.TriVerts, vert)
			vert++
			for j := range 3 {
				triPos[i].Set(j, float64(in.VertProperties[int(in.NumProp)*int(in.TriVerts[3*tri+i])+j]))
			}
		}
		normal := la.Normalize(la.Cross(triPos[1].Sub(triPos[0]), triPos[2].Sub(triPos[0])))
		for i := range 3 {
			for j := range 3 {
				cube.VertProperties = append(cube.VertProperties, float32(triPos[i].At(j)))
			}
			for j := range 3 {
				cube.VertProperties = append(cube.VertProperties, float32(normal.At(j)))
			}
		}
	}
	cube.RunOriginalID = append(cube.RunOriginalID, genter.ReserveIDs(1))
	return cube
}

func cubeUV() genter.MeshGL {
	return genter.MeshGL{
		NumProp: 5,
		VertProperties: []float32{
			0.5, -0.5, 0.5, 0.5, 0.66,
			-0.5, -0.5, 0.5, 0.25, 0.66,
			0.5, 0.5, 0.5, 0.5, 0.33,
			-0.5, 0.5, 0.5, 0.25, 0.33,
			-0.5, -0.5, -0.5, 1.0, 0.66,
			0.5, -0.5, -0.5, 0.75, 0.66,
			-0.5, 0.5, -0.5, 1.0, 0.33,
			0.5, 0.5, -0.5, 0.75, 0.33,
			-0.5, -0.5, -0.5, 0.0, 0.66,
			-0.5, 0.5, -0.5, 0.0, 0.33,
			-0.5, 0.5, -0.5, 0.25, 0.0,
			0.5, 0.5, -0.5, 0.5, 0.0,
			-0.5, -0.5, -0.5, 0.25, 1.0,
			0.5, -0.5, -0.5, 0.5, 1.0,
		},
		TriVerts: []uint32{3, 1, 0, 3, 0, 2, 7, 5, 4, 7, 4, 6, 2, 0, 5, 2, 5, 7,
			9, 8, 1, 9, 1, 3, 11, 10, 3, 11, 3, 2, 0, 1, 12, 0, 12, 13},
		MergeFromVert: []uint32{8, 12, 13, 9, 10, 11},
		MergeToVert:   []uint32{4, 4, 5, 6, 6, 7},
		RunOriginalID: []uint32{genter.ReserveIDs(1)},
	}
}

// identical is the C++ Identical: the same positions in order, and the
// same triangles in any order.
func identical(t *testing.T, a, b genter.MeshGL) {
	t.Helper()
	if a.NumVert() != b.NumVert() {
		t.Fatalf("NumVert %d != %d", a.NumVert(), b.NumVert())
	}
	for i := range a.NumVert() {
		if d := la.Length(a.GetVertPos(i).Sub(b.GetVertPos(i))); d > 0.0001 {
			t.Fatalf("vert %d moved by %g", i, d)
		}
	}
	if len(a.TriVerts) != len(b.TriVerts) {
		t.Fatalf("NumTri %d != %d", a.NumTri(), b.NumTri())
	}
	tris := func(m genter.MeshGL) [][3]uint32 {
		out := make([][3]uint32, m.NumTri())
		for i := range out {
			out[i] = [3]uint32{m.TriVerts[3*i], m.TriVerts[3*i+1], m.TriVerts[3*i+2]}
		}
		slices.SortFunc(out, func(x, y [3]uint32) int {
			for k := range 3 {
				if x[k] != y[k] {
					return int(x[k]) - int(y[k])
				}
			}
			return 0
		})
		return out
	}
	if !slices.Equal(tris(a), tris(b)) {
		t.Fatalf("triangles differ")
	}
}

func expectFloatEq(t *testing.T, name string, got, want float64) {
	t.Helper()
	// gtest's EXPECT_FLOAT_EQ: within 4 ULPs of float32
	if float32(got) != float32(want) && math.Abs(got-want) > 4*float64(math.Nextafter32(float32(math.Abs(want)), float32(math.Inf(1)))-float32(math.Abs(want))) {
		t.Errorf("%s = %v, want %v", name, got, want)
	}
}

func expectStatus(t *testing.T, m genter.Manifold, empty bool, status genter.Error) {
	t.Helper()
	if m.IsEmpty() != empty {
		t.Errorf("IsEmpty = %v, want %v", m.IsEmpty(), empty)
	}
	if m.Status() != status {
		t.Errorf("Status = %v, want %v", m.Status(), status)
	}
}

func TestGetMeshGLRoundTrip(t *testing.T) {
	for _, m := range []genter.Manifold{genter.Cube(la.Vec3{1, 2, 3}, true), genter.Tetrahedron()} {
		out := m.GetMeshGL()
		m2 := genter.FromMeshGL(&out)
		out2 := m2.GetMeshGL()
		identical(t, out, out2)
	}
}

func TestEmpty(t *testing.T) {
	var empty genter.MeshGL
	empty.NumProp = 3
	expectStatus(t, genter.FromMeshGL(&empty), true, genter.NoError)
}

func TestValidInput(t *testing.T) {
	in := tetGL()
	expectStatus(t, genter.FromMeshGL(&in), false, genter.NoError)
}

func TestValidInputOneRunIndex(t *testing.T) {
	empty := genter.MeshGL{NumProp: 3, RunIndex: []uint32{0}}
	expectStatus(t, genter.FromMeshGL(&empty), true, genter.NoError)
}

func TestInvalidInput(t *testing.T) {
	tests := []struct {
		name   string
		edit   func(*genter.MeshGL)
		status genter.Error
	}{
		{"1", func(m *genter.MeshGL) { m.VertProperties[2*3+1] = float32(math.NaN()) }, genter.NonFiniteVertex},
		{"2", func(m *genter.MeshGL) { m.TriVerts[2*3+1], m.TriVerts[2*3+2] = m.TriVerts[2*3+2], m.TriVerts[2*3+1] }, genter.NotManifold},
		{"3", func(m *genter.MeshGL) {
			for i, v := range m.TriVerts {
				if v == 2 {
					m.TriVerts[i] = ^uint32(1) // -2
				}
			}
		}, genter.VertexOutOfBounds},
		{"4", func(m *genter.MeshGL) {
			for i, v := range m.TriVerts {
				if v == 2 {
					m.TriVerts[i] = 4
				}
			}
		}, genter.NotManifold},
		{"5", func(m *genter.MeshGL) { m.MergeFromVert[len(m.MergeFromVert)-1] = 7 }, genter.MergeIndexOutOfBounds},
		{"OddHalfedgeCount", func(m *genter.MeshGL) { m.TriVerts = append(m.TriVerts, 2, 0, 1) }, genter.NotManifold},
		{"6", func(m *genter.MeshGL) { m.TriVerts[len(m.TriVerts)-1] = 7 }, genter.VertexOutOfBounds},
		{"RunIndexPastEnd", func(m *genter.MeshGL) {
			m.RunIndex = []uint32{0, 3000}
			m.RunOriginalID = []uint32{1}
		}, genter.RunIndexWrongLength},
		{"RunIndexDecreasing", func(m *genter.MeshGL) {
			m.RunIndex = []uint32{0, 9, 6, uint32(len(m.TriVerts))}
			m.RunOriginalID = []uint32{1, 2, 3}
		}, genter.RunIndexWrongLength},
		{"RunIndexStart", func(m *genter.MeshGL) {
			m.RunIndex = []uint32{6}
			m.RunOriginalID = []uint32{1}
		}, genter.RunIndexWrongLength},
		{"RunIDsWithoutIndex", func(m *genter.MeshGL) {
			m.RunIndex = nil
			m.RunOriginalID = []uint32{1, 2}
		}, genter.RunIndexWrongLength},
		{"ShortTangents", func(m *genter.MeshGL) { m.HalfedgeTangent = []float32{1, 1, 1, 1} }, genter.InvalidConstruction},
	}
	for _, tt := range tests {
		t.Run(tt.name, func(t *testing.T) {
			in := tetGL()
			tt.edit(&in)
			expectStatus(t, genter.FromMeshGL(&in), true, tt.status)
		})
	}
}

func TestInvalidInput7(t *testing.T) {
	in := cubeUV()
	in.RunIndex = []uint32{0, 1, uint32(len(in.TriVerts))}
	expectStatus(t, genter.FromMeshGL(&in), true, genter.RunIndexWrongLength)
}

func TestLongTangents(t *testing.T) {
	in := tetGL()
	in.HalfedgeTangent = make([]float32, 4*len(in.TriVerts)+4)
	if s := genter.FromMeshGL(&in).Status(); s != genter.NoError {
		t.Errorf("Status = %v", s)
	}
}

func TestInvalidInputNoProperties(t *testing.T) {
	in := genter.MeshGL{NumProp: 0, VertProperties: make([]float32, 15)}
	expectStatus(t, genter.FromMeshGL(&in), true, genter.MissingPositionProperties)
}

func TestOppositeFace(t *testing.T) {
	gl := genter.MeshGL{
		NumProp: 3,
		VertProperties: []float32{
			0, 0, 0, 1, 0, 0, 0, 1, 0, 1, 1, 0,
			0, 0, 1, 1, 0, 1, 0, 1, 1, 1, 1, 1,
			2, 0, 0, 2, 1, 0, 2, 0, 1, 2, 1, 1,
		},
		TriVerts: []uint32{
			0, 1, 4, 0, 2, 3, 0, 3, 1, 0, 4, 2,
			1, 3, 5, 1, 3, 9, 1, 5, 3, 1, 5, 4,
			1, 8, 5, 1, 9, 8, 2, 4, 6, 2, 6, 7,
			2, 7, 3, 3, 5, 7, 3, 7, 5, 3, 7, 11,
			3, 11, 9, 4, 5, 6, 5, 7, 6, 5, 8, 10,
			5, 10, 7, 7, 10, 11, 8, 9, 10, 9, 11, 10,
		},
	}
	man := genter.FromMeshGL(&gl)
	if man.Status() != genter.NoError {
		t.Fatalf("Status = %v", man.Status())
	}
	if man.NumVert() != 12 {
		t.Errorf("NumVert = %d, want 12", man.NumVert())
	}
	expectFloatEq(t, "Volume", man.Volume(), 2)
}

func checkCube(t *testing.T, in genter.MeshGL) {
	t.Helper()
	cube := genter.FromMeshGL(&in)
	// The C++ calls AsOriginal() here, which does not change these.
	if cube.NumTri() != 12 || cube.NumVert() != 8 || cube.NumPropVert() != 24 {
		t.Errorf("NumTri/NumVert/NumPropVert = %d/%d/%d, want 12/8/24", cube.NumTri(), cube.NumVert(), cube.NumPropVert())
	}
	expectFloatEq(t, "Volume", cube.Volume(), 1)
	expectFloatEq(t, "SurfaceArea", cube.SurfaceArea(), 6)
}

func TestMerge(t *testing.T) {
	stl := cubeSTL()
	if stl.NumTri() != 12 || stl.NumVert() != 36 {
		t.Fatalf("cubeSTL: %d tris, %d verts", stl.NumTri(), stl.NumVert())
	}
	expectStatus(t, genter.FromMeshGL(&stl), true, genter.NotManifold)

	if !genter.Merge(&stl) {
		t.Fatal("Merge = false")
	}
	if len(stl.MergeFromVert) != 28 {
		t.Errorf("len(MergeFromVert) = %d, want 28", len(stl.MergeFromVert))
	}
	checkCube(t, stl)

	if genter.Merge(&stl) {
		t.Error("second Merge = true")
	}
	if len(stl.MergeFromVert) != 28 {
		t.Errorf("len(MergeFromVert) = %d, want 28", len(stl.MergeFromVert))
	}
	stl.MergeFromVert = stl.MergeFromVert[:14]
	stl.MergeToVert = stl.MergeToVert[:14]
	if !genter.Merge(&stl) {
		t.Fatal("Merge after truncation = false")
	}
	if len(stl.MergeFromVert) != 28 {
		t.Errorf("len(MergeFromVert) = %d, want 28", len(stl.MergeFromVert))
	}
	checkCube(t, stl)
}

func TestMergeEmpty(t *testing.T) {
	shape := genter.MeshGL{NumProp: 7}
	for i := range uint32(36) {
		shape.TriVerts = append(shape.TriVerts, i)
	}
	const a, b = float32(0.434500008821487), float32(-0.43450000882149)
	shape.VertProperties = []float32{
		0.0, 0.5, a, 0.0, 0.0, 0.0, 0.0,
		0.0, -0.5, b, 0.0, 0.0, 1.0, 1.0,
		0.0, 0.5, b, 0.0, 0.0, 0.0, 1.0,
		0.0, -0.5, b, 0.0, 0.0, 1.0, 1.0,
		0.0, 0.5, a, 0.0, 0.0, 0.0, 0.0,
		0.0, -0.5, a, 0.0, 0.0, 1.0, 0.0,
		0.0, 0.5, a, 0.0, 0.0, 0.0, 0.0,
		negZero, 0.5, b, 0.0, 0.0, 1.0, 1.0,
		negZero, 0.5, a, 0.0, 0.0, 0.0, 1.0,
		negZero, 0.5, b, 0.0, 0.0, 1.0, 1.0,
		0.0, 0.5, a, 0.0, 0.0, 0.0, 0.0,
		0.0, 0.5, b, 0.0, 0.0, 1.0, 0.0,
		0.0, 0.5, a, 0.0, 0.0, 0.0, 0.0,
		negZero, -0.5, a, 0.0, 0.0, 1.0, 1.0,
		0.0, -0.5, a, 0.0, 0.0, 0.0, 1.0,
		negZero, -0.5, a, 0.0, 0.0, 1.0, 1.0,
		0.0, 0.5, a, 0.0, 0.0, 0.0, 0.0,
		negZero, 0.5, a, 0.0, 0.0, 1.0, 0.0,
		negZero, 0.5, b, 0.0, 0.0, 0.0, 0.0,
		negZero, -0.5, a, 0.0, 0.0, 1.0, 1.0,
		negZero, 0.5, a, 0.0, 0.0, 0.0, 1.0,
		negZero, -0.5, a, 0.0, 0.0, 1.0, 1.0,
		negZero, 0.5, b, 0.0, 0.0, 0.0, 0.0,
		negZero, -0.5, b, 0.0, 0.0, 1.0, 0.0,
		negZero, -0.5, a, 0.0, 0.0, 0.0, 0.0,
		0.0, -0.5, b, 0.0, 0.0, 1.0, 1.0,
		0.0, -0.5, a, 0.0, 0.0, 0.0, 1.0,
		0.0, -0.5, b, 0.0, 0.0, 1.0, 1.0,
		negZero, -0.5, a, 0.0, 0.0, 0.0, 0.0,
		negZero, -0.5, b, 0.0, 0.0, 1.0, 0.0,
		0.0, -0.5, b, 0.0, 0.0, 0.0, 0.0,
		negZero, 0.5, b, 0.0, 0.0, 1.0, 1.0,
		0.0, 0.5, b, 0.0, 0.0, 0.0, 1.0,
		negZero, 0.5, b, 0.0, 0.0, 1.0, 1.0,
		0.0, -0.5, b, 0.0, 0.0, 0.0, 0.0,
		negZero, -0.5, b, 0.0, 0.0, 1.0, 0.0,
	}
	if !genter.Merge(&shape) {
		t.Fatal("Merge = false")
	}
	expectStatus(t, genter.FromMeshGL(&shape), true, genter.NoError)
}

var negZero = float32(math.Copysign(0, -1))

func TestPinchedVert(t *testing.T) {
	shape := genter.MeshGL{
		NumProp: 3,
		VertProperties: []float32{
			0, 0, 0,
			1, 1, 0,
			1, -1, 0,
			-0.00001, 0, 0,
			-1, -1, negZero,
			-1, 1, 0,
			0, 0, 2,
			0, 0, -2,
		},
		TriVerts: []uint32{
			0, 2, 6, 2, 1, 6, 1, 0, 6, 4, 3, 6, 3, 5, 6, 5, 4, 6,
			2, 0, 4, 0, 3, 4, 3, 0, 1, 3, 1, 5, 7, 2, 4, 7, 4, 5,
			7, 5, 1, 7, 1, 2,
		},
	}
	touch := genter.FromMeshGL(&shape)
	expectStatus(t, touch, false, genter.NoError)
	if g := touch.Genus(); g != 0 {
		t.Errorf("Genus = %d, want 0", g)
	}
}

func numUnique(s []uint32) int {
	seen := map[uint32]bool{}
	for _, v := range s {
		seen[v] = true
	}
	return len(seen)
}

func TestFaceIDRoundTrip(t *testing.T) {
	cube := genter.Cube(la.Vec3{1, 1, 1}, false)
	if cube.OriginalID() < 0 {
		t.Errorf("OriginalID = %d", cube.OriginalID())
	}
	in := cube.GetMeshGL()
	if n := numUnique(in.FaceID); n != 6 {
		t.Errorf("unique faceIDs = %d, want 6", n)
	}
	in.FaceID = []uint32{3, 3, 3, 3, 3, 3, 5, 5, 5, 5, 5, 5}
	cube2 := genter.FromMeshGL(&in)
	out := cube2.GetMeshGL()
	if n := numUnique(out.FaceID); n != 2 {
		t.Errorf("unique faceIDs = %d, want 2", n)
	}
}

func TestMergeDegenerates(t *testing.T) {
	cube := genter.Cube(la.Vec3{1, 1, 1}, true).GetMeshGL()
	squash := genter.MeshGL{NumProp: 3}
	squash.VertProperties = slices.Clone(cube.VertProperties)
	squash.TriVerts = slices.Clone(cube.TriVerts)
	// Move one vert onto its neighbour and remove a triangle linking them,
	// breaking the manifold.
	squash.VertProperties[len(squash.VertProperties)-1] *= -1
	squash.TriVerts = squash.TriVerts[:len(squash.TriVerts)-3]
	// rotate the degenerate triangle to the middle
	squash.TriVerts = append(squash.TriVerts[3*5:], squash.TriVerts[:3*5]...)
	if !genter.Merge(&squash) {
		t.Fatal("Merge = false")
	}
	expectStatus(t, genter.FromMeshGL(&squash), false, genter.NoError)
}

func TestPrimitives(t *testing.T) {
	cube := genter.Cube(la.Vec3{1, 2, 3}, false)
	if cube.NumTri() != 12 || cube.NumVert() != 8 || cube.Genus() != 0 {
		t.Errorf("cube: %d tris, %d verts, genus %d", cube.NumTri(), cube.NumVert(), cube.Genus())
	}
	expectFloatEq(t, "cube volume", cube.Volume(), 6)
	expectFloatEq(t, "cube area", cube.SurfaceArea(), 22)
	bb := cube.BoundingBox()
	if bb.Min != (la.Vec3{0, 0, 0}) || bb.Max != (la.Vec3{1, 2, 3}) {
		t.Errorf("cube box = %v", bb)
	}

	tet := genter.Tetrahedron()
	expectFloatEq(t, "tet volume", tet.Volume(), 8.0/3)
	if tet.NumTri() != 4 || tet.NumVert() != 4 {
		t.Errorf("tet: %d tris, %d verts", tet.NumTri(), tet.NumVert())
	}

	if s := genter.Cube(la.Vec3{0, 0, 0}, false).Status(); s != genter.InvalidConstruction {
		t.Errorf("zero cube Status = %v", s)
	}
	if s := genter.Cube(la.Vec3{-1, 1, 1}, false).Status(); s != genter.InvalidConstruction {
		t.Errorf("negative cube Status = %v", s)
	}
}

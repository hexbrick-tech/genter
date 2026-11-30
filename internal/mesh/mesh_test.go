package mesh

import (
	"encoding/binary"
	"hash/fnv"
	"math"
	"math/rand/v2"
	"testing"

	"github.com/hexbrick-tech/genter/internal/la"
)

func checkValid(t *testing.T, m *Impl) {
	t.Helper()
	if m.Status != NoError {
		t.Fatalf("Status = %v", m.Status)
	}
	if !m.Is2Manifold() {
		t.Fatal("not a 2-manifold")
	}
	if !m.MatchesTriNormals() {
		t.Fatal("triangles do not match their normals")
	}
	if len(m.MeshRelation.TriRef) != m.NumTri() || len(m.FaceNormal) != m.NumTri() || len(m.VertNormal) != m.NumVert() {
		t.Fatalf("sizes: %d triRef, %d faceNormal for %d tris; %d vertNormal for %d verts",
			len(m.MeshRelation.TriRef), len(m.FaceNormal), m.NumTri(), len(m.VertNormal), m.NumVert())
	}
	for _, h := range m.Halfedge {
		if h.Start < 0 || int(h.Start) >= m.NumVert() || h.Prop < 0 || int(h.Prop) >= m.NumPropVert() {
			t.Fatalf("halfedge %+v out of range", h)
		}
	}
}

func TestShapes(t *testing.T) {
	for _, tt := range []struct {
		shape        Shape
		tris, verts  int
		volume, area float64
	}{
		{Tetrahedron, 4, 4, 8.0 / 3, 8 * math.Sqrt(3)},
		{Cube, 12, 8, 1, 6},
		{Octahedron, 8, 6, 4.0 / 3, 4 * math.Sqrt(3)},
	} {
		m := NewShape(tt.shape, la.Identity3x4)
		checkValid(t, m)
		if m.NumTri() != tt.tris || m.NumVert() != tt.verts {
			t.Errorf("shape %d: %d tris, %d verts", tt.shape, m.NumTri(), m.NumVert())
		}
		if math.Abs(m.Volume()-tt.volume) > 1e-12 || math.Abs(m.SurfaceArea()-tt.area) > 1e-12 {
			t.Errorf("shape %d: volume %g, area %g", tt.shape, m.Volume(), m.SurfaceArea())
		}
		// a cube's six faces each have one CoplanarID shared by two tris
		if tt.shape == Cube {
			ids := map[int32]int{}
			for _, r := range m.MeshRelation.TriRef {
				ids[r.CoplanarID]++
			}
			if len(ids) != 6 {
				t.Errorf("cube: %d coplanar groups, want 6", len(ids))
			}
		}
	}
}

// Any rotation, scale, translation and reordering of a cube's MeshGL,
// with each corner split into three property vertices, builds a valid
// manifold with the transformed volume.
func FuzzCubeMeshGL(f *testing.F) {
	f.Add(uint64(1))
	f.Add(uint64(42))
	f.Fuzz(func(t *testing.T, seed uint64) {
		r := rand.New(rand.NewPCG(seed, 2))
		cube := NewShape(Cube, la.Identity3x4)
		gl := GetMeshGL[float64, uint64](cube, -1)

		// random rotation (axis-angle), scale and translation
		axis := la.Normalize(la.Vec3{r.NormFloat64(), r.NormFloat64(), r.NormFloat64()})
		angle := r.Float64() * 2 * math.Pi
		c, s := math.Cos(angle), math.Sin(angle)
		x, y, z := axis[0], axis[1], axis[2]
		rot := la.Mat3{
			{c + x*x*(1-c), y*x*(1-c) + z*s, z*x*(1-c) - y*s},
			{x*y*(1-c) - z*s, c + y*y*(1-c), z*y*(1-c) + x*s},
			{x*z*(1-c) + y*s, y*z*(1-c) - x*s, c + z*z*(1-c)},
		}
		scale := 0.01 + r.Float64()*100
		shift := la.Vec3{r.NormFloat64() * 100, r.NormFloat64() * 100, r.NormFloat64() * 100}

		// one property vertex per triangle corner, carrying a UV, merged
		// back to the 8 positions
		out := MeshGL64{NumProp: 5}
		numTri := gl.NumTri()
		perm := r.Perm(numTri)
		for _, tri := range perm {
			rotK := r.IntN(3) // rotate the corners, keeping the winding
			for k := range 3 {
				v := int(gl.TriVerts[3*tri+(k+rotK)%3])
				p := rot.MulVec3(gl.GetVertPos(v)).Scale(scale).Add(shift)
				out.VertProperties = append(out.VertProperties, p[0], p[1], p[2], r.Float64(), r.Float64())
				idx := uint64(out.NumVert() - 1)
				out.TriVerts = append(out.TriVerts, idx)
				// merge to the first property vertex at the same corner
				for w := range idx {
					if out.GetVertPos(int(w)) == p {
						out.MergeFromVert = append(out.MergeFromVert, idx)
						out.MergeToVert = append(out.MergeToVert, w)
						break
					}
				}
			}
		}

		m := FromMeshGL(&out)
		checkValid(t, m)
		if m.NumVert() != 8 || m.NumTri() != 12 || m.NumPropVert() != 36 {
			t.Fatalf("%d verts, %d tris, %d prop verts", m.NumVert(), m.NumTri(), m.NumPropVert())
		}
		want := scale * scale * scale
		if math.Abs(m.Volume()-want) > 1e-9*want {
			t.Fatalf("volume %g, want %g", m.Volume(), want)
		}

		// and the output round-trips
		back := GetMeshGL[float64, uint64](m, -1)
		m2 := FromMeshGL(&back)
		checkValid(t, m2)
		if m2.NumVert() != 8 || m2.NumTri() != 12 || m2.Volume() != m.Volume() {
			t.Fatalf("round trip: %d verts, %d tris, volume %g vs %g", m2.NumVert(), m2.NumTri(), m2.Volume(), m.Volume())
		}
	})
}

func TestDisjointSets(t *testing.T) {
	uf := newDisjointSets(6)
	uf.unite(0, 1)
	uf.unite(4, 5)
	uf.unite(1, 5)
	labels, n := uf.connectedComponents()
	if n != 3 {
		t.Fatalf("%d components, want 3", n)
	}
	want := []int32{0, 0, 1, 2, 0, 0}
	for i := range want {
		if labels[i] != want[i] {
			t.Fatalf("labels = %v, want %v", labels, want)
		}
	}
}

// TestCrossPlatformDigest builds randomized cubes (as FuzzCubeMeshGL) and
// hashes the exact bits of the output. The digest must be the same on
// every platform (amd64, arm64, wasm): results are consistent only if the
// floating-point operations are identical.
func TestCrossPlatformDigest(t *testing.T) {
	h := fnv.New64a()
	var buf [8]byte
	put := func(u uint64) {
		binary.LittleEndian.PutUint64(buf[:], u)
		h.Write(buf[:])
	}
	for seed := range uint64(200) {
		r := rand.New(rand.NewPCG(seed, 3))
		// a general affine transform near the identity; the input math is
		// guarded with float64() too, or arm64 would fuse it
		var tr la.Mat3x4
		for c := range 4 {
			for k := range 3 {
				d := float64(0.3 * (r.Float64() - 0.5))
				if c == k {
					d += 1
				}
				tr[c][k] = d
			}
		}
		tr[3] = tr[3].Add(la.Vec3{r.NormFloat64(), r.NormFloat64(), r.NormFloat64()})
		m := NewShape(Shape(seed%3), tr)
		gl := GetMeshGL[float64, uint64](m, -1)
		for _, v := range gl.VertProperties {
			put(math.Float64bits(v))
		}
		for _, v := range gl.TriVerts {
			put(v)
		}
		for _, v := range gl.FaceID {
			put(v)
		}
		for _, n := range m.VertNormal {
			put(math.Float64bits(n[0]) ^ math.Float64bits(n[1])<<1 ^ math.Float64bits(n[2])<<2)
		}
		put(math.Float64bits(m.Volume()))
		put(math.Float64bits(m.SurfaceArea()))
	}
	const want = 0xe91ebc21033c8e5
	if got := h.Sum64(); got != want {
		t.Errorf("digest = %#x, want %#x", got, uint64(want))
	}
}

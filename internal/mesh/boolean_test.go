package mesh

import (
	"encoding/binary"
	"hash/fnv"
	"math"
	"math/rand/v2"
	"testing"

	"github.com/hexbrick-tech/genter/internal/la"
)

func translate(x, y, z float64) la.Mat3x4 {
	return la.Mat3x4{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}, {x, y, z}}
}

func scaleTranslate(s, t la.Vec3) la.Mat3x4 {
	return la.Mat3x4{{s.X, 0, 0}, {0, s.Y, 0}, {0, 0, s.Z}, t}
}

func boolean(p, q *Impl, op OpType) *Impl {
	return NewBoolean3(p, q, op).Result(op)
}

func genus(m *Impl) int {
	chi := m.NumVert() - m.NumEdge() + m.NumTri()
	return 1 - chi/2
}

func checkBoolean(t *testing.T, r *Impl, volume, area float64, wantGenus int) {
	t.Helper()
	if r.IsEmpty() {
		if volume != 0 {
			t.Fatalf("empty result, want volume %g", volume)
		}
		return
	}
	checkValid(t, r)
	if math.Abs(r.Volume()-volume) > 1e-9 {
		t.Errorf("volume %.17g, want %g", r.Volume(), volume)
	}
	if area >= 0 && math.Abs(r.SurfaceArea()-area) > 1e-9 {
		t.Errorf("area %.17g, want %g", r.SurfaceArea(), area)
	}
	if g := genus(r); g != wantGenus {
		t.Errorf("genus %d, want %d", g, wantGenus)
	}
}

func TestBooleanCubes(t *testing.T) {
	a := NewShape(Cube, la.Identity3x4)
	b := NewShape(Cube, translate(0.5, 0.5, 0.5))
	checkBoolean(t, boolean(a, b, Add), 2-0.125, 6+6-3*0.25*2, 0)
	checkBoolean(t, boolean(a, b, Subtract), 1-0.125, 6, 0)
	checkBoolean(t, boolean(a, b, Intersect), 0.125, 6*0.25, 0)
}

// Faces in the same plane: the perturbation must decide consistently.
func TestBooleanCoplanar(t *testing.T) {
	a := NewShape(Cube, la.Identity3x4)
	b := NewShape(Cube, translate(0.5, 0, 0))
	checkBoolean(t, boolean(a, b, Add), 1.5, 2+4*1.5, 0)
	checkBoolean(t, boolean(a, b, Subtract), 0.5, 2+4*0.5, 0)
	checkBoolean(t, boolean(a, b, Intersect), 0.5, 2+4*0.5, 0)

	// identical
	c := NewShape(Cube, la.Identity3x4)
	checkBoolean(t, boolean(a, c, Add), 1, 6, 0)
	checkBoolean(t, boolean(a, c, Subtract), 0, 0, 0)
	checkBoolean(t, boolean(a, c, Intersect), 1, 6, 0)

	// touching at a face
	d := NewShape(Cube, translate(1, 0, 0))
	checkBoolean(t, boolean(a, d, Add), 2, 10, 0)
	checkBoolean(t, boolean(a, d, Subtract), 1, 6, 0)
	checkBoolean(t, boolean(a, d, Intersect), 0, 0, 0)
}

// A hole through a cube: faces with holes go through the ear clipper's
// keyholing.
func TestBooleanHole(t *testing.T) {
	a := NewShape(Cube, la.Identity3x4)
	b := NewShape(Cube, scaleTranslate(la.Vec3{0.5, 0.5, 3}, la.Vec3{0.25, 0.25, -1}))
	r := boolean(a, b, Subtract)
	checkBoolean(t, r, 0.75, 6-2*0.25+4*0.5, 1)

	// a blind pocket in the top face
	c := NewShape(Cube, scaleTranslate(la.Vec3{0.5, 0.5, 1}, la.Vec3{0.25, 0.25, 0.5}))
	checkBoolean(t, boolean(a, c, Subtract), 1-0.125, 6+4*0.25, 0)
}

func TestBooleanSelf(t *testing.T) {
	// a vert of the tetrahedron goes through the octahedron's face
	a := NewShape(Octahedron, la.Identity3x4)
	b := NewShape(Tetrahedron, scaleTranslate(la.Vec3{0.5, 0.5, 0.5}, la.Vec3{0.4, 0.3, 0.2}))
	sum := boolean(a, b, Add)
	diff := boolean(a, b, Subtract)
	inter := boolean(a, b, Intersect)
	for _, r := range []*Impl{sum, diff, inter} {
		checkValid(t, r)
	}
	va, vb := a.Volume(), b.Volume()
	if math.Abs(sum.Volume()+inter.Volume()-va-vb) > 1e-12 {
		t.Errorf("V(A+B) + V(A^B) = %g, V(A) + V(B) = %g", sum.Volume()+inter.Volume(), va+vb)
	}
	if math.Abs(diff.Volume()+inter.Volume()-va) > 1e-12 {
		t.Errorf("V(A-B) + V(A^B) = %g, V(A) = %g", diff.Volume()+inter.Volume(), va)
	}
}

// FuzzBoolean checks that random overlapping shapes combine into valid
// manifolds with consistent volumes.
func FuzzBoolean(f *testing.F) {
	for i := range uint64(8) {
		f.Add(i)
	}
	f.Fuzz(func(t *testing.T, seed uint64) {
		r := rand.New(rand.NewPCG(seed, 4))
		randShape := func() *Impl {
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
			return NewShape(Shape(r.IntN(3)), tr)
		}
		a, b := randShape(), randShape()
		sum := boolean(a, b, Add)
		diff := boolean(a, b, Subtract)
		inter := boolean(a, b, Intersect)
		for _, m := range []*Impl{sum, diff, inter} {
			if !m.IsEmpty() {
				checkValid(t, m)
			}
		}
		va, vb := a.Volume(), b.Volume()
		tol := 1e-9 * (va + vb)
		if math.Abs(sum.Volume()+inter.Volume()-va-vb) > tol {
			t.Errorf("V(A+B) + V(A^B) = %g, V(A) + V(B) = %g", sum.Volume()+inter.Volume(), va+vb)
		}
		if math.Abs(diff.Volume()+inter.Volume()-va) > tol {
			t.Errorf("V(A-B) + V(A^B) = %g, V(A) = %g", diff.Volume()+inter.Volume(), va)
		}
	})
}

// FuzzBooleanGrid is FuzzBoolean with boxes on a coarse grid, so that
// faces, edges and verts coincide: the cases symbolic perturbation is for.
func FuzzBooleanGrid(f *testing.F) {
	for i := range uint64(8) {
		f.Add(i)
	}
	f.Fuzz(func(t *testing.T, seed uint64) {
		r := rand.New(rand.NewPCG(seed, 5))
		randBox := func() *Impl {
			var lo, size la.Vec3
			for k := range 3 {
				lo.Set(k, float64(r.IntN(4))/2)
				size.Set(k, float64(1+r.IntN(4))/2)
			}
			return NewShape(Cube, scaleTranslate(size, lo))
		}
		a, b := randBox(), randBox()
		if r.IntN(2) == 0 {
			// make a non-convex operand
			a = boolean(a, randBox(), Add)
		}
		sum := boolean(a, b, Add)
		diff := boolean(a, b, Subtract)
		inter := boolean(a, b, Intersect)
		for _, m := range []*Impl{sum, diff, inter} {
			if !m.IsEmpty() {
				checkValid(t, m)
			}
		}
		va, vb := a.Volume(), b.Volume()
		if math.Abs(sum.Volume()+inter.Volume()-va-vb) > 1e-12 {
			t.Errorf("V(A+B) + V(A^B) = %g, V(A) + V(B) = %g", sum.Volume()+inter.Volume(), va+vb)
		}
		if math.Abs(diff.Volume()+inter.Volume()-va) > 1e-12 {
			t.Errorf("V(A-B) + V(A^B) = %g, V(A) = %g", diff.Volume()+inter.Volume(), va)
		}
	})
}

// TestBooleanDigest is TestCrossPlatformDigest for Booleans: it hashes the
// exact output of random Booleans, which must be the same on every
// platform.
func TestBooleanDigest(t *testing.T) {
	h := fnv.New64a()
	var buf [8]byte
	put := func(u uint64) {
		binary.LittleEndian.PutUint64(buf[:], u)
		h.Write(buf[:])
	}
	r := rand.New(rand.NewPCG(7, 7))
	randShape := func() *Impl {
		var tr la.Mat3x4
		for c := range 4 {
			for k := range 3 {
				d := float64(0.6 * (r.Float64() - 0.5))
				if c == k {
					d += 1
				}
				tr[c].Set(k, d)
			}
		}
		return NewShape(Shape(r.IntN(3)), tr)
	}
	for range 100 {
		a, b := randShape(), randShape()
		op := OpType(r.IntN(3))
		res := boolean(a, b, op)
		gl := GetMeshGL[float64, uint64](res, -1)
		for _, v := range gl.VertProperties {
			put(math.Float64bits(v))
		}
		for _, v := range gl.TriVerts {
			put(v)
		}
		put(math.Float64bits(res.Volume()))
		put(math.Float64bits(res.SurfaceArea()))
	}
	const want = 0x9778b8527d156460
	if got := h.Sum64(); got != want {
		t.Errorf("digest = %#x, want %#x", got, uint64(want))
	}
}

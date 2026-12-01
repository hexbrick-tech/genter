package csg

import (
	"encoding/binary"
	"hash/fnv"
	"math"
	"math/rand/v2"
	"testing"

	"github.com/hexbrick-tech/genter/internal/la"
	"github.com/hexbrick-tech/genter/internal/mesh"
)

func cube(x, y, z, size float64) *Node {
	tr := la.Mat3x4{{size, 0, 0}, {0, size, 0}, {0, 0, size}, {x, y, z}}
	return Leaf(mesh.NewShape(mesh.Cube, tr))
}

func near(a, b float64) bool { return math.Abs(a-b) < 1e-9 }

func TestDisjointChainComposes(t *testing.T) {
	// three disjoint cubes: the chain flattens into one batch, which is
	// composed without a Boolean, so every triangle is kept
	acc := cube(0, 0, 0, 1)
	for i := 1; i < 3; i++ {
		acc = acc.Boolean(cube(float64(2*i), 0, 0, 1), mesh.Add)
	}
	m := acc.Impl()
	if m.NumTri() != 36 || !near(m.Volume(), 3) || !m.IsManifold() {
		t.Errorf("%d tris, volume %g", m.NumTri(), m.Volume())
	}
}

func TestSubtractChain(t *testing.T) {
	// (a - b) - c flattens into a - (b + c)
	a := cube(0, 0, 0, 4)
	r := a.Boolean(cube(-1, -1, -1, 2), mesh.Subtract).Boolean(cube(3, 3, 3, 2), mesh.Subtract)
	m := r.Impl()
	if !near(m.Volume(), 64-1-1) || !m.IsManifold() {
		t.Errorf("volume %g", m.Volume())
	}
}

func TestSharedNode(t *testing.T) {
	// x is used by two operations, so it is evaluated once, by itself,
	// and both see its result
	x := cube(0, 0, 0, 2).Boolean(cube(1, 1, 1, 2), mesh.Add)
	y := x.Boolean(cube(-1, 0, 0, 1), mesh.Add)
	z := x.Boolean(cube(0, 0, 0, 1), mesh.Subtract)
	root := y.Boolean(z, mesh.Intersect)
	vx := 8 + 8 - 1
	if m := root.Impl(); !near(m.Volume(), float64(vx-1)) || !m.IsManifold() {
		t.Errorf("volume %g, want %d", m.Volume(), vx-1)
	}
	if !near(x.Impl().Volume(), float64(vx)) || !near(y.Impl().Volume(), float64(vx+1)) {
		t.Errorf("x volume %g, y volume %g", x.Impl().Volume(), y.Impl().Volume())
	}
}

func TestEvaluatedHandle(t *testing.T) {
	// once a node is evaluated through its Manifold, operations built from
	// it see a leaf
	x := cube(0, 0, 0, 1).Boolean(cube(0.5, 0, 0, 1), mesh.Add)
	x.Impl()
	if !x.handle().IsLeaf() || x.IsLeaf() {
		t.Fatal("handle not a leaf")
	}
	y := cube(0, 0, 0, 1).Boolean(x, mesh.Add)
	// a leaf with a leaf: built in order
	if y.children[1] != x.handleLeaf {
		t.Error("operation built from the node, not its result")
	}
	if !near(y.Impl().Volume(), 1.5) {
		t.Errorf("volume %g", y.Impl().Volume())
	}
}

func TestBatchBooleanOrder(t *testing.T) {
	// the heap pops the meshes with the most vertices first, ties by
	// insertion order
	h := []heapNode{}
	sizes := []int{3, 1, 3, 2}
	for i, s := range sizes {
		impl := &mesh.Impl{VertPos: make([]la.Vec3, s)}
		h = heapPush(h, heapNode{impl, uint64(i)})
	}
	var got []uint64
	for len(h) > 0 {
		var x heapNode
		h, x = heapPop(h)
		got = append(got, x.serial)
	}
	want := []uint64{2, 0, 3, 1}
	for i := range want {
		if got[i] != want[i] {
			t.Fatalf("pop order %v, want %v", got, want)
		}
	}
}

func TestEmpty(t *testing.T) {
	empty := Leaf(mesh.NewEmpty())
	if m := empty.Boolean(cube(0, 0, 0, 1), mesh.Add).Impl(); !near(m.Volume(), 1) {
		t.Errorf("empty + cube: volume %g", m.Volume())
	}
	if m := empty.Boolean(cube(0, 0, 0, 1), mesh.Subtract).Impl(); !m.IsEmpty() {
		t.Errorf("empty - cube not empty")
	}
	if m := BatchUnion(nil); !m.IsEmpty() {
		t.Errorf("empty union not empty")
	}
}

// TestCSGDigest hashes the results of random chains, which compose and
// batch, to compare platforms (amd64 and wasm agree).
func TestCSGDigest(t *testing.T) {
	h := fnv.New64a()
	var buf [8]byte
	put := func(u uint64) {
		binary.LittleEndian.PutUint64(buf[:], u)
		h.Write(buf[:])
	}
	r := rand.New(rand.NewPCG(8, 8))
	randShape := func() *Node {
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
		tr[3].X += float64(3 * r.IntN(3))
		return Leaf(mesh.NewShape(mesh.Shape(r.IntN(3)), tr))
	}
	for range 30 {
		acc := randShape()
		for range 1 + r.IntN(6) {
			acc = acc.Boolean(randShape(), mesh.OpType(r.IntN(2)))
		}
		res := acc.Impl()
		gl := mesh.GetMeshGL[float64, uint64](res, -1)
		for _, v := range gl.VertProperties {
			put(math.Float64bits(v))
		}
		for _, v := range gl.TriVerts {
			put(v)
		}
		put(math.Float64bits(res.Volume()))
		put(math.Float64bits(res.SurfaceArea()))
	}
	const want = 0x1551f7682a4dbdc4
	if got := h.Sum64(); got != want {
		t.Errorf("digest = %#x, want %#x", got, uint64(want))
	}
}

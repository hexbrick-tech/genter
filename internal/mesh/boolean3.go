package mesh

import (
	"math"
	"slices"

	"github.com/hexbrick-tech/genter/internal/la"
	"github.com/hexbrick-tech/genter/internal/robust"
)

// Ported from manifold/src/boolean3.h and manifold/src/boolean3.cpp
//
// The notation is abbreviated, as in the C++. The inputs are P and Q and
// the output R. Numbers are dimensions: vert 0, edge 1, face 2, solid 3.
// x is a winding-number-like quantity from the source paper; s is the
// part of it that "shadows" (is on the correct side). Most arrays are
// sparse: each pair in p1q2 is an edge of P meeting a face of Q, with x12
// and v12 the matching values. Many functions work both ways round; with
// forward false, P and Q are swapped.

// OpType is a Boolean operation.
type OpType int

const (
	Add OpType = iota
	Subtract
	Intersect
)

// intersections holds, forward, the edges of P that cross faces of Q;
// reversed, the faces of P crossed by edges of Q (p1q2 becomes p2q1, and
// so on).
type intersections struct {
	p1q2 [][2]int32
	x12  []int32
	v12  []la.Vec3
}

// Boolean3 holds the intersections of two meshes, from which Result builds
// any of the three operations (with the same perturbation: see
// NewBoolean3).
type Boolean3 struct {
	inP, inQ   *Impl
	expandP    bool
	xv12, xv21 intersections
	w03, w30   []int32
	valid      bool
}

type faceEdge struct {
	edge, start, end int32
	isForward        bool
}

func loadFaceEdges(halfedges Halfedges, tri int32) [3]faceEdge {
	var edge [3]faceEdge
	for i := range int32(3) {
		halfedge := 3*tri + i
		start := halfedges.Start(halfedge)
		end := halfedges.Start(3*tri + int32(next3(int(i))))
		if start < end {
			edge[i] = faceEdge{halfedge, start, end, true}
		} else {
			edge[i] = faceEdge{halfedges.Pair(halfedge), end, start, false}
		}
	}
	return edge
}

func b2i(b bool) int32 {
	if b {
		return 1
	}
	return 0
}

// shadow01 tests vert a0 of A against edge b1 (b1s to b1e) of B along x,
// then y.
func shadow01(expandP, forward bool, a0, b1, b1s, b1e int32, inA, inB *Impl) (int32, la.Vec2) {
	a0x := inA.VertPos[a0][0]
	b1sx := inB.VertPos[b1s][0]
	b1ex := inB.VertPos[b1e][0]
	a0xp := inA.VertNormal[a0][0]
	b1sxp := inB.VertNormal[b1s][0]
	b1exp := inB.VertNormal[b1e][0]
	var s01 int32
	if forward {
		s01 = b2i(robust.Shadows(a0x, b1ex, robust.WithSign(expandP, a0xp)-b1exp)) -
			b2i(robust.Shadows(a0x, b1sx, robust.WithSign(expandP, a0xp)-b1sxp))
	} else {
		s01 = b2i(robust.Shadows(b1sx, a0x, robust.WithSign(expandP, b1sxp)-a0xp)) -
			b2i(robust.Shadows(b1ex, a0x, robust.WithSign(expandP, b1exp)-a0xp))
	}
	nan := math.NaN()
	yz01 := la.Vec2{nan, nan}

	if s01 != 0 {
		yz01 = robust.Interpolate(inB.VertPos[b1s], inB.VertPos[b1e], inA.VertPos[a0][0])
		b1pair := inB.Halfedge.Pair(b1)
		dir := inB.FaceNormal[b1/3][1] + inB.FaceNormal[b1pair/3][1]
		if forward {
			if !robust.Shadows(inA.VertPos[a0][1], yz01[0], -dir) {
				s01 = 0
			}
		} else {
			if !robust.Shadows(yz01[0], inA.VertPos[a0][1], robust.WithSign(expandP, dir)) {
				s01 = 0
			}
		}
	}
	return s01, yz01
}

// kernel11 intersects edge p1 of P with edge q1 of Q, projected along z.
func kernel11(expandP bool, inP, inQ *Impl, p1, p1s, p1e, q1, q1s, q1e int32) (int32, la.Vec4) {
	nan := math.NaN()
	xyzz11 := la.Vec4{nan, nan, nan, nan}
	var s11 int32

	// for pRL[k], qRL[k], k == 0 is the left and k == 1 the right
	k := 0
	var pRL, qRL [2]la.Vec3
	// Either the left or the right must shadow, but not both, so that the
	// intersection is between them.
	shadows := false

	p0 := [2]int32{p1s, p1e}
	for i := range 2 {
		s01, yz01 := shadow01(expandP, true, p0[i], q1, q1s, q1e, inP, inQ)
		// NaN: they do not overlap
		if la.IsFinite(yz01[0]) {
			if i == 0 {
				s11 -= s01
			} else {
				s11 += s01
			}
			if k < 2 && (k == 0 || (s01 != 0) != shadows) {
				shadows = s01 != 0
				pRL[k] = inP.VertPos[p0[i]]
				qRL[k] = la.Vec3{pRL[k][0], yz01[0], yz01[1]}
				k++
			}
		}
	}

	q0 := [2]int32{q1s, q1e}
	for i := range 2 {
		s10, yz10 := shadow01(expandP, false, q0[i], p1, p1s, p1e, inQ, inP)
		if la.IsFinite(yz10[0]) {
			if i == 0 {
				s11 -= s10
			} else {
				s11 += s10
			}
			if k < 2 && (k == 0 || (s10 != 0) != shadows) {
				shadows = s10 != 0
				qRL[k] = inQ.VertPos[q0[i]]
				pRL[k] = la.Vec3{qRL[k][0], yz10[0], yz10[1]}
				k++
			}
		}
	}

	if s11 == 0 { // no intersection
		return 0, xyzz11
	}
	xyzz11 = robust.Intersect(pRL[0], pRL[1], qRL[0], qRL[1])

	p1pair := inP.Halfedge.Pair(p1)
	dirP := inP.FaceNormal[p1/3][2] + inP.FaceNormal[p1pair/3][2]
	q1pair := inQ.Halfedge.Pair(q1)
	dirQ := inQ.FaceNormal[q1/3][2] + inQ.FaceNormal[q1pair/3][2]
	if !robust.Shadows(xyzz11[2], xyzz11[3], robust.WithSign(expandP, dirP)-dirQ) {
		s11 = 0
	}
	return s11, xyzz11
}

// kernel02 tests vert a0 of A against face b2 of B, projected along z.
func kernel02(expandP, forward bool, inA, inB *Impl, a0, b2 int32, edgeB *[3]faceEdge) (int32, float64) {
	var s02 int32

	// for yzzRL[k], k == 0 is the left and k == 1 the right
	k := 0
	var yzzRL [2]la.Vec3
	shadows := false

	for i := range 3 {
		s01, yz01 := shadow01(expandP, forward, a0, edgeB[i].edge, edgeB[i].start, edgeB[i].end, inA, inB)
		if la.IsFinite(yz01[0]) {
			if forward == edgeB[i].isForward {
				s02 -= s01
			} else {
				s02 += s01
			}
			if k < 2 && (k == 0 || (s01 != 0) != shadows) {
				shadows = s01 != 0
				yzzRL[k] = la.Vec3{yz01[0], yz01[1], yz01[1]}
				k++
			}
		}
	}

	if s02 == 0 { // no intersection
		return 0, math.NaN()
	}
	vertPosA := inA.VertPos[a0]
	z02 := robust.Interpolate(yzzRL[0], yzzRL[1], vertPosA[1])[1]
	if forward {
		if !robust.Shadows(vertPosA[2], z02, -inB.FaceNormal[b2][2]) {
			s02 = 0
		}
	} else {
		if !robust.Shadows(z02, vertPosA[2], robust.WithSign(expandP, inB.FaceNormal[b2][2])) {
			s02 = 0
		}
	}
	return s02, z02
}

// kernel12 intersects edge a1 of A with face b2 of B.
func kernel12(expandP, forward bool, inA, inB, inP, inQ *Impl, a1, b2 int32) (int32, la.Vec3) {
	var x12 int32

	// for xzyLR-[k], k == 0 is the left and k == 1 the right
	k := 0
	var xzyLR0, xzyLR1 [2]la.Vec3
	shadows := false

	edgeAStart := inA.Halfedge.Start(a1)
	edgeAEnd := inA.Halfedge.End(a1)
	edgeB := loadFaceEdges(inB.Halfedge, b2)

	for _, vertA := range [2]int32{edgeAStart, edgeAEnd} {
		s, z := kernel02(expandP, forward, inA, inB, vertA, b2, &edgeB)
		if la.IsFinite(z) {
			if (vertA == edgeAStart) == forward {
				x12 += s
			} else {
				x12 -= s
			}
			if k < 2 && (k == 0 || (s != 0) != shadows) {
				shadows = s != 0
				p := inA.VertPos[vertA]
				xzyLR0[k] = la.Vec3{p[0], p[2], p[1]}
				xzyLR1[k] = xzyLR0[k]
				xzyLR1[k][1] = z
				k++
			}
		}
	}

	for i := range 3 {
		var s int32
		var xyzz la.Vec4
		if forward {
			s, xyzz = kernel11(expandP, inP, inQ, a1, edgeAStart, edgeAEnd, edgeB[i].edge, edgeB[i].start, edgeB[i].end)
		} else {
			s, xyzz = kernel11(expandP, inP, inQ, edgeB[i].edge, edgeB[i].start, edgeB[i].end, a1, edgeAStart, edgeAEnd)
		}
		if la.IsFinite(xyzz[0]) {
			if edgeB[i].isForward {
				x12 -= s
			} else {
				x12 += s
			}
			if k < 2 && (k == 0 || (s != 0) != shadows) {
				shadows = s != 0
				xzyLR0[k] = la.Vec3{xyzz[0], xyzz[2], xyzz[1]}
				xzyLR1[k] = xzyLR0[k]
				xzyLR1[k][1] = xyzz[3]
				if !forward {
					xzyLR0[k][1], xzyLR1[k][1] = xzyLR1[k][1], xzyLR0[k][1]
				}
				k++
			}
		}
	}

	if x12 == 0 { // no intersection
		return 0, la.NaN3()
	}
	xzyy := robust.Intersect(xzyLR0[0], xzyLR0[1], xzyLR1[0], xzyLR1[1])
	return x12, la.Vec3{xzyy[0], xzyy[2], xzyy[1]}
}

// intersect12 finds the edges of P crossing faces of Q (forward), or the
// faces of P crossed by edges of Q, sorted by edge then face.
func intersect12(inP, inQ *Impl, expandP, forward bool) intersections {
	// a: 1 (edge), b: 2 (face)
	a, b := inP, inQ
	if !forward {
		a, b = inQ, inP
	}

	queries := make([]la.Box, len(a.Halfedge))
	for i := range queries {
		start := a.Halfedge.Start(int32(i))
		end := a.Halfedge.End(int32(i))
		if start < end {
			queries[i] = la.NewBox(a.VertPos[start], a.VertPos[end])
		} else {
			queries[i] = la.EmptyBox()
		}
	}
	pairs := b.Collider.CollideBoxes(queries, false, nil)

	var result intersections
	for _, pr := range pairs {
		x12, v12 := kernel12(expandP, forward, a, b, inP, inQ, pr.Query, pr.Leaf)
		if la.IsFinite(v12[0]) {
			if forward {
				result.p1q2 = append(result.p1q2, [2]int32{pr.Query, pr.Leaf})
			} else {
				result.p1q2 = append(result.p1q2, [2]int32{pr.Leaf, pr.Query})
			}
			result.x12 = append(result.x12, x12)
			result.v12 = append(result.v12, v12)
		}
	}

	// sort by edge, then face
	index := 0
	if !forward {
		index = 1
	}
	p1q2 := result.p1q2
	i12 := make([]int32, len(p1q2))
	for i := range i12 {
		i12[i] = int32(i)
	}
	slices.SortStableFunc(i12, func(x, y int32) int {
		a, b := p1q2[x], p1q2[y]
		if a[index] != b[index] {
			return int(a[index]) - int(b[index])
		}
		return int(a[1-index]) - int(b[1-index])
	})
	sorted := intersections{
		p1q2: make([][2]int32, len(i12)),
		x12:  make([]int32, len(i12)),
		v12:  make([]la.Vec3, len(i12)),
	}
	for i, old := range i12 {
		sorted.p1q2[i] = result.p1q2[old]
		sorted.x12[i] = result.x12[old]
		sorted.v12[i] = result.v12[old]
	}
	return sorted
}

// winding03 finds the winding number of every vert of P in Q (forward),
// or of Q in P. Verts connected by unbroken edges share it, so only one
// vert per component is tested, and the rest are flood filled.
func winding03(inP, inQ *Impl, p1q2 [][2]int32, expandP, forward bool) []int32 {
	// a: 0 (vert), b: 2 (face)
	a, b := inP, inQ
	if !forward {
		a, b = inQ, inP
	}
	index := 0
	if !forward {
		index = 1
	}

	uA := newDisjointSets(a.NumVert())
	for edge := range int32(len(a.Halfedge)) {
		start := a.Halfedge.Start(edge)
		end := a.Halfedge.End(edge)
		if start >= end {
			continue
		}
		// is the edge broken?
		i, _ := slices.BinarySearchFunc(p1q2, edge, func(pair [2]int32, e int32) int {
			if pair[index] < e {
				return -1
			}
			if pair[index] > e {
				return 1
			}
			return 0
		})
		if i == len(p1q2) || p1q2[i][index] != edge {
			uA.unite(uint32(start), uint32(end))
		}
	}

	// the components: hopefully few
	numVert := a.NumVert()
	isRoot := make([]bool, numVert)
	var verts []la.Vec3
	var vertIdx []int32
	for v := range numVert {
		r := uA.find(uint32(v))
		if !isRoot[r] {
			isRoot[r] = true
			vertIdx = append(vertIdx, int32(r))
			verts = append(verts, a.VertPos[r])
		}
	}

	w03 := make([]int32, numVert)
	pairs := b.Collider.CollidePoints(verts, nil)
	for _, pr := range pairs {
		edgeB := loadFaceEdges(b.Halfedge, pr.Leaf)
		s02, z02 := kernel02(expandP, forward, a, b, vertIdx[pr.Query], pr.Leaf, &edgeB)
		if la.IsFinite(z02) {
			if forward {
				w03[vertIdx[pr.Query]] += s02
			} else {
				w03[vertIdx[pr.Query]] -= s02
			}
		}
	}
	// flood fill
	for i := range numVert {
		root := uA.find(uint32(i))
		if int(root) == i {
			continue
		}
		w03[i] = w03[root]
	}
	return w03
}

// NewBoolean3 finds the intersections of inP and inQ. Symbolic
// perturbation: Add expands both P and Q; Subtract and Intersect contract
// P and expand Q. (Intersect should really contract Q, but this way Split
// is faster, and the cases where it is worse seem rare.)
func NewBoolean3(inP, inQ *Impl, op OpType) *Boolean3 {
	b := &Boolean3{inP: inP, inQ: inQ, expandP: op == Add, valid: true}

	if inP.IsEmpty() || inQ.IsEmpty() || !inP.BBox.DoesOverlap(inQ.BBox) {
		// no overlap: early out
		b.w03 = make([]int32, inP.NumVert())
		b.w30 = make([]int32, inQ.NumVert())
		return b
	}

	// Level 3: the intersections of edges and triangles, keeping only
	// those that intersect, with the direction the edge passes through the
	// triangle.
	b.xv12 = intersect12(inP, inQ, b.expandP, true)
	b.xv21 = intersect12(inP, inQ, b.expandP, false)

	if len(b.xv12.x12) > math.MaxInt32 || len(b.xv21.x12) > math.MaxInt32 {
		b.valid = false
		return b
	}

	// The winding numbers of all the verts, by flood fill: verts on the
	// same connected component have the same winding number.
	b.w03 = winding03(inP, inQ, b.xv12.p1q2, b.expandP, true)
	b.w30 = winding03(inP, inQ, b.xv21.p1q2, b.expandP, false)
	return b
}

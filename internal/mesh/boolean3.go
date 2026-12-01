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
	a0x, a0xp := inA.VertPos[a0].X, inA.VertNormal[a0].X
	b1sx, b1sxp := inB.VertPos[b1s].X, inB.VertNormal[b1s].X
	b1ex, b1exp := inB.VertPos[b1e].X, inB.VertNormal[b1e].X
	var s01 int32
	if forward {
		s01 = shadowXF(expandP, a0x, a0xp, b1sx, b1sxp, b1ex, b1exp)
	} else {
		s01 = shadowXB(expandP, a0x, a0xp, b1sx, b1sxp, b1ex, b1exp)
	}
	if s01 == 0 {
		return 0, nan2()
	}
	return shadowY(expandP, forward, s01, a0, b1, b1s, b1e, inA, inB)
}

func nan2() la.Vec2 {
	nan := math.NaN()
	return la.Vec2{nan, nan}
}

// shadowXF is the first part of shadow01: vert a0 (x, and its normal's x)
// against the ends of edge b1 along x. When it is 0, so is shadow01, with
// NaN yz.
// It is two functions, forward (shadowXF) and not (shadowXB), so that
// each is inlined.
func shadowXF(expandP bool, a0x, a0xp, b1sx, b1sxp, b1ex, b1exp float64) int32 {
	return b2i(robust.Shadows(a0x, b1ex, robust.WithSign(expandP, a0xp)-b1exp)) -
		b2i(robust.Shadows(a0x, b1sx, robust.WithSign(expandP, a0xp)-b1sxp))
}

func shadowXB(expandP bool, a0x, a0xp, b1sx, b1sxp, b1ex, b1exp float64) int32 {
	return b2i(robust.Shadows(b1sx, a0x, robust.WithSign(expandP, b1sxp)-a0xp)) -
		b2i(robust.Shadows(b1ex, a0x, robust.WithSign(expandP, b1exp)-a0xp))
}

// shadowY is the rest of shadow01, for s01 (from shadowXF or shadowXB)
// not 0.
func shadowY(expandP, forward bool, s01, a0, b1, b1s, b1e int32, inA, inB *Impl) (int32, la.Vec2) {
	yz01 := robust.Interpolate(inB.VertPos[b1s], inB.VertPos[b1e], inA.VertPos[a0].X)
	b1pair := inB.Halfedge.Pair(b1)
	dir := inB.FaceNormal[b1/3].Y + inB.FaceNormal[b1pair/3].Y
	if forward {
		if !robust.Shadows(inA.VertPos[a0].Y, yz01.X, -dir) {
			s01 = 0
		}
	} else {
		if !robust.Shadows(yz01.X, inA.VertPos[a0].Y, robust.WithSign(expandP, dir)) {
			s01 = 0
		}
	}
	return s01, yz01
}

// shadow is a result of shadow01.
type shadow struct {
	s  int32
	yz la.Vec2
}

// kernel11 intersects edge p1 (p1s to p1e) of P with edge q1 (q1s to q1e)
// of Q, projected along z, from the shadow01 of P's verts on q1 (sps, spe)
// and of Q's verts on p1 (sqs, sqe).
func kernel11(expandP bool, inP, inQ *Impl, p1, p1s, p1e, q1, q1s, q1e int32, sps, spe, sqs, sqe *shadow) (int32, la.Vec4) {
	p0 := [2]int32{p1s, p1e}
	q0 := [2]int32{q1s, q1e}
	sp := [2]*shadow{sps, spe}
	sq := [2]*shadow{sqs, sqe}
	nan := math.NaN()
	xyzz11 := la.Vec4{nan, nan, nan, nan}
	var s11 int32

	// for pRL[k], qRL[k], k == 0 is the left and k == 1 the right
	k := 0
	var pRL, qRL [2]la.Vec3
	// Either the left or the right must shadow, but not both, so that the
	// intersection is between them.
	shadows := false

	for i := range 2 {
		s01, yz01 := sp[i].s, sp[i].yz
		// NaN: they do not overlap
		if la.IsFinite(yz01.X) {
			if i == 0 {
				s11 -= s01
			} else {
				s11 += s01
			}
			if k < 2 && (k == 0 || (s01 != 0) != shadows) {
				shadows = s01 != 0
				pRL[k] = inP.VertPos[p0[i]]
				qRL[k] = la.Vec3{pRL[k].X, yz01.X, yz01.Y}
				k++
			}
		}
	}

	for i := range 2 {
		s10, yz10 := sq[i].s, sq[i].yz
		if la.IsFinite(yz10.X) {
			if i == 0 {
				s11 -= s10
			} else {
				s11 += s10
			}
			if k < 2 && (k == 0 || (s10 != 0) != shadows) {
				shadows = s10 != 0
				qRL[k] = inQ.VertPos[q0[i]]
				pRL[k] = la.Vec3{qRL[k].X, yz10.X, yz10.Y}
				k++
			}
		}
	}

	if s11 == 0 { // no intersection
		return 0, xyzz11
	}
	xyzz11 = robust.Intersect(pRL[0], pRL[1], qRL[0], qRL[1])

	p1pair := inP.Halfedge.Pair(p1)
	dirP := inP.FaceNormal[p1/3].Z + inP.FaceNormal[p1pair/3].Z
	q1pair := inQ.Halfedge.Pair(q1)
	dirQ := inQ.FaceNormal[q1/3].Z + inQ.FaceNormal[q1pair/3].Z
	if !robust.Shadows(xyzz11.Z, xyzz11.W, robust.WithSign(expandP, dirP)-dirQ) {
		s11 = 0
	}
	return s11, xyzz11
}

// kernel02 tests vert a0 of A against face b2 of B, projected along z.
func kernel02(expandP, forward bool, inA, inB *Impl, a0, b2 int32, edgeB *[3]faceEdge) (int32, float64) {
	var sh [3]shadow
	for i := range 3 {
		sh[i].s, sh[i].yz = shadow01(expandP, forward, a0, edgeB[i].edge, edgeB[i].start, edgeB[i].end, inA, inB)
	}
	return kernel02From(expandP, forward, inA, inB, a0, b2, edgeB, &sh)
}

// kernel02From is kernel02 from the shadow01 of a0 on each edge of b2.
func kernel02From(expandP, forward bool, inA, inB *Impl, a0, b2 int32, edgeB *[3]faceEdge, sh *[3]shadow) (int32, float64) {
	var s02 int32

	// for yzzRL[k], k == 0 is the left and k == 1 the right
	k := 0
	var yzzRL [2]la.Vec3
	shadows := false

	for i := range 3 {
		s01, yz01 := sh[i].s, sh[i].yz
		if la.IsFinite(yz01.X) {
			if forward == edgeB[i].isForward {
				s02 -= s01
			} else {
				s02 += s01
			}
			if k < 2 && (k == 0 || (s01 != 0) != shadows) {
				shadows = s01 != 0
				yzzRL[k] = la.Vec3{yz01.X, yz01.Y, yz01.Y}
				k++
			}
		}
	}

	if s02 == 0 { // no intersection
		return 0, math.NaN()
	}
	vertPosA := inA.VertPos[a0]
	z02 := robust.Interpolate(yzzRL[0], yzzRL[1], vertPosA.Y).Y
	if forward {
		if !robust.Shadows(vertPosA.Z, z02, -inB.FaceNormal[b2].Z) {
			s02 = 0
		}
	} else {
		if !robust.Shadows(z02, vertPosA.Z, robust.WithSign(expandP, inB.FaceNormal[b2].Z)) {
			s02 = 0
		}
	}
	return s02, z02
}

// kernel12 intersects edge a1 of A with face b2 of B.
//
// The C++ calls Kernel02 for both verts of a1 and Kernel11 for each edge of
// b2, which between them test each vert of a1 on each edge of b2 twice, and
// each vert of b2 on a1 twice (Shadow01). Here each is tested once: the
// same values, in the same order.
func kernel12(expandP, forward bool, inA, inB, inP, inQ *Impl, a1, b2 int32) (int32, la.Vec3) {
	var x12 int32

	// for xzyLR-[k], k == 0 is the left and k == 1 the right
	k := 0
	var xzyLR0, xzyLR1 [2]la.Vec3
	shadows := false

	edgeAStart := inA.Halfedge.Start(a1)
	edgeAEnd := inA.Halfedge.End(a1)
	edgeB := loadFaceEdges(inB.Halfedge, b2)
	vertA := [2]int32{edgeAStart, edgeAEnd}

	// the x of each vert, and of its normal: a1's two, and b2's three
	ax0, axp0 := inA.VertPos[edgeAStart].X, inA.VertNormal[edgeAStart].X
	ax1, axp1 := inA.VertPos[edgeAEnd].X, inA.VertNormal[edgeAEnd].X
	var vertB [3]int32
	var bx, bxp [3]float64
	for v := range 3 {
		vertB[v] = inB.Halfedge.Start(3*b2 + int32(v))
		bx[v], bxp[v] = inB.VertPos[vertB[v]].X, inB.VertNormal[vertB[v]].X
	}
	// the ends of edge i of b2, as verts of b2 (it joins i and i+1)
	var endB [3][2]int
	for i := range 3 {
		endB[i] = [2]int{i, next3(i)}
		if !edgeB[i].isForward {
			endB[i] = [2]int{next3(i), i}
		}
	}

	// shA[j][i]: vert j of a1 on edge i of b2; shB[v]: vert v of b2 on a1
	nan := nan2()
	var shA [2][3]shadow
	for i := range 3 {
		vs, ve := endB[i][0], endB[i][1]
		var s0, s1 int32
		if forward {
			s0 = shadowXF(expandP, ax0, axp0, bx[vs], bxp[vs], bx[ve], bxp[ve])
			s1 = shadowXF(expandP, ax1, axp1, bx[vs], bxp[vs], bx[ve], bxp[ve])
		} else {
			s0 = shadowXB(expandP, ax0, axp0, bx[vs], bxp[vs], bx[ve], bxp[ve])
			s1 = shadowXB(expandP, ax1, axp1, bx[vs], bxp[vs], bx[ve], bxp[ve])
		}
		shA[0][i] = shadow{0, nan}
		if s0 != 0 {
			shA[0][i].s, shA[0][i].yz = shadowY(expandP, forward, s0, edgeAStart, edgeB[i].edge, edgeB[i].start, edgeB[i].end, inA, inB)
		}
		shA[1][i] = shadow{0, nan}
		if s1 != 0 {
			shA[1][i].s, shA[1][i].yz = shadowY(expandP, forward, s1, edgeAEnd, edgeB[i].edge, edgeB[i].start, edgeB[i].end, inA, inB)
		}
	}
	var shB [3]shadow
	for v := range 3 {
		var s int32
		if forward {
			s = shadowXB(expandP, bx[v], bxp[v], ax0, axp0, ax1, axp1)
		} else {
			s = shadowXF(expandP, bx[v], bxp[v], ax0, axp0, ax1, axp1)
		}
		shB[v] = shadow{0, nan}
		if s != 0 {
			shB[v].s, shB[v].yz = shadowY(expandP, !forward, s, vertB[v], a1, edgeAStart, edgeAEnd, inB, inA)
		}
	}

	// Kernel02 and Kernel11 sum these signs, so if all are 0 so are theirs:
	// no intersection (40% of the time in a chain of Booleans)
	if shA[0][0].s|shA[0][1].s|shA[0][2].s|shA[1][0].s|shA[1][1].s|shA[1][2].s|
		shB[0].s|shB[1].s|shB[2].s == 0 {
		return 0, la.NaN3()
	}

	for j := range 2 {
		s, z := kernel02From(expandP, forward, inA, inB, vertA[j], b2, &edgeB, &shA[j])
		if la.IsFinite(z) {
			if (j == 0) == forward {
				x12 += s
			} else {
				x12 -= s
			}
			if k < 2 && (k == 0 || (s != 0) != shadows) {
				shadows = s != 0
				p := inA.VertPos[vertA[j]]
				xzyLR0[k] = la.Vec3{p.X, p.Z, p.Y}
				xzyLR1[k] = xzyLR0[k]
				xzyLR1[k].Y = z
				k++
			}
		}
	}

	for i := range 3 {
		// edge i of b2 joins its verts i and i+1
		e := &edgeB[i]
		vs, ve := endB[i][0], endB[i][1]
		var s int32
		var xyzz la.Vec4
		if forward {
			s, xyzz = kernel11(expandP, inP, inQ, a1, edgeAStart, edgeAEnd, e.edge, e.start, e.end, &shA[0][i], &shA[1][i], &shB[vs], &shB[ve])
		} else {
			s, xyzz = kernel11(expandP, inP, inQ, e.edge, e.start, e.end, a1, edgeAStart, edgeAEnd, &shB[vs], &shB[ve], &shA[0][i], &shA[1][i])
		}
		if la.IsFinite(xyzz.X) {
			if edgeB[i].isForward {
				x12 -= s
			} else {
				x12 += s
			}
			if k < 2 && (k == 0 || (s != 0) != shadows) {
				shadows = s != 0
				xzyLR0[k] = la.Vec3{xyzz.X, xyzz.Z, xyzz.Y}
				xzyLR1[k] = xzyLR0[k]
				xzyLR1[k].Y = xyzz.W
				if !forward {
					xzyLR0[k].Y, xzyLR1[k].Y = xzyLR1[k].Y, xzyLR0[k].Y
				}
				k++
			}
		}
	}

	if x12 == 0 { // no intersection
		return 0, la.NaN3()
	}
	xzyy := robust.Intersect(xzyLR0[0], xzyLR0[1], xzyLR1[0], xzyLR1[1])
	return x12, la.Vec3{xzyy.X, xzyy.Z, xzyy.Y}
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
		if la.IsFinite(v12.X) {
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
	// p1q2 is sorted by edge, and the edges come in order: the C++'s
	// lower_bound for each is i, which only moves forward
	i := 0
	for edge := range int32(len(a.Halfedge)) {
		start := a.Halfedge.Start(edge)
		end := a.Halfedge.End(edge)
		if start >= end {
			continue
		}
		// is the edge broken?
		for i < len(p1q2) && p1q2[i][index] < edge {
			i++
		}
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

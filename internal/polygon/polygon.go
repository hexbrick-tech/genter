package polygon

import (
	"math"
	"slices"

	"github.com/hexbrick-tech/genter/internal/la"
	"github.com/hexbrick-tech/genter/internal/robust"
)

// Ported from manifold/src/polygon.cpp

var kBest = math.Inf(-1)

func determinant2x2(a, b la.Vec2) float64 {
	return float64(a.X*b.Y) - float64(a.Y*b.X)
}

func normalize2(v la.Vec2) la.Vec2 {
	l := la.Length2D(v)
	return la.Vec2{v.X / l, v.Y / l}
}

func safeNormalize2(v la.Vec2) la.Vec2 {
	n := normalize2(v)
	if la.IsFinite(n.X) {
		return n
	}
	return la.Vec2{}
}

// isConvex reports whether every contour is convex: no reflex vertex.
// Exactly colinear and zero-length edges count as reflex. Overlaps are not
// checked.
func isConvex(polys PolygonsIdx, epsilon float64) bool {
	for _, poly := range polys {
		firstEdge := poly[0].Pos.Sub(poly[len(poly)-1].Pos)
		// A zero-length edge normalizes to NaN, which does not trip this
		// test, but the same edge is then tested unnormalized and trips
		// det == 0.
		lastEdge := normalize2(firstEdge)
		for v := range poly {
			edge := firstEdge
			if v+1 < len(poly) {
				edge = poly[v+1].Pos.Sub(poly[v].Pos)
			}
			det := determinant2x2(lastEdge, edge)
			if det <= 0 || (math.Abs(det) < epsilon && la.Dot2(lastEdge, edge) < 0) {
				return false
			}
			lastEdge = normalize2(edge)
		}
	}
	return true
}

// triangulateConvex triangulates convex polygons by alternating sides
// rather than as a fan, which would make high-degree vertices.
func triangulateConvex(polys PolygonsIdx) HalfedgeTriangulation {
	numTri := 0
	for _, poly := range polys {
		numTri += len(poly) - 2
	}
	result := newHalfedgeTriangulation()
	result.AddContours(polys)
	result.ReserveTriangles(numTri)
	for _, poly := range polys {
		i := 0
		k := len(poly) - 1
		right := true
		for i+1 < k {
			j := k - 1
			if right {
				j = i + 1
			}
			result.AddTriangle(poly[i].Idx, poly[j].Idx, poly[k].Idx)
			if right {
				i = j
			} else {
				k = j
			}
			right = !right
		}
	}
	return result
}

// vert is a vertex in the circular lists of polygons still to be
// triangulated. Verts are referred to by index into earClip.polygon.
type vert struct {
	meshIdx       int32
	cost          float64
	ear           int32 // position in the ears queue, or -1
	seq           uint64
	pos, rightDir la.Vec2
	left, right   int32
}

// earClip is the ear-clipping triangulator, after David Eberly's (Geometric
// Tools), adjusted for epsilon-valid polygons and with a fallback that keeps
// the triangulation manifold even for overlapping polygons. The sharpest
// ears are clipped first, and ear convexity within epsilon is settled by an
// exhaustive search. A 2D tree over the verts brings it from O(n^2) down.
type earClip struct {
	// all the verts; not used much for traversal
	polygon []vert
	// one right-most start per negative-area contour, in order of
	// decreasing x (the C++ multiset<VertItr, MaxX>)
	holes []int32
	// one start per positive-area contour
	outers []int32
	// one start per simple polygon
	simples []int32
	// bounding box per hole, by start
	hole2BBox map[int32]Rect
	// valid ears by cost (the C++ multiset<VertItr, MinCost>)
	ears earQueue
	// the output, as halfedges
	result HalfedgeTriangulation
	// the box of all the polygons
	bBox Rect
	// the working epsilon: the larger of float error and the input
	epsilon float64

	queryBuf []int32
}

type idxCollider struct {
	points []PolyVert
	itr    []int32
}

func newEarClip(polys PolygonsIdx, epsilon float64) *earClip {
	e := &earClip{epsilon: epsilon, hole2BBox: map[int32]Rect{}, bBox: EmptyRect(), result: newHalfedgeTriangulation()}
	e.ears.e = e
	numVert := 0
	for _, poly := range polys {
		numVert += len(poly)
	}
	e.polygon = make([]vert, 0, numVert+2*len(polys))

	starts := e.initialize(polys)

	for v := range int32(len(e.polygon)) {
		e.clipIfDegenerate(v)
	}

	for _, first := range starts {
		e.findStart(first)
	}
	return e
}

func (e *earClip) triangulate() HalfedgeTriangulation {
	for _, start := range e.holes {
		e.cutKeyhole(start)
	}
	for i := 0; i < len(e.simples); i++ {
		e.triangulatePoly(e.simples[i])
	}
	return e.result
}

// isShort: shorter than half of epsilon, to be conservative so that it
// doesn't cause CW triangles that exceed epsilon due to rounding error.
func (e *earClip) isShort(v int32, epsilon float64) bool {
	p := e.polygon
	edge := p[p[v].right].pos.Sub(p[v].pos)
	return float64(la.Dot2(edge, edge)*4) < float64(epsilon*epsilon)
}

// insideEdge reports whether v is on the inside of the edge from tail to
// tail.right, walking the edges if necessary until the answer is clear
// (beyond epsilon). With toLeft, v walks its edges to the left; choose it so
// that both walk the same general way (tail always walks right).
func (e *earClip) insideEdge(v, tail int32, epsilon float64, toLeft bool) bool {
	p := e.polygon
	p2 := float64(epsilon * epsilon)
	nextL := p[p[v].left].right
	nextR := p[tail].right
	center := tail
	last := center
	stop := p[v].left
	if toLeft {
		stop = p[v].right
	}

	for nextL != nextR && tail != nextR && nextL != stop {
		edgeL := p[nextL].pos.Sub(p[center].pos)
		l2 := la.Dot2(edgeL, edgeL)
		if l2 <= p2 {
			if toLeft {
				nextL = p[nextL].left
			} else {
				nextL = p[nextL].right
			}
			continue
		}

		edgeR := p[nextR].pos.Sub(p[center].pos)
		r2 := la.Dot2(edgeR, edgeR)
		if r2 <= p2 {
			nextR = p[nextR].right
			continue
		}

		vecLR := p[nextR].pos.Sub(p[nextL].pos)
		lr2 := la.Dot2(vecLR, vecLR)
		if lr2 <= p2 {
			last = center
			center = nextL
			if toLeft {
				nextL = p[nextL].left
			} else {
				nextL = p[nextL].right
			}
			if nextL == nextR {
				break
			}
			nextR = p[nextR].right
			continue
		}

		convexity := robust.CCW(p[nextL].pos, p[center].pos, p[nextR].pos, epsilon)
		if center != last {
			convexity += robust.CCW(p[last].pos, p[center].pos, p[nextL].pos, epsilon) +
				robust.CCW(p[nextR].pos, p[center].pos, p[last].pos, epsilon)
		}
		if convexity != 0 {
			return convexity > 0
		}

		if l2 < r2 {
			center = nextL
			if toLeft {
				nextL = p[nextL].left
			} else {
				nextL = p[nextL].right
			}
		} else {
			center = nextR
			nextR = p[nextR].right
		}
		last = center
	}
	// the whole polygon is degenerate: call it convex
	return true
}

// isConvexVert is true for convex or colinear ears.
func (e *earClip) isConvexVert(v int32, epsilon float64) bool {
	p := e.polygon
	return robust.CCW(p[p[v].left].pos, p[v].pos, p[p[v].right].pos, epsilon) >= 0
}

// isReflex differs subtly from !isConvexVert: that is true for colinear
// unfolded verts, while this checks until it is certain.
func (e *earClip) isReflex(v int32, epsilon float64) bool {
	l := e.polygon[v].left
	return !e.insideEdge(l, e.polygon[l].right, epsilon, true)
}

// interpY2X returns the x on the edge from v at start.y, or NaN if the edge
// does not cross that y from below to above, right of start, all within
// epsilon. A nonzero onTop restricts which end may end inside the epsilon
// band.
func (e *earClip) interpY2X(v int32, start la.Vec2, onTop int, epsilon float64) float64 {
	p := e.polygon
	pos := p[v].pos
	rpos := p[p[v].right].pos
	switch {
	case math.Abs(pos.Y-start.Y) <= epsilon:
		if rpos.Y <= start.Y+epsilon || onTop == 1 {
			return math.NaN()
		}
		return pos.X
	case pos.Y < start.Y-epsilon:
		if rpos.Y > start.Y+epsilon {
			return pos.X + float64(float64((start.Y-pos.Y)*(rpos.X-pos.X))/(rpos.Y-pos.Y))
		} else if rpos.Y < start.Y-epsilon || onTop == -1 {
			return math.NaN()
		}
		return rpos.X
	}
	return math.NaN()
}

// signedDist is the cost of v relative to one closed side of the ear at
// this, along unit. Touching points are valid as long as their edge goes
// outside.
func (e *earClip) signedDist(this, v int32, unit la.Vec2, epsilon float64) float64 {
	p := e.polygon
	pos := p[this].pos
	d := determinant2x2(unit, p[v].pos.Sub(pos))
	if math.Abs(d) < epsilon {
		dR := determinant2x2(unit, p[p[v].right].pos.Sub(pos))
		if math.Abs(dR) > epsilon {
			return dR
		}
		dL := determinant2x2(unit, p[p[v].left].pos.Sub(pos))
		if math.Abs(dL) > epsilon {
			return dL
		}
	}
	return d
}

// costOf is the cost of v within the ear at this; openSide is the unit
// vector from right to left.
func (e *earClip) costOf(this, v int32, openSide la.Vec2, epsilon float64) float64 {
	p := e.polygon
	cost := la.StdMin(e.signedDist(this, v, p[this].rightDir, epsilon),
		e.signedDist(this, v, p[p[this].left].rightDir, epsilon))
	openCost := determinant2x2(openSide, p[v].pos.Sub(p[p[this].right].pos))
	return la.StdMin(cost, openCost)
}

// delaunayCost prioritizes verts outside the ear by the Delaunay condition,
// for cleaner triangulations; it always stays below -epsilon.
func delaunayCost(diff la.Vec2, scale, epsilon float64) float64 {
	return -epsilon - float64(scale*la.Dot2(diff, diff))
}

// earCost checks the ear at v against every vert near it. A cost is roughly
// a distance: 0 is on the edge of invalid, > epsilon is invalid, and
// < -epsilon is valid. The first totalCost favors sharper angles; anything
// below -1 - epsilon satisfies the Delaunay condition.
func (e *earClip) earCost(v int32, epsilon float64, collider *idxCollider) float64 {
	p := e.polygon
	lpos := p[p[v].left].pos
	rpos := p[p[v].right].pos
	openSide := lpos.Sub(rpos)
	center := lpos.Add(rpos).Scale(0.5)
	scale := 4 / la.Dot2(openSide, openSide)
	radius := float64(la.Length2D(openSide) / 2)
	openSide = normalize2(openSide)

	totalCost := la.Dot2(p[p[v].left].rightDir, p[v].rightDir) - 1 - epsilon
	if robust.CCW(p[v].pos, lpos, rpos, epsilon) == 0 {
		// clip folded ears first
		return totalCost
	}

	earBox := NewRect(la.Vec2{center.X - radius, center.Y - radius},
		la.Vec2{center.X + radius, center.Y + radius})
	earBox.Union(p[v].pos)
	earBox.Min = la.Vec2{earBox.Min.X - epsilon, earBox.Min.Y - epsilon}
	earBox.Max = la.Vec2{earBox.Max.X + epsilon, earBox.Max.Y + epsilon}

	meshIdx := p[v].meshIdx
	lid := p[p[v].left].meshIdx
	rid := p[p[v].right].meshIdx
	e.queryBuf = QueryTwoDTree(collider.points, earBox, e.queryBuf[:0])
	for _, q := range e.queryBuf {
		test := collider.itr[collider.points[q].Idx]
		tm := p[test].meshIdx
		if !e.clipped(test) && tm != meshIdx && tm != lid && tm != rid { // skip duplicated verts
			cost := e.costOf(v, test, openSide, epsilon)
			if cost < -epsilon {
				cost = delaunayCost(p[test].pos.Sub(center), scale, epsilon)
			}
			if cost > totalCost {
				totalCost = cost
			}
		}
	}
	return totalCost
}

// link is, with joinPolygons, the only thing that changes the circular
// lists.
func (e *earClip) link(left, right int32) {
	p := e.polygon
	p[left].right = right
	p[right].left = left
	p[left].rightDir = safeNormalize2(p[right].pos.Sub(p[left].pos))
}

// clipped: a clipped ear's neighbors are linked to each other, but it is
// still linked to them.
func (e *earClip) clipped(v int32) bool { return e.polygon[e.polygon[v].right].left != v }

// loop calls f on each unclipped vert of the polygon at first and returns
// an unclipped vert, or -1 if the polygon is gone.
func (e *earClip) loop(first int32, f func(int32)) int32 {
	p := e.polygon
	v := first
	for {
		if e.clipped(v) {
			// move first to an unclipped vert so that we come back to it
			// rather than loop forever
			first = p[p[v].right].left
			if !e.clipped(first) {
				v = first
				if p[v].right == p[v].left {
					return -1
				}
				f(v)
			}
		} else {
			if p[v].right == p[v].left {
				return -1
			}
			f(v)
		}
		v = p[v].right
		if v == first {
			break
		}
	}
	return v
}

// clipEar unlinks ear and outputs its triangle.
func (e *earClip) clipEar(ear int32) {
	p := e.polygon
	l, r := p[ear].left, p[ear].right
	e.link(l, r)
	if p[l].meshIdx != p[ear].meshIdx && p[ear].meshIdx != p[r].meshIdx && p[r].meshIdx != p[l].meshIdx {
		// Filter out topological degenerates, which bad triangulations of
		// polygons with holes can form by duplicating verts.
		e.result.AddTriangle(p[l].meshIdx, p[ear].meshIdx, p[r].meshIdx)
	}
}

// clipIfDegenerate clips an ear that would make a degenerate triangle
// early, so it does not confuse keyholing; recursively, since clipping can
// make the neighbors degenerate.
func (e *earClip) clipIfDegenerate(ear int32) {
	if e.clipped(ear) {
		return
	}
	p := e.polygon
	if p[ear].left == p[ear].right {
		return
	}
	lpos, pos, rpos := p[p[ear].left].pos, p[ear].pos, p[p[ear].right].pos
	if e.isShort(ear, e.epsilon) ||
		(robust.CCW(lpos, pos, rpos, e.epsilon) == 0 && la.Dot2(lpos.Sub(pos), rpos.Sub(pos)) > 0) {
		e.clipEar(ear)
		e.clipIfDegenerate(e.polygon[ear].left)
		e.clipIfDegenerate(e.polygon[ear].right)
	}
}

// initialize builds the circular lists.
func (e *earClip) initialize(polys PolygonsIdx) []int32 {
	starts := make([]int32, 0, len(polys))
	for _, poly := range polys {
		e.polygon = append(e.polygon, vert{meshIdx: poly[0].Idx, ear: -1, pos: poly[0].Pos})
		first := int32(len(e.polygon) - 1)
		e.bBox.Union(e.polygon[first].pos)
		last := first
		// not the real right-most start, just a vert to name the polygon by
		starts = append(starts, first)

		for _, pv := range poly[1:] {
			e.bBox.Union(pv.Pos)
			e.polygon = append(e.polygon, vert{meshIdx: pv.Idx, ear: -1, pos: pv.Pos})
			next := int32(len(e.polygon) - 1)
			e.link(last, next)
			last = next
		}
		e.link(last, first)
	}

	if e.epsilon < 0 {
		e.epsilon = float64(e.bBox.Scale() * la.Precision)
	}

	e.result.AddContours(polys)
	// slightly more than enough: each hole can add two triangles
	e.result.ReserveTriangles(len(e.polygon) + 2*len(starts))
	return starts
}

// findStart finds the real right-most start after degenerate removal, and
// the polygon's box. Only holes need it; for the others, it is arbitrary.
func (e *earClip) findStart(first int32) {
	origin := e.polygon[first].pos

	start := first
	maxX := math.Inf(-1)
	bBox := EmptyRect()
	// Kahan summation
	area := 0.0
	areaCompensation := 0.0

	addPoint := func(v int32) {
		p := e.polygon
		bBox.Union(p[v].pos)
		area1 := determinant2x2(p[v].pos.Sub(origin), p[p[v].right].pos.Sub(origin))
		t1 := area + area1
		areaCompensation += (area - t1) + area1
		area = t1

		if p[v].pos.X > maxX && e.isReflex(v, e.epsilon) {
			maxX = p[v].pos.X
			start = v
		}
	}

	if e.loop(first, addPoint) == -1 {
		// no polygon left: every ear was degenerate and is clipped
		return
	}

	area += areaCompensation
	size := bBox.Size()
	minArea := float64(e.epsilon * la.StdMax(size.X, size.Y))

	if la.IsFinite(maxX) && area < -minArea {
		// insert after any with the same x, as multiset::insert does
		i := len(e.holes)
		for i > 0 && e.polygon[start].pos.X > e.polygon[e.holes[i-1]].pos.X {
			i--
		}
		e.holes = slices.Insert(e.holes, i, start)
		if _, ok := e.hole2BBox[start]; !ok {
			e.hole2BBox[start] = bBox
		}
	} else {
		e.simples = append(e.simples, start)
		if area > minArea {
			e.outers = append(e.outers, start)
		}
	}
}

// cutKeyhole attaches a hole to an outer polygon before ear clipping.
// Rather than rely on sorting, which epsilon can make wrong, it checks the
// polygon edges both ahead and behind for every valid option.
func (e *earClip) cutKeyhole(start int32) {
	bBox := e.hole2BBox[start]
	spos := e.polygon[start].pos
	onTop := 0
	if spos.Y >= bBox.Max.Y-e.epsilon {
		onTop = 1
	} else if spos.Y <= bBox.Min.Y+e.epsilon {
		onTop = -1
	}
	connector := int32(-1)

	checkEdge := func(edge int32) {
		p := e.polygon
		x := e.interpY2X(edge, spos, onTop, e.epsilon)
		if !la.IsFinite(x) || !e.insideEdge(start, edge, e.epsilon, true) {
			return
		}
		if connector == -1 ||
			robust.CCW(la.Vec2{x, spos.Y}, p[connector].pos, p[p[connector].right].pos, e.epsilon) == 1 {
			connector = edge
			return
		}
		var better bool
		if p[connector].pos.Y < p[edge].pos.Y {
			better = e.insideEdge(edge, connector, e.epsilon, false)
		} else {
			better = !e.insideEdge(connector, edge, e.epsilon, false)
		}
		if better {
			connector = edge
		}
	}

	for _, first := range e.outers {
		e.loop(first, checkEdge)
	}

	if connector == -1 {
		// the hole found no outer contour
		e.simples = append(e.simples, start)
		return
	}

	connector = e.findCloserBridge(start, connector)
	e.joinPolygons(start, connector)
}

// findCloserBridge turns the first guess for the keyhole into the final
// one: the reflex verts inside the triangle of the best connection and the
// horizontal line.
func (e *earClip) findCloserBridge(start, edge int32) int32 {
	p := e.polygon
	spos := p[start].pos
	epos := p[edge].pos
	er := p[edge].right
	var connector int32
	switch {
	case epos.X < spos.X:
		connector = er
	case p[er].pos.X < spos.X:
		connector = edge
	case p[er].pos.Y-spos.Y > spos.Y-epos.Y:
		connector = edge
	default:
		connector = er
	}
	if math.Abs(p[connector].pos.Y-spos.Y) <= e.epsilon {
		return connector
	}
	above := -1.0
	if p[connector].pos.Y > spos.Y {
		above = 1
	}

	checkVert := func(v int32) {
		p := e.polygon
		cpos := p[connector].pos
		vpos := p[v].pos
		inside := above * float64(robust.CCW(spos, vpos, cpos, e.epsilon))
		if vpos.X > spos.X-e.epsilon &&
			float64(vpos.Y*above) > float64(spos.Y*above)-e.epsilon &&
			(inside > 0 || (inside == 0 && vpos.X < cpos.X && float64(vpos.Y*above) < float64(cpos.Y*above))) &&
			e.insideEdge(v, edge, e.epsilon, true) && e.isReflex(v, e.epsilon) {
			connector = v
		}
	}

	for _, first := range e.outers {
		e.loop(first, checkVert)
	}
	return connector
}

// joinPolygons makes a keyhole between the start of a hole and the
// connector on an outer polygon, by duplicating both verts and relinking.
// Degenerate ears this makes are clipped, so as not to confuse later
// keyholing.
func (e *earClip) joinPolygons(start, connector int32) {
	e.polygon = append(e.polygon, e.polygon[start])
	newStart := int32(len(e.polygon) - 1)
	e.polygon = append(e.polygon, e.polygon[connector])
	newConnector := int32(len(e.polygon) - 1)

	p := e.polygon
	p[p[start].right].left = newStart
	p[p[connector].left].right = newConnector
	e.link(start, connector)
	e.link(newConnector, newStart)

	e.clipIfDegenerate(start)
	e.clipIfDegenerate(newStart)
	e.clipIfDegenerate(connector)
	e.clipIfDegenerate(newConnector)
}

// processEar recomputes the cost of the ear at v and requeues it.
func (e *earClip) processEar(v int32, collider *idxCollider) {
	if e.polygon[v].ear >= 0 {
		e.ears.remove(e.polygon[v].ear)
	}
	switch {
	case e.isShort(v, e.epsilon):
		e.polygon[v].cost = kBest
		e.ears.push(v)
	case e.isConvexVert(v, 2*e.epsilon):
		e.polygon[v].cost = e.earCost(v, e.epsilon, collider)
		e.ears.push(v)
	default:
		e.polygon[v].cost = 1 // unused; marks reflex verts
	}
}

// vertCollider indexes the verts of the polygon at start for earCost.
func (e *earClip) vertCollider(start int32) idxCollider {
	c := idxCollider{points: make([]PolyVert, 0, len(e.polygon)), itr: make([]int32, 0, len(e.polygon))}
	e.loop(start, func(v int32) {
		c.points = append(c.points, PolyVert{e.polygon[v].pos, int32(len(c.itr))})
		c.itr = append(c.itr, v)
	})
	BuildTwoDTree(c.points)
	return c
}

// triangulatePoly is the ear-clipping loop, once per simple polygon, with
// the holes already keyholed in.
func (e *earClip) triangulatePoly(start int32) {
	collider := e.vertCollider(start)
	if len(collider.itr) == 0 {
		return
	}

	// a simple polygon makes two fewer triangles than it has verts
	numTri := -2
	e.ears.clear()

	v := e.loop(start, func(v int32) {
		e.processEar(v, &collider)
		numTri++
	})
	if v == -1 {
		return
	}

	for numTri > 0 {
		if len(e.ears.heap) > 0 {
			v = e.ears.heap[0]
			// the cost should be negative, generally < -epsilon
			e.ears.remove(0)
		}
		// else no ear found (a geometrically invalid polygon): use the
		// backup vert, to stay manifold

		e.clipEar(v)
		numTri--

		e.processEar(e.polygon[v].left, &collider)
		e.processEar(e.polygon[v].right, &collider)
		v = e.polygon[v].right
	}
}

// earQueue is the C++ std::multiset<VertItr, MinCost>: ordered by cost,
// and among equal costs by insertion. It is a binary heap keyed by (cost,
// insertion sequence), with each vert's position kept in vert.ear.
type earQueue struct {
	e    *earClip
	heap []int32
	seq  uint64
}

func (q *earQueue) less(a, b int32) bool {
	va, vb := &q.e.polygon[a], &q.e.polygon[b]
	if va.cost < vb.cost {
		return true
	}
	if vb.cost < va.cost {
		return false
	}
	return va.seq < vb.seq
}

func (q *earQueue) clear() {
	for _, v := range q.heap {
		q.e.polygon[v].ear = -1
	}
	q.heap = q.heap[:0]
}

func (q *earQueue) swap(i, j int) {
	h := q.heap
	h[i], h[j] = h[j], h[i]
	q.e.polygon[h[i]].ear = int32(i)
	q.e.polygon[h[j]].ear = int32(j)
}

func (q *earQueue) up(i int) {
	for i > 0 {
		parent := (i - 1) / 2
		if !q.less(q.heap[i], q.heap[parent]) {
			break
		}
		q.swap(i, parent)
		i = parent
	}
}

func (q *earQueue) down(i int) {
	n := len(q.heap)
	for {
		l := 2*i + 1
		if l >= n {
			return
		}
		m := l
		if r := l + 1; r < n && q.less(q.heap[r], q.heap[l]) {
			m = r
		}
		if !q.less(q.heap[m], q.heap[i]) {
			return
		}
		q.swap(i, m)
		i = m
	}
}

func (q *earQueue) push(v int32) {
	q.seq++
	q.e.polygon[v].seq = q.seq
	q.heap = append(q.heap, v)
	i := len(q.heap) - 1
	q.e.polygon[v].ear = int32(i)
	q.up(i)
}

func (q *earQueue) remove(pos int32) {
	i := int(pos)
	v := q.heap[i]
	last := len(q.heap) - 1
	if i != last {
		q.swap(i, last)
	}
	q.heap = q.heap[:last]
	q.e.polygon[v].ear = -1
	if i < last {
		q.down(i)
		q.up(i)
	}
}

// TriangulateIdxHalfedges triangulates epsilon-valid polygons, wound CCW.
// For input that is not epsilon-valid, the triangles may overlap, but the
// result is still manifold and matches the input edge directions. epsilon
// < 0 derives it from the polygons' size. With allowConvex, convex input
// takes a fast path that gives lower-quality triangles.
func TriangulateIdxHalfedges(polys PolygonsIdx, epsilon float64, allowConvex bool) HalfedgeTriangulation {
	// contours with fewer than 3 verts have no area
	for _, poly := range polys {
		if len(poly) < 3 {
			filtered := make(PolygonsIdx, 0, len(polys))
			for _, p := range polys {
				if len(p) >= 3 {
					filtered = append(filtered, p)
				}
			}
			return TriangulateIdxHalfedges(filtered, epsilon, allowConvex)
		}
	}

	var result HalfedgeTriangulation
	updatedEpsilon := epsilon
	if allowConvex && isConvex(polys, epsilon) {
		result = triangulateConvex(polys)
	} else {
		ec := newEarClip(polys, epsilon)
		result = ec.triangulate()
		updatedEpsilon = ec.epsilon
	}
	result.Epsilon = updatedEpsilon
	result.Finalize()
	return result
}

// TriangulateIdx is TriangulateIdxHalfedges as triangles of PolyVert.Idx.
func TriangulateIdx(polys PolygonsIdx, epsilon float64, allowConvex bool) []la.IVec3 {
	r := TriangulateIdxHalfedges(polys, epsilon, allowConvex)
	return r.Triangles()
}

// Triangulate triangulates polygons given as points; the triangles index
// the points in order, across all the polygons.
func Triangulate(polygons [][]la.Vec2, epsilon float64, allowConvex bool) []la.IVec3 {
	idx := int32(0)
	polys := make(PolygonsIdx, 0, len(polygons))
	for _, poly := range polygons {
		s := make(SimplePolygonIdx, 0, len(poly))
		for _, p := range poly {
			s = append(s, PolyVert{p, idx})
			idx++
		}
		polys = append(polys, s)
	}
	return TriangulateIdx(polys, epsilon, allowConvex)
}

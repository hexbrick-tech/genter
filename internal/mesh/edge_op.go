package mesh

import (
	"github.com/hexbrick-tech/genter/internal/la"
	"github.com/hexbrick-tech/genter/internal/robust"
)

// Ported from manifold/src/edge_op.cpp, the sequential (MANIFOLD_PAR=-1)
// behaviour: edges are tested first, then acted on in ascending order.

func triOf(edge int32) [3]int32 {
	e1 := NextHalfedge(edge)
	return [3]int32{edge, e1, NextHalfedge(e1)}
}

func is01Longest(v0, v1, v2 la.Vec2) bool {
	e0 := v1.Sub(v0)
	e1 := v2.Sub(v1)
	e2 := v0.Sub(v2)
	l0 := la.Dot2(e0, e0)
	l1 := la.Dot2(e1, e1)
	l2 := la.Dot2(e2, e2)
	return l0 > l1 && l0 > l2
}

// CleanupTopology duplicates just enough vertices to turn an even manifold
// into a 2-manifold: it splits pinched vertices and edges shared by more
// than two triangles.
func (m *Impl) CleanupTopology() {
	if len(m.Halfedge) == 0 {
		return
	}
	// A very bad triangulation can make pinched verts, which must be split
	// before edges are collapsed.
	m.SplitPinchedVerts()
	m.DedupeEdges()
}

// SimplifyTopology collapses short and colinear edges and swaps the long
// edges of degenerate triangles, leaving vertices below firstNewVert in
// place. It only marks what it removes: NaN positions and -1 halfedges.
func (m *Impl) SimplifyTopology(firstNewVert int32) {
	if len(m.Halfedge) == 0 {
		return
	}
	m.CleanupTopology()
	m.CollapseShortEdges(firstNewVert)
	m.CollapseColinearEdges(firstNewVert)
	m.SwapDegenerates(firstNewVert)
	// merged verts have new normals
	m.CalculateVertNormals()
}

// RemoveDegenerates is SimplifyTopology without the colinear collapse.
func (m *Impl) RemoveDegenerates(firstNewVert int32) {
	if len(m.Halfedge) == 0 {
		return
	}
	m.CleanupTopology()
	m.CollapseShortEdges(firstNewVert)
	m.SwapDegenerates(firstNewVert)
	m.CalculateVertNormals()
}

// CollapseShortEdges collapses the edges shorter than epsilon (tolerance,
// for an edge from a new vertex to an old one).
func (m *Impl) CollapseShortEdges(firstNewVert int32) {
	nbEdges := int32(len(m.Halfedge))
	scratch := make([]int32, 0, 10)
	// Short edges skip several checks, so they could stack errors; limit
	// them to epsilon, unless only new verts are being collapsed.
	tol := m.Epsilon
	if firstNewVert != 0 {
		tol = m.Tolerance
	}
	var flagged []int32
	for edge := range nbEdges {
		if m.isShortEdge(edge, firstNewVert, tol) {
			flagged = append(flagged, edge)
		}
	}
	for _, edge := range flagged {
		m.CollapseEdge(edge, &scratch, tol, firstNewVert)
		scratch = scratch[:0]
	}
}

func (m *Impl) isShortEdge(edge, firstNewVert int32, tol float64) bool {
	he := m.Halfedge
	if he.Pair(edge) < 0 {
		return false
	}
	start := he.Start(edge)
	end := he.End(edge)
	if start < firstNewVert && end < firstNewVert {
		return false
	}
	delta := m.VertPos[end].Sub(m.VertPos[start])
	lenSq := la.Dot(delta, delta)
	// Only collapse up to tolerance from a new vert to an old one: old verts
	// may only move by epsilon.
	maxLen := float64(m.Epsilon * m.Epsilon)
	if end < firstNewVert {
		maxLen = float64(tol * tol)
	}
	return lenSq < maxLen
}

// CollapseColinearEdges collapses, repeatedly, the edges from a new vertex
// that is surrounded by only two original faces.
func (m *Impl) CollapseColinearEdges(firstNewVert int32) {
	nbEdges := int32(len(m.Halfedge))
	scratch := make([]int32, 0, 10)
	var flagged []int32
	for {
		numFlagged := 0
		flagged = flagged[:0]
		for edge := range nbEdges {
			if m.isColinearEdge(edge, firstNewVert) {
				flagged = append(flagged, edge)
			}
		}
		for _, edge := range flagged {
			if m.CollapseEdge(edge, &scratch, -1, 0) {
				numFlagged++
			}
			scratch = scratch[:0]
		}
		if numFlagged == 0 {
			break
		}
	}
}

func (m *Impl) isColinearEdge(edge, firstNewVert int32) bool {
	he := m.Halfedge
	triRef := m.MeshRelation.TriRef
	pair := he.Pair(edge)
	if pair < 0 || he.Start(edge) < firstNewVert {
		return false
	}
	// redundant: the startVert is surrounded by only two original triangles
	ref0 := triRef[edge/3]
	current := NextHalfedge(pair)
	ref1 := triRef[current/3]
	ref1Updated := !ref0.SameFace(ref1)
	for current != edge {
		current = NextHalfedge(he.Pair(current))
		ref := triRef[current/3]
		if !ref.SameFace(ref0) && !ref.SameFace(ref1) {
			if !ref1Updated {
				ref1 = ref
				ref1Updated = true
			} else {
				return false
			}
		}
	}
	return true
}

// SwapDegenerates swaps the long edge of each degenerate triangle.
func (m *Impl) SwapDegenerates(firstNewVert int32) {
	nbEdges := int32(len(m.Halfedge))
	scratch := make([]int32, 0, 10)
	var flagged []int32
	for edge := range nbEdges {
		if m.isSwappableEdge(edge, firstNewVert) {
			flagged = append(flagged, edge)
		}
	}
	var stack []int32
	visited := make([]int32, len(m.Halfedge))
	for i := range visited {
		visited[i] = -1
	}
	tag := int32(0)
	for _, edge := range flagged {
		tag++
		m.RecursiveEdgeSwap(edge, &tag, visited, &stack, &scratch)
		for len(stack) > 0 {
			last := stack[len(stack)-1]
			stack = stack[:len(stack)-1]
			m.RecursiveEdgeSwap(last, &tag, visited, &stack, &scratch)
		}
	}
}

func (m *Impl) isSwappableEdge(edge, firstNewVert int32) bool {
	he := m.Halfedge
	pair := he.Pair(edge)
	if pair < 0 {
		return false
	}
	triEdge := triOf(edge)
	pairTriEdge := triOf(pair)
	if he.Start(triEdge[0]) < firstNewVert && he.Start(triEdge[1]) < firstNewVert &&
		he.Start(triEdge[2]) < firstNewVert && he.Start(pairTriEdge[2]) < firstNewVert {
		return false
	}
	projection := robust.GetAxisAlignedProjection(m.FaceNormal[edge/3])
	var v [3]la.Vec2
	for i := range 3 {
		v[i] = projection.MulVec3(m.VertPos[he.Start(triEdge[i])])
	}
	if robust.CCW(v[0], v[1], v[2], m.Tolerance) > 0 || !is01Longest(v[0], v[1], v[2]) {
		return false
	}
	// switch to the neighbour's projection
	projection = robust.GetAxisAlignedProjection(m.FaceNormal[pair/3])
	for i := range 3 {
		v[i] = projection.MulVec3(m.VertPos[he.Start(pairTriEdge[i])])
	}
	return robust.CCW(v[0], v[1], v[2], m.Tolerance) > 0 || is01Longest(v[0], v[1], v[2])
}

func (m *Impl) pushVert(from int32) int32 {
	newVert := int32(len(m.VertPos))
	m.VertPos = append(m.VertPos, m.VertPos[from])
	if len(m.VertNormal) > 0 {
		m.VertNormal = append(m.VertNormal, m.VertNormal[from])
	}
	return newVert
}

func (m *Impl) pushHalfedge(start, pair, prop int32) {
	m.Halfedge = append(m.Halfedge, Halfedge{Start: start, Pair: pair, Prop: prop})
}

func (m *Impl) pushFaceOf(oldFace int32) {
	if len(m.MeshRelation.TriRef) > 0 {
		m.MeshRelation.TriRef = append(m.MeshRelation.TriRef, m.MeshRelation.TriRef[oldFace])
	}
	if len(m.FaceNormal) > 0 {
		m.FaceNormal = append(m.FaceNormal, m.FaceNormal[oldFace])
	}
}

// setVertAround points every halfedge around the start of edge, and the
// pair ending there, at vert.
func (m *Impl) setVertAround(edge, vert int32) {
	current := edge
	for {
		current = NextHalfedge(m.Halfedge.Pair(current))
		m.Halfedge[current].Start = vert
		m.Halfedge.SetEnd(m.Halfedge.Pair(current), vert)
		if current == edge {
			break
		}
	}
}

// DedupeEdge separates the given edge, shared by more than two triangles,
// by duplicating its endVert; and startVert too, if that becomes pinched.
func (m *Impl) DedupeEdge(edge int32) {
	// orbit endVert
	nextEdge := NextHalfedge(edge)
	startVert := m.Halfedge.Start(edge)
	endVert := m.Halfedge.Start(nextEdge)
	endProp := m.Halfedge.Prop(nextEdge)
	current := m.Halfedge.Pair(nextEdge)
	for current != edge {
		vert := m.Halfedge.Start(current)
		if vert == startVert {
			// a single topological unit needs 2 faces added to be split
			newVert := m.pushVert(endVert)
			current = m.Halfedge.Pair(NextHalfedge(current))
			opposite := m.Halfedge.Pair(nextEdge)

			m.UpdateVert(newVert, current, opposite)

			newHalfedge := int32(len(m.Halfedge))
			oldFace := current / 3
			outsideVert := m.Halfedge.Start(current)
			m.pushHalfedge(endVert, -1, endProp)
			m.pushHalfedge(newVert, -1, endProp)
			m.pushHalfedge(outsideVert, -1, m.Halfedge.Prop(current))
			m.PairUp(newHalfedge+2, m.Halfedge.Pair(current))
			m.PairUp(newHalfedge+1, current)
			m.pushFaceOf(oldFace)

			newHalfedge += 3
			oldFace = opposite / 3
			outsideVert = m.Halfedge.Start(opposite)
			m.pushHalfedge(newVert, -1, endProp) // fix prop
			m.pushHalfedge(endVert, -1, endProp)
			m.pushHalfedge(outsideVert, -1, m.Halfedge.Prop(opposite))
			m.PairUp(newHalfedge+2, m.Halfedge.Pair(opposite))
			m.PairUp(newHalfedge+1, opposite)
			m.PairUp(newHalfedge, newHalfedge-3)
			m.pushFaceOf(oldFace)
			break
		}
		current = m.Halfedge.Pair(NextHalfedge(current))
	}

	if current == edge {
		// a separate topological unit needs no new faces to be split
		newVert := m.pushVert(endVert)
		m.setVertAround(NextHalfedge(current), newVert)
	}

	// orbit startVert
	pair := m.Halfedge.Pair(edge)
	current = m.Halfedge.Pair(NextHalfedge(pair))
	for current != pair {
		if m.Halfedge.Start(current) == endVert {
			break // connected: not a pinched vert
		}
		current = m.Halfedge.Pair(NextHalfedge(current))
	}

	if current == pair {
		// split the pinched vert the previous split made
		newVert := m.pushVert(endVert)
		m.setVertAround(NextHalfedge(current), newVert)
	}
}

// PairUp makes edge0 and edge1 each other's pair.
func (m *Impl) PairUp(edge0, edge1 int32) {
	m.Halfedge[edge0].Pair = edge1
	m.Halfedge[edge1].Pair = edge0
}

// UpdateVert goes clockwise around the end vertex of startEdge, from
// startEdge to endEdge (which must end at the same vertex), pointing each
// halfedge at vert instead.
func (m *Impl) UpdateVert(vert, startEdge, endEdge int32) {
	current := startEdge
	for current != endEdge {
		m.Halfedge.SetEnd(current, vert)
		current = NextHalfedge(current)
		m.Halfedge[current].Start = vert
		current = m.Halfedge.Pair(current)
	}
}

// FormLoop is used where an edge collapse would make a non-manifold edge:
// it duplicates the two verts and joins the manifolds the other way across
// the edge.
func (m *Impl) FormLoop(current, end int32) {
	startVert := int32(len(m.VertPos))
	m.VertPos = append(m.VertPos, m.VertPos[m.Halfedge.Start(current)])
	endVert := int32(len(m.VertPos))
	m.VertPos = append(m.VertPos, m.VertPos[m.Halfedge.End(current)])

	oldMatch := m.Halfedge.Pair(current)
	newMatch := m.Halfedge.Pair(end)

	m.UpdateVert(startVert, oldMatch, newMatch)
	m.UpdateVert(endVert, end, current)

	m.PairUp(current, newMatch)
	m.PairUp(end, oldMatch)

	m.RemoveIfFolded(end)
}

// CollapseTri removes a triangle, pairing up its two other neighbours.
func (m *Impl) CollapseTri(triEdge [3]int32) {
	if m.Halfedge.Pair(triEdge[1]) == -1 {
		return
	}
	pair1 := m.Halfedge.Pair(triEdge[1])
	pair2 := m.Halfedge.Pair(triEdge[2])
	m.PairUp(pair1, pair2)
	for _, e := range triEdge {
		m.Halfedge[e] = Halfedge{Start: -1, Pair: -1, Prop: m.Halfedge[e].Prop}
	}
}

// RemoveIfFolded removes the two triangles on edge if they fold onto each
// other.
func (m *Impl) RemoveIfFolded(edge int32) {
	he := m.Halfedge
	tri0edge := triOf(edge)
	tri1edge := triOf(he.Pair(edge))
	if he.Pair(tri0edge[1]) == -1 {
		return
	}
	if he.Start(tri0edge[2]) != he.Start(tri1edge[2]) {
		return
	}
	if he.Pair(tri0edge[1]) == tri1edge[2] {
		if he.Pair(tri0edge[2]) == tri1edge[1] {
			for _, e := range tri0edge {
				m.VertPos[he.Start(e)] = la.NaN3()
			}
		} else {
			m.VertPos[he.Start(tri0edge[1])] = la.NaN3()
		}
	} else if he.Pair(tri0edge[2]) == tri1edge[1] {
		m.VertPos[he.Start(tri1edge[1])] = la.NaN3()
	}
	m.PairUp(he.Pair(tri0edge[1]), he.Pair(tri1edge[2]))
	m.PairUp(he.Pair(tri0edge[2]), he.Pair(tri1edge[1]))
	for i := range 3 {
		he[tri0edge[i]] = Halfedge{-1, -1, -1}
		he[tri1edge[i]] = Halfedge{-1, -1, -1}
	}
}

// CollapseEdge collapses edge by removing its startVert, and reports
// whether it did. Where the collapse would make a 4-manifold edge it splits
// the mesh topologically instead. edges is scratch space. tol < 0 means
// epsilon.
func (m *Impl) CollapseEdge(edge int32, edges *[]int32, tol float64, firstNewVert int32) bool {
	triRef := m.MeshRelation.TriRef
	if tol < 0 {
		tol = m.Epsilon
	}
	pair := m.Halfedge.Pair(edge)
	if pair < 0 {
		return false
	}

	tri0edge := triOf(edge)
	tri1edge := triOf(pair)
	startVert := m.Halfedge.Start(tri0edge[0])
	endVert := m.Halfedge.Start(tri0edge[1])

	pNew := m.VertPos[endVert]
	pOld := m.VertPos[startVert]
	delta := pNew.Sub(pOld)
	// startVert may no longer be new here (it may have been collapsed to
	// another neighbour); collapsing it further is still fine.
	maxLen := float64(m.Epsilon * m.Epsilon)
	if endVert < firstNewVert {
		maxLen = float64(tol * tol)
	}
	shortEdge := la.Dot(delta, delta) < maxLen

	// orbit startVert
	start := m.Halfedge.Pair(tri1edge[1])
	current := tri1edge[2]
	if !shortEdge {
		current = start
		refCheck := triRef[pair/3]
		pLast := m.VertPos[m.Halfedge.Start(tri1edge[2])]
		for current != tri1edge[0] {
			current = NextHalfedge(current)
			pNext := m.VertPos[m.Halfedge.End(current)]
			tri := current / 3
			ref := triRef[tri]
			projection := robust.GetAxisAlignedProjection(m.FaceNormal[tri])
			// Don't collapse if the edge is not redundant (which may have
			// changed with the collapse of neighbours).
			if !ref.SameFace(refCheck) {
				oldRef := refCheck
				refCheck = triRef[edge/3]
				if !ref.SameFace(refCheck) {
					return false
				}
				if ref.MeshID != oldRef.MeshID || ref.FaceID != oldRef.FaceID ||
					la.Dot(m.FaceNormal[pair/3], m.FaceNormal[tri]) < -0.5 {
					// Where the edge separates faces or is sharp, only
					// collapse colinear edges, so that nothing shifts far
					// along the tangent plane.
					if robust.CCW(projection.MulVec3(pLast), projection.MulVec3(pOld), projection.MulVec3(pNew), tol) != 0 {
						return false
					}
				}
			}
			// Don't collapse if a triangle would invert.
			if robust.CCW(projection.MulVec3(pNext), projection.MulVec3(pLast), projection.MulVec3(pNew), m.Epsilon) < 0 {
				return false
			}
			pLast = pNext
			current = m.Halfedge.Pair(current)
		}
	}

	// orbit endVert
	{
		current := m.Halfedge.Pair(tri0edge[1])
		for current != tri1edge[2] {
			current = NextHalfedge(current)
			*edges = append(*edges, current)
			current = m.Halfedge.Pair(current)
		}
	}

	// remove startVert, replacing it with endVert
	m.VertPos[startVert] = la.NaN3()
	m.CollapseTri(tri1edge)

	// orbit startVert
	tri0 := edge / 3
	tri1 := pair / 3
	current = start
	for current != tri0edge[2] {
		current = NextHalfedge(current)

		if m.NumProp > 0 {
			// the shifted triangles take the properties of endVert
			tri := current / 3
			if triRef[tri].SameFace(triRef[tri0]) {
				m.Halfedge[current].Prop = m.Halfedge.Prop(NextHalfedge(edge))
			} else if triRef[tri].SameFace(triRef[tri1]) {
				m.Halfedge[current].Prop = m.Halfedge.Prop(pair)
			}
		}

		vert := m.Halfedge.End(current)
		next := m.Halfedge.Pair(current)
		for i, e := range *edges {
			if vert == m.Halfedge.End(e) {
				m.FormLoop(e, current)
				start = next
				*edges = (*edges)[:i]
				break
			}
		}
		current = next
	}

	m.UpdateVert(endVert, start, tri0edge[2])
	m.CollapseTri(tri0edge)
	m.RemoveIfFolded(start)
	return true
}

// RecursiveEdgeSwap swaps edge if it is the long edge of a degenerate
// triangle, pushing the edges to look at next onto stack.
func (m *Impl) RecursiveEdgeSwap(edge int32, tag *int32, visited []int32, stack *[]int32, edges *[]int32) {
	triRef := m.MeshRelation.TriRef
	if edge < 0 {
		return
	}
	pair := m.Halfedge.Pair(edge)
	if pair < 0 {
		return
	}
	// avoid infinite recursion
	if visited[edge] == *tag && visited[pair] == *tag {
		return
	}

	tri0edge := triOf(edge)
	tri1edge := triOf(pair)

	projection := robust.GetAxisAlignedProjection(m.FaceNormal[edge/3])
	var v [4]la.Vec2
	for i := range 3 {
		v[i] = projection.MulVec3(m.VertPos[m.Halfedge.Start(tri0edge[i])])
	}
	// only the long edge of a degenerate triangle
	if robust.CCW(v[0], v[1], v[2], m.Tolerance) > 0 || !is01Longest(v[0], v[1], v[2]) {
		return
	}

	// switch to the neighbour's projection
	projection = robust.GetAxisAlignedProjection(m.FaceNormal[pair/3])
	for i := range 3 {
		v[i] = projection.MulVec3(m.VertPos[m.Halfedge.Start(tri0edge[i])])
	}
	v[3] = projection.MulVec3(m.VertPos[m.Halfedge.Start(tri1edge[2])])

	swapEdge := func() {
		he := m.Halfedge
		// the 0-verts swap to the opposite 2-verts
		v0 := he.Start(tri0edge[2])
		v1 := he.Start(tri1edge[2])
		he[tri0edge[0]].Start = v1
		he.SetEnd(tri0edge[2], v1)
		he[tri1edge[0]].Start = v0
		he.SetEnd(tri1edge[2], v0)
		m.PairUp(tri0edge[0], he.Pair(tri1edge[2]))
		m.PairUp(tri1edge[0], he.Pair(tri0edge[2]))
		m.PairUp(tri0edge[2], tri1edge[2])
		// both triangles are now subsets of the neighbouring one
		t0 := tri0edge[0] / 3
		t1 := tri1edge[0] / 3
		m.FaceNormal[t0] = m.FaceNormal[t1]
		triRef[t0] = triRef[t1]
		l01 := la.Length2D(v[1].Sub(v[0]))
		l02 := la.Length2D(v[2].Sub(v[0]))
		a := la.StdMax(0, la.StdMin(1, l02/l01))
		// update the properties, if any
		if len(m.Properties) > 0 {
			he[tri0edge[1]].Prop = he.Prop(tri1edge[0])
			he[tri0edge[0]].Prop = he.Prop(tri1edge[2])
			he[tri0edge[2]].Prop = he.Prop(tri1edge[2])
			numProp := m.NumProp
			newProp := int32(len(m.Properties) / numProp)
			propIdx0 := int(he.Prop(tri1edge[0]))
			propIdx1 := int(he.Prop(tri1edge[1]))
			for p := range numProp {
				m.Properties = append(m.Properties,
					float64(a*m.Properties[numProp*propIdx0+p])+float64((1-a)*m.Properties[numProp*propIdx1+p]))
			}
			he[tri1edge[0]].Prop = newProp
			he[tri0edge[2]].Prop = newProp
		}

		// if the new edge already exists, duplicate the verts and split the
		// mesh
		current := he.Pair(tri1edge[0])
		endVert := he.End(tri1edge[1])
		for current != tri0edge[1] {
			current = NextHalfedge(current)
			if m.Halfedge.End(current) == endVert {
				m.FormLoop(tri0edge[2], current)
				m.RemoveIfFolded(tri0edge[2])
				return
			}
			current = m.Halfedge.Pair(current)
		}
	}

	// only if the other triangles are not degenerate
	if robust.CCW(v[1], v[0], v[3], m.Tolerance) <= 0 {
		if !is01Longest(v[1], v[0], v[3]) {
			return
		}
		// two facing, long-edge degenerates can swap
		swapEdge()
		e23 := v[3].Sub(v[2])
		if la.Dot2(e23, e23) < float64(m.Tolerance*m.Tolerance) {
			*tag++
			m.CollapseEdge(tri0edge[2], edges, -1, 0)
			*edges = (*edges)[:0]
		} else {
			visited[edge] = *tag
			visited[pair] = *tag
			*stack = append(*stack, tri1edge[1], tri1edge[0], tri0edge[1], tri0edge[0])
		}
		return
	} else if robust.CCW(v[0], v[3], v[2], m.Tolerance) <= 0 || robust.CCW(v[1], v[2], v[3], m.Tolerance) <= 0 {
		return
	}
	// normal path
	swapEdge()
	visited[edge] = *tag
	visited[pair] = *tag
	*stack = append(*stack, m.Halfedge.Pair(tri1edge[0]), m.Halfedge.Pair(tri0edge[1]))
}

// SplitPinchedVerts gives each fan of triangles around a vertex its own
// vertex, where a vertex has more than one.
func (m *Impl) SplitPinchedVerts() {
	nbEdges := int32(len(m.Halfedge))
	vertProcessed := make([]bool, m.NumVert())
	halfedgeProcessed := make([]bool, nbEdges)
	for i := range nbEdges {
		if halfedgeProcessed[i] {
			continue
		}
		vert := m.Halfedge.Start(i)
		if vert == -1 {
			continue
		}
		if vertProcessed[vert] {
			m.VertPos = append(m.VertPos, m.VertPos[vert])
			vert = int32(m.NumVert() - 1)
			current := i
			for {
				current = NextHalfedge(m.Halfedge.Pair(current))
				halfedgeProcessed[current] = true
				m.Halfedge[current].Start = vert
				m.Halfedge.SetEnd(m.Halfedge.Pair(current), vert)
				if current == i {
					break
				}
			}
		} else {
			vertProcessed[vert] = true
			current := i
			for {
				current = NextHalfedge(m.Halfedge.Pair(current))
				halfedgeProcessed[current] = true
				if current == i {
					break
				}
			}
		}
	}
}

// DedupeEdges repeatedly finds the edges shared by more than two triangles
// and separates them with DedupeEdge.
func (m *Impl) DedupeEdges() {
	type endVertEdge struct{ endVert, edge int32 }
	var endVerts []endVertEdge
	var endVertSet map[int32]int32
	var duplicates []int32
	for {
		nbEdges := int32(len(m.Halfedge))
		duplicates = duplicates[:0]
		local := make([]bool, nbEdges)
		he := m.Halfedge
		// For each vertex, look at the halfedges that start there for ones
		// that also end at the same vertex. The first pass finds the lowest
		// index for each end vertex; the second reports all the others,
		// which keeps the result deterministic. Small fans use a list; large
		// ones a map, to avoid going quadratic.
		for i := range nbEdges {
			if local[i] {
				continue
			}
			if he.Start(i) == -1 || he.End(i) == -1 {
				continue
			}
			endVerts = endVerts[:0]
			clear(endVertSet)
			useSet := false
			// no end vert seen twice: no duplicates, and no second pass
			repeated := false

			current := i
			for {
				current = NextHalfedge(he.Pair(current))
				local[current] = true
				endV := he.End(current)
				if he.Start(current) != -1 && endV != -1 {
					if !useSet {
						found := false
						for k := range endVerts {
							if endVerts[k].endVert == endV {
								endVerts[k].edge = min(endVerts[k].edge, current)
								found = true
								repeated = true
								break
							}
						}
						if !found {
							endVerts = append(endVerts, endVertEdge{endV, current})
							if len(endVerts) > 32 {
								if endVertSet == nil {
									endVertSet = map[int32]int32{}
								}
								for _, e := range endVerts {
									endVertSet[e.endVert] = e.edge
								}
								endVerts = endVerts[:0]
								useSet = true
							}
						}
					} else {
						if e, ok := endVertSet[endV]; ok {
							endVertSet[endV] = min(e, current)
							repeated = true
						} else {
							endVertSet[endV] = current
						}
					}
				}
				if current == i {
					break
				}
			}
			if !repeated {
				continue
			}

			current = i
			for {
				current = NextHalfedge(he.Pair(current))
				endV := he.End(current)
				if he.Start(current) != -1 && endV != -1 {
					var lowest int32
					if !useSet {
						for k := range endVerts {
							if endVerts[k].endVert == endV {
								lowest = endVerts[k].edge
								break
							}
						}
					} else {
						lowest = endVertSet[endV]
					}
					if lowest != current {
						duplicates = append(duplicates, current)
					}
				}
				if current == i {
					break
				}
			}
		}

		for _, i := range duplicates {
			m.DedupeEdge(i)
		}
		if len(duplicates) == 0 {
			break
		}
	}
}

package mesh

import (
	"cmp"
	"math"
	"slices"

	"github.com/hexbrick-tech/genter/internal/la"
	"github.com/hexbrick-tech/genter/internal/robust"
)

// Ported from manifold/src/boolean_result.cpp

func absI(a int32) int32 {
	if a < 0 {
		return -a
	}
	return a
}

func absSum(a, b int32) int32 { return absI(a) + absI(b) }

// duplicateVerts copies each vert of from to the output |inclusion| times.
func duplicateVerts(vertPosR []la.Vec3, inclusion, vertR []int32, from []la.Vec3) {
	for vert := range inclusion {
		n := absI(inclusion[vert])
		for i := range n {
			vertPosR[vertR[vert]+i] = from[vert]
		}
	}
}

// countNewVerts adds each intersection to the sides of the face it is in
// and of the two faces of the edge.
func countNewVerts(countP, countQ []int32, i12 []int32, pq [][2]int32, halfedges Halfedges, inverted bool) {
	for idx := range i12 {
		edgeP, faceQ := pq[idx][0], pq[idx][1]
		if inverted {
			edgeP, faceQ = pq[idx][1], pq[idx][0]
		}
		inclusion := absI(i12[idx])
		countQ[faceQ] += inclusion
		countP[edgeP/3] += inclusion
		countP[halfedges.Pair(edgeP)/3] += inclusion
	}
}

// sizeOutput counts the sides of every output face, and returns the start
// of each face's edges (faceEdge) and the output face of each face of P
// then Q (facePQ2R). It sets outR.FaceNormal.
func sizeOutput(outR, inP, inQ *Impl, i03, i30, i12, i21 []int32, p1q2, p2q1 [][2]int32, invertQ bool) (faceEdge, facePQ2R []int32) {
	numTriP, numTriQ := inP.NumTri(), inQ.NumTri()
	sidesPerFacePQ := make([]int32, numTriP+numTriQ)
	sidesPerFaceP := sidesPerFacePQ[:numTriP]
	sidesPerFaceQ := sidesPerFacePQ[numTriP:]

	for i := range numTriP {
		for j := range 3 {
			sidesPerFaceP[i] += absI(i03[inP.Halfedge.Start(int32(3*i+j))])
		}
	}
	for i := range numTriQ {
		for j := range 3 {
			sidesPerFaceQ[i] += absI(i30[inQ.Halfedge.Start(int32(3*i+j))])
		}
	}

	countNewVerts(sidesPerFaceP, sidesPerFaceQ, i12, p1q2, inP.Halfedge, false)
	countNewVerts(sidesPerFaceQ, sidesPerFaceP, i21, p2q1, inQ.Halfedge, true)

	facePQ2R = make([]int32, numTriP+numTriQ+1)
	for i, s := range sidesPerFacePQ {
		keep := int32(0)
		if s > 0 {
			keep = 1
		}
		facePQ2R[i+1] = facePQ2R[i] + keep
	}
	numFaceR := facePQ2R[len(facePQ2R)-1]
	facePQ2R = facePQ2R[:numTriP+numTriQ]

	outR.FaceNormal = make([]la.Vec3, 0, numFaceR)
	for i := range numTriP {
		if sidesPerFacePQ[i] > 0 {
			outR.FaceNormal = append(outR.FaceNormal, inP.FaceNormal[i])
		}
	}
	for i := range numTriQ {
		if sidesPerFacePQ[numTriP+i] > 0 {
			n := inQ.FaceNormal[i]
			if invertQ {
				n = n.Neg()
			}
			outR.FaceNormal = append(outR.FaceNormal, n)
		}
	}

	faceEdge = make([]int32, 1, numFaceR+1)
	for _, s := range sidesPerFacePQ {
		if s != 0 {
			faceEdge = append(faceEdge, faceEdge[len(faceEdge)-1]+s)
		}
	}
	return faceEdge, facePQ2R
}

type edgePos struct {
	edgePos     float64
	vert        int32
	collisionID int32
	isStart     bool
}

// the C++ EdgePos::operator<; the collisionID makes it deterministic
func edgePosLess(a, b edgePos) bool {
	return a.edgePos < b.edgePos || (a.edgePos == b.edgePos && a.collisionID < b.collisionID)
}

func edgePosCmp(a, b edgePos) int {
	if edgePosLess(a, b) {
		return -1
	}
	if edgePosLess(b, a) {
		return 1
	}
	return 0
}

type facePair [2]int32

// addNewEdgeVerts adds each intersection vert of an edge of P with a face
// of Q to that edge of P, and to the two new edges where the face of Q
// meets the two faces of the edge. i12 gives the direction and
// multiplicity, v12R the output vert. With forward false, all is reversed.
func addNewEdgeVerts(edgesP map[int32][]edgePos, edgesNew map[facePair][]edgePos,
	p1q2 [][2]int32, i12, v12R []int32, halfedgeP Halfedges, forward bool, offset int) {
	for i := range p1q2 {
		edgeP, faceQ := p1q2[i][0], p1q2[i][1]
		if !forward {
			edgeP, faceQ = p1q2[i][1], p1q2[i][0]
		}
		vert := v12R[i]
		inclusion := i12[i]

		keyRight := facePair{halfedgeP.Pair(edgeP) / 3, faceQ}
		keyLeft := facePair{edgeP / 3, faceQ}
		if !forward {
			keyRight[0], keyRight[1] = keyRight[1], keyRight[0]
			keyLeft[0], keyLeft[1] = keyLeft[1], keyLeft[0]
		}

		direction := inclusion < 0
		n := absI(inclusion)
		id := int32(i + offset)
		e := edgesP[edgeP]
		for j := range n {
			e = append(e, edgePos{0, vert + j, id, direction})
		}
		edgesP[edgeP] = e
		e = edgesNew[keyRight]
		for j := range n {
			e = append(e, edgePos{0, vert + j, id, direction != !forward})
		}
		edgesNew[keyRight] = e
		e = edgesNew[keyLeft]
		for j := range n {
			e = append(e, edgePos{0, vert + j, id, direction != forward})
		}
		edgesNew[keyLeft] = e
	}
}

// partitionStarts is libc++'s std::partition for bidirectional iterators,
// by isStart: it is not stable, and PairUp's result depends on its order.
func partitionStarts(s []edgePos) int {
	first, last := 0, len(s)
	for {
		for {
			if first == last {
				return first
			}
			if !s[first].isStart {
				break
			}
			first++
		}
		for {
			last--
			if first == last {
				return first
			}
			if s[last].isStart {
				break
			}
		}
		s[first], s[last] = s[last], s[first]
		first++
	}
}

// pairUp pairs start verts with end verts to form edges. Any pairing is
// manifold, but only an ordered one is geometrically valid: if the verts
// do not alternate start-end-start-end..., the input and output are not
// geometrically valid and this is a heuristic.
func pairUp(edgePosS []edgePos, f func(FullHalfedge)) {
	nEdges := len(edgePosS) / 2
	middle := partitionStarts(edgePosS)
	slices.SortStableFunc(edgePosS[:middle], edgePosCmp)
	slices.SortStableFunc(edgePosS[middle:], edgePosCmp)
	for i := range nEdges {
		f(FullHalfedge{edgePosS[i].vert, edgePosS[i+nEdges].vert, -1, 0})
	}
}

func sortedKeys[K cmp.Ordered, V any](m map[K]V) []K {
	keys := make([]K, 0, len(m))
	for k := range m {
		keys = append(keys, k)
	}
	slices.Sort(keys)
	return keys
}

func sortedPairKeys(m map[facePair][]edgePos) []facePair {
	keys := make([]facePair, 0, len(m))
	for k := range m {
		keys = append(keys, k)
	}
	slices.SortFunc(keys, func(a, b facePair) int {
		if c := cmp.Compare(a[0], b[0]); c != 0 {
			return c
		}
		return cmp.Compare(a[1], b[1])
	})
	return keys
}

// appendPartialEdges handles the edges of P that are partly kept: their
// original verts are included by winding number (i03) and mapped to the
// output by vP2R, then all are paired up along the edge and given to the
// edge's faces.
func appendPartialEdges(outR *Impl, halfedgeR []FullHalfedge, wholeHalfedgeP []bool, facePtrR []int32,
	edgesP map[int32][]edgePos, halfedgeRef []TriRef, inP *Impl, i03, vP2R, faceP2R []int32, forward bool) {
	vertPosP := inP.VertPos
	halfedgeP := inP.Halfedge
	meshID := int32(0)
	if !forward {
		meshID = 1
	}

	for _, edgeP := range sortedKeys(edgesP) {
		edgePosP := slices.Clone(edgesP[edgeP])
		slices.SortStableFunc(edgePosP, edgePosCmp)

		pairP := halfedgeP.Pair(edgeP)
		wholeHalfedgeP[edgeP] = false
		wholeHalfedgeP[pairP] = false

		vStart := halfedgeP.Start(edgeP)
		vEnd := halfedgeP.End(edgeP)
		edgeVec := vertPosP[vEnd].Sub(vertPosP[vStart])
		// the positions of the new verts along the edge
		for k := range edgePosP {
			edgePosP[k].edgePos = la.Dot(outR.VertPos[edgePosP[k].vert], edgeVec)
		}

		inclusion := i03[vStart]
		ep := edgePos{la.Dot(outR.VertPos[vP2R[vStart]], edgeVec), vP2R[vStart], math.MaxInt32, inclusion > 0}
		for range absI(inclusion) {
			edgePosP = append(edgePosP, ep)
			ep.vert++
		}

		inclusion = i03[vEnd]
		ep = edgePos{la.Dot(outR.VertPos[vP2R[vEnd]], edgeVec), vP2R[vEnd], math.MaxInt32, inclusion < 0}
		for range absI(inclusion) {
			edgePosP = append(edgePosP, ep)
			ep.vert++
		}

		// add halfedges to the result
		faceLeftP := edgeP / 3
		faceLeft := faceP2R[faceLeftP]
		faceRightP := pairP / 3
		faceRight := faceP2R[faceRightP]
		// Negative inclusion reverses the halfedges, so the reference is
		// to the end vert rather than the start, one position on CCW. This
		// is valid only for a kept vert; for a new vert it is ignored.
		forwardRef := TriRef{meshID, -1, faceLeftP, -1}
		backwardRef := TriRef{meshID, -1, faceRightP, -1}

		pairUp(edgePosP, func(e FullHalfedge) {
			forwardEdge := facePtrR[faceLeft]
			facePtrR[faceLeft]++
			backwardEdge := facePtrR[faceRight]
			facePtrR[faceRight]++

			e.PairedHalfedge = backwardEdge
			halfedgeR[forwardEdge] = e
			halfedgeRef[forwardEdge] = forwardRef

			e.StartVert, e.EndVert = e.EndVert, e.StartVert
			e.PairedHalfedge = forwardEdge
			halfedgeR[backwardEdge] = e
			halfedgeRef[backwardEdge] = backwardRef
		})
	}
}

// appendNewEdges pairs up the verts of each new edge and gives it to the
// two faces in its key.
func appendNewEdges(outR *Impl, halfedgeR []FullHalfedge, facePtrR []int32,
	edgesNew map[facePair][]edgePos, halfedgeRef []TriRef, facePQ2R []int32, numFaceP int32) {
	vertPosR := outR.VertPos

	for _, key := range sortedPairKeys(edgesNew) {
		faceP, faceQ := key[0], key[1]
		ep := edgesNew[key]
		slices.SortStableFunc(ep, edgePosCmp)

		bbox := la.EmptyBox()
		for _, e := range ep {
			bbox.UnionPoint(vertPosR[e.vert])
		}
		size := bbox.Size()
		// order the points along their longest dimension
		i := 2
		if size.X > size.Y && size.X > size.Z {
			i = 0
		} else if size.Y > size.Z {
			i = 1
		}
		for k := range ep {
			ep[k].edgePos = vertPosR[ep[k].vert].At(i)
		}

		faceLeft := facePQ2R[faceP]
		faceRight := facePQ2R[numFaceP+faceQ]
		forwardRef := TriRef{0, -1, faceP, -1}
		backwardRef := TriRef{1, -1, faceQ, -1}
		pairUp(ep, func(e FullHalfedge) {
			forwardEdge := facePtrR[faceLeft]
			facePtrR[faceLeft]++
			backwardEdge := facePtrR[faceRight]
			facePtrR[faceRight]++

			e.PairedHalfedge = backwardEdge
			halfedgeR[forwardEdge] = e
			halfedgeRef[forwardEdge] = forwardRef

			e.StartVert, e.EndVert = e.EndVert, e.StartVert
			e.PairedHalfedge = forwardEdge
			halfedgeR[backwardEdge] = e
			halfedgeRef[backwardEdge] = backwardRef
		})
	}
}

// appendWholeEdges copies the edges of P that are kept whole, |inclusion|
// times.
func appendWholeEdges(facePtrR []int32, halfedgesR []FullHalfedge, halfedgeRef []TriRef, inP *Impl,
	wholeHalfedgeP []bool, i03, vP2R, faceP2R []int32, forward bool) {
	halfedgesP := inP.Halfedge
	meshID := int32(0)
	if !forward {
		meshID = 1
	}
	for idx := range int32(len(halfedgesP)) {
		if !wholeHalfedgeP[idx] {
			continue
		}
		startVert := halfedgesP.Start(idx)
		endVert := halfedgesP.Start(NextHalfedge(idx))
		if startVert >= endVert {
			continue
		}
		inclusion := i03[startVert]
		if inclusion == 0 {
			continue
		}
		if inclusion < 0 { // reverse
			startVert, endVert = endVert, startVert
		}
		startVert = vP2R[startVert]
		endVert = vP2R[endVert]
		propVert := halfedgesP.Prop(idx)
		pair := halfedgesP.Pair(idx)
		pairPropVert := halfedgesP.Prop(pair)
		faceLeftP := idx / 3
		newFace := faceP2R[faceLeftP]
		faceRightP := pair / 3
		faceRight := faceP2R[faceRightP]
		// Negative inclusion reverses the halfedges, so the reference is
		// to the end vert rather than the start, one position on CCW.
		forwardRef := TriRef{meshID, -1, faceLeftP, -1}
		backwardRef := TriRef{meshID, -1, faceRightP, -1}

		for range absI(inclusion) {
			forwardEdge := facePtrR[newFace]
			facePtrR[newFace]++
			backwardEdge := facePtrR[faceRight]
			facePtrR[faceRight]++

			halfedgesR[forwardEdge] = FullHalfedge{startVert, endVert, backwardEdge, propVert}
			halfedgesR[backwardEdge] = FullHalfedge{endVert, startVert, forwardEdge, pairPropVert}
			halfedgeRef[forwardEdge] = forwardRef
			halfedgeRef[backwardEdge] = backwardRef

			startVert++
			endVert++
		}
	}
}

// updateReference maps each triangle's reference from the face of P or Q
// to that face's own reference, offsetting Q's meshIDs.
func updateReference(outR, inP, inQ *Impl, invertQ bool) {
	offsetQ := int32(meshIDCounter.Load())
	triRefP := inP.MeshRelation.TriRef
	triRefQ := inQ.MeshRelation.TriRef
	for i := range outR.MeshRelation.TriRef {
		r := &outR.MeshRelation.TriRef[i]
		tri := r.FaceID
		if r.MeshID == 0 {
			*r = triRefP[tri]
		} else {
			*r = triRefQ[tri]
			r.MeshID += offsetQ
		}
	}

	for _, e := range inP.MeshRelation.MeshIDTransform {
		outR.MeshRelation.MeshIDTransform.Set(e.MeshID, e.Relation)
	}
	for _, e := range inQ.MeshRelation.MeshIDTransform {
		rel := e.Relation
		rel.BackSide = rel.BackSide != invertQ
		outR.MeshRelation.MeshIDTransform.Set(e.MeshID+offsetQ, rel)
	}
}

// triHasNormals reports whether tri's meshID has HasNormals set (false if
// the meshID is unknown).
func triHasNormals(mr *MeshRelation, tri int32) bool {
	rel, ok := mr.MeshIDTransform.Get(mr.TriRef[tri].MeshID)
	return ok && rel.HasNormals
}

type propEntry struct {
	key la.IVec3
	idx int32
}

// createProperties interpolates the properties of the output verts from
// their source triangles, sharing property verts where they match.
func createProperties(outR, inP, inQ *Impl, invertQ bool) {
	numPropP := inP.NumProp
	numPropQ := inQ.NumProp
	numProp := max(numPropP, numPropQ)
	outR.NumProp = numProp
	if numProp == 0 {
		return
	}

	numTri := outR.NumTri()
	bary := make([]la.Vec3, len(outR.Halfedge))
	for tri := range numTri {
		refPQ := outR.MeshRelation.TriRef[tri]
		if outR.Halfedge.Start(int32(3*tri)) < 0 {
			continue
		}
		triPQ := refPQ.FaceID
		vertPos, halfedge := inP.VertPos, inP.Halfedge
		if refPQ.MeshID != 0 {
			vertPos, halfedge = inQ.VertPos, inQ.Halfedge
		}
		var triPos la.Mat3
		for j := range int32(3) {
			triPos[j] = vertPos[halfedge.Start(3*triPQ+j)]
		}
		for i := range 3 {
			vert := outR.Halfedge.Start(int32(3*tri + i))
			bary[3*tri+i] = robust.GetBarycentric(outR.VertPos[vert], triPos, outR.Epsilon)
		}
	}

	idMissProp := int32(outR.NumVert())
	propIdx := make([][]propEntry, outR.NumVert()+1)
	var propMissIdx [2][]int32
	propMissIdx[0] = make([]int32, inQ.NumPropVert())
	propMissIdx[1] = make([]int32, inP.NumPropVert())
	for k := range propMissIdx {
		for i := range propMissIdx[k] {
			propMissIdx[k][i] = -1
		}
	}

	outR.Properties = make([]float64, 0, outR.NumVert()*numProp)
	idx := int32(0)

	for tri := range numTri {
		// skip collapsed triangles
		if outR.Halfedge.Start(int32(3*tri)) < 0 {
			continue
		}

		ref := outR.MeshRelation.TriRef[tri]
		pq := ref.MeshID == 0
		oldNumProp := numPropQ
		properties := inQ.Properties
		halfedge := inQ.Halfedge
		if pq {
			oldNumProp = numPropP
			properties = inP.Properties
			halfedge = inP.Halfedge
		}

		// For Subtract, Q's triangles are flipped in the result, so Q's
		// world-frame vertex normals (properties 0..2 with HasNormals)
		// flip to point out of the result (into the cavity). This is per
		// source triangle: inQ may itself be a mixed Boolean result.
		negateNormals := !pq && invertQ && oldNumProp >= 3 && triHasNormals(&inQ.MeshRelation, ref.FaceID)

		for i := range 3 {
			vert := outR.Halfedge.Start(int32(3*tri + i))
			uvw := bary[3*tri+i]

			key := [4]int32{b2i(pq), idMissProp, -1, -1}
			if oldNumProp > 0 {
				edge := -2
				for j := range 3 {
					if uvw.At(j) == 1 {
						// on a kept vert, the property vert must match too
						key[2] = halfedge.Prop(3*ref.FaceID + int32(j))
						edge = -1
						break
					}
					if uvw.At(j) == 0 {
						edge = j
					}
				}
				if edge >= 0 {
					// on an edge, both property verts must match
					p0 := halfedge.Prop(3*ref.FaceID + int32(next3(edge)))
					p1 := halfedge.Prop(3*ref.FaceID + int32(prev3(edge)))
					key[1] = vert
					key[2] = min(p0, p1)
					key[3] = max(p0, p1)
				} else if edge == -2 {
					key[1] = vert
				}
			}

			if key[1] == idMissProp && key[2] >= 0 {
				// only key[0] and key[2] matter
				entry := &propMissIdx[key[0]][key[2]]
				if *entry >= 0 {
					outR.Halfedge[3*tri+i].Prop = *entry
					continue
				}
				*entry = idx
			} else {
				bin := propIdx[key[1]]
				k3 := la.IVec3{key[0], key[2], key[3]}
				found := false
				for _, b := range bin {
					if b.key == k3 {
						found = true
						outR.Halfedge[3*tri+i].Prop = b.idx
						break
					}
				}
				if found {
					continue
				}
				propIdx[key[1]] = append(bin, propEntry{k3, idx})
			}

			outR.Halfedge[3*tri+i].Prop = idx
			idx++
			for p := range numProp {
				if p < oldNumProp {
					var oldProps la.Vec3
					for j := range int32(3) {
						oldProps.Set(int(j), properties[int32(oldNumProp)*halfedge.Prop(3*ref.FaceID+j)+int32(p)])
					}
					val := la.Dot(uvw, oldProps)
					if negateNormals && p < 3 {
						val = -val
					}
					outR.Properties = append(outR.Properties, val)
				} else {
					outR.Properties = append(outR.Properties, 0)
				}
			}
		}
	}
}

// Result builds the result of op, which must be the op given to
// NewBoolean3 (or one with the same perturbation).
func (b *Boolean3) Result(op OpType) *Impl {
	inP, inQ := b.inP, b.inQ
	c1 := int32(1)
	if op == Intersect {
		c1 = 0
	}
	c2 := int32(0)
	if op == Add {
		c2 = 1
	}
	c3 := int32(-1)
	if op == Intersect {
		c3 = 1
	}

	if inP.Status != NoError {
		r := NewEmpty()
		r.Status = inP.Status
		return r
	}
	if inQ.Status != NoError {
		r := NewEmpty()
		r.Status = inQ.Status
		return r
	}

	if inP.IsEmpty() {
		if !inQ.IsEmpty() && op == Add {
			return inQ.Clone()
		}
		return NewEmpty()
	} else if inQ.IsEmpty() {
		if op == Intersect {
			return NewEmpty()
		}
		return inP.Clone()
	}

	if !b.valid {
		r := NewEmpty()
		r.Status = ResultTooLarge
		return r
	}

	invertQ := op == Subtract

	// winding numbers to inclusion values, by operation
	i12 := make([]int32, len(b.xv12.x12))
	for i, v := range b.xv12.x12 {
		i12[i] = c3 * v
	}
	i21 := make([]int32, len(b.xv21.x12))
	for i, v := range b.xv21.x12 {
		i21[i] = c3 * v
	}
	i03 := make([]int32, len(b.w03))
	for i, v := range b.w03 {
		i03[i] = c1 + c3*v
	}
	i30 := make([]int32, len(b.w30))
	for i, v := range b.w30 {
		i30[i] = c2 + c3*v
	}

	exclusiveAbsScan := func(in, out []int32, init int32) int32 {
		acc := init
		for i, v := range in {
			out[i] = acc
			acc = absSum(acc, v)
		}
		return acc
	}

	vP2R := make([]int32, inP.NumVert())
	numVertR := exclusiveAbsScan(i03, vP2R, 0)
	nPv := numVertR

	vQ2R := make([]int32, inQ.NumVert())
	numVertR = exclusiveAbsScan(i30, vQ2R, numVertR)
	nQv := numVertR - nPv

	v12R := make([]int32, len(b.xv12.v12))
	if len(b.xv12.v12) > 0 {
		numVertR = exclusiveAbsScan(i12, v12R, numVertR)
	}

	v21R := make([]int32, len(b.xv21.v12))
	if len(b.xv21.v12) > 0 {
		numVertR = exclusiveAbsScan(i21, v21R, numVertR)
	}

	// the output
	outR := NewEmpty()
	if numVertR == 0 {
		return outR
	}

	outR.Epsilon = la.StdMax(inP.Epsilon, inQ.Epsilon)
	outR.Tolerance = la.StdMax(inP.Tolerance, inQ.Tolerance)

	outR.VertPos = make([]la.Vec3, numVertR)
	// the verts, duplicated for inclusion numbers outside [-1, 1]: those
	// kept from P and Q,
	duplicateVerts(outR.VertPos, i03, vP2R, inP.VertPos)
	duplicateVerts(outR.VertPos, i30, vQ2R, inQ.VertPos)
	// and the new ones at intersections
	duplicateVerts(outR.VertPos, i12, v12R, b.xv12.v12)
	duplicateVerts(outR.VertPos, i21, v21R, b.xv21.v12)

	// Build the new polygonal faces from the triangle intersections.

	// Level 3

	// keyed by the forward halfedge of P or Q; only intersected edges
	edgesP := map[int32][]edgePos{}
	edgesQ := map[int32][]edgePos{}
	// keyed by the faces of P and Q
	edgesNew := map[facePair][]edgePos{}

	addNewEdgeVerts(edgesP, edgesNew, b.xv12.p1q2, i12, v12R, inP.Halfedge, true, 0)
	addNewEdgeVerts(edgesQ, edgesNew, b.xv21.p1q2, i21, v21R, inQ.Halfedge, false, len(b.xv12.p1q2))

	// Level 4
	faceEdge, facePQ2R := sizeOutput(outR, inP, inQ, i03, i30, i12, i21, b.xv12.p1q2, b.xv21.p1q2, invertQ)

	// where the next halfedge of each face goes
	facePtrR := slices.Clone(faceEdge)
	// intersected halfedges are marked false
	wholeHalfedgeP := make([]bool, len(inP.Halfedge))
	for i := range wholeHalfedgeP {
		wholeHalfedgeP[i] = true
	}
	wholeHalfedgeQ := make([]bool, len(inQ.Halfedge))
	for i := range wholeHalfedgeQ {
		wholeHalfedgeQ[i] = true
	}
	// becomes the triRef once the faces are triangulated
	numHalfedge := faceEdge[len(faceEdge)-1]
	halfedgeRef := make([]TriRef, numHalfedge)
	// general polygons, before triangulation
	faceHalfedges := make([]FullHalfedge, numHalfedge)

	numTriP := int32(inP.NumTri())
	appendPartialEdges(outR, faceHalfedges, wholeHalfedgeP, facePtrR, edgesP, halfedgeRef, inP, i03, vP2R, facePQ2R[:numTriP], true)
	appendPartialEdges(outR, faceHalfedges, wholeHalfedgeQ, facePtrR, edgesQ, halfedgeRef, inQ, i30, vQ2R, facePQ2R[numTriP:], false)

	appendNewEdges(outR, faceHalfedges, facePtrR, edgesNew, halfedgeRef, facePQ2R, numTriP)

	appendWholeEdges(facePtrR, faceHalfedges, halfedgeRef, inP, wholeHalfedgeP, i03, vP2R, facePQ2R[:numTriP], true)
	appendWholeEdges(facePtrR, faceHalfedges, halfedgeRef, inQ, wholeHalfedgeQ, i30, vQ2R, facePQ2R[numTriP:], false)

	// Level 6
	outR.Face2Tri(faceEdge, faceHalfedges, halfedgeRef, false)
	outR.ReorderHalfedges()

	createProperties(outR, inP, inQ, invertQ)
	updateReference(outR, inP, inQ, invertQ)

	outR.SimplifyTopology(nPv + nQv)
	outR.RemoveUnreferencedVerts()

	outR.CalculateBBox()
	outR.SortGeometry()
	outR.IncrementMeshIDs()
	return outR
}

// ReorderHalfedges makes the order of each triangle's halfedges
// deterministic: the one from the smallest vert first.
func (m *Impl) ReorderHalfedges() {
	// step 1: rotate each face so that its smallest start vert is first
	numTri := int32(m.NumTri())
	for tri := range numTri {
		face := [3]FullHalfedge{m.Halfedge.Get(3 * tri), m.Halfedge.Get(3*tri + 1), m.Halfedge.Get(3*tri + 2)}
		if face[0].StartVert < 0 {
			continue
		}
		index := 0
		for _, i := range [2]int{1, 2} {
			if face[i].StartVert < face[index].StartVert {
				index = i
			}
		}
		for i := range 3 {
			f := face[(index+i)%3]
			m.Halfedge[3*int(tri)+i] = Halfedge{Start: f.StartVert, Pair: f.PairedHalfedge, Prop: f.PropVert}
		}
	}
	// step 2: fix the pairs
	for tri := range numTri {
		for i := range int32(3) {
			currIdx := 3*tri + i
			startVert := m.Halfedge.Start(currIdx)
			if startVert < 0 {
				break
			}
			oppositeFace := m.Halfedge.Pair(currIdx) / 3
			index := int32(-1)
			for j := range int32(3) {
				if startVert == m.Halfedge.End(oppositeFace*3+j) {
					index = j
				}
			}
			m.Halfedge[currIdx].Pair = oppositeFace*3 + index
		}
	}
}

// IncrementMeshIDs gives all the meshIDs new unique values, to make these
// new instances of their meshes.
func (m *Impl) IncrementMeshIDs() {
	old := m.MeshRelation.MeshIDTransform
	m.MeshRelation.MeshIDTransform = make(Relations, 0, len(old))
	old2new := make(map[int32]int32, len(old))
	nextMeshID := int32(ReserveIDs(uint32(len(old))))
	for _, e := range old {
		old2new[e.MeshID] = nextMeshID
		m.MeshRelation.MeshIDTransform = append(m.MeshRelation.MeshIDTransform, RelationEntry{nextMeshID, e.Relation})
		nextMeshID++
	}
	for i := range m.MeshRelation.TriRef {
		m.MeshRelation.TriRef[i].MeshID = old2new[m.MeshRelation.TriRef[i].MeshID]
	}
}

// Clone returns a deep copy.
func (m *Impl) Clone() *Impl {
	c := *m
	c.VertPos = slices.Clone(m.VertPos)
	c.Halfedge = slices.Clone(m.Halfedge)
	c.Properties = slices.Clone(m.Properties)
	c.VertNormal = slices.Clone(m.VertNormal)
	c.FaceNormal = slices.Clone(m.FaceNormal)
	c.HalfedgeTangent = slices.Clone(m.HalfedgeTangent)
	c.MeshRelation.MeshIDTransform = slices.Clone(m.MeshRelation.MeshIDTransform)
	c.MeshRelation.TriRef = slices.Clone(m.MeshRelation.TriRef)
	c.Collider = m.Collider.Clone()
	return &c
}

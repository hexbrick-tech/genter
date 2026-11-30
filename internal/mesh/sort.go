package mesh

import (
	"slices"

	"github.com/hexbrick-tech/genter/internal/la"
	"github.com/hexbrick-tech/genter/internal/spatial"
)

// Ported from manifold/src/sort.cpp

// SortGeometry finishes the mesh once Halfedge is filled in: it removes the
// vertices and triangles flagged for removal (NaN positions, -1 halfedges),
// sorts both by Morton code, builds the collider and compacts the
// properties.
func (m *Impl) SortGeometry() {
	if len(m.Halfedge) == 0 {
		m.Collider = spatial.Collider{}
		return
	}
	m.SortVerts()
	faceBox, faceMorton := m.GetFaceBoxMorton(nil, nil)
	faceBox, faceMorton = m.SortFaces(faceBox, faceMorton)
	if len(m.Halfedge) == 0 {
		m.Collider = spatial.Collider{}
		return
	}
	m.Collider = spatial.NewCollider(faceBox, faceMorton)
	m.BBox = m.Collider.BoundingBox()
	m.CompactProps()
}

// SortVerts sorts the vertices by Morton code, dropping the NaN ones.
func (m *Impl) SortVerts() {
	numVert := m.NumVert()
	vertMorton := make([]uint32, numVert)
	for v := range numVert {
		vertMorton[v] = spatial.MortonCode(m.VertPos[v], m.BBox)
	}
	vertNew2Old := make([]int32, numVert)
	spatial.SortByKey(vertMorton, vertNew2Old, nil)

	m.ReindexVerts(vertNew2Old, numVert)

	// The removed vertices have NoCode, so they sort to the end.
	newNumVert, _ := slices.BinarySearchFunc(vertNew2Old, spatial.NoCode, func(v int32, code uint32) int {
		if vertMorton[v] < code {
			return -1
		}
		return 1
	})
	vertNew2Old = vertNew2Old[:newNumVert]
	m.VertPos = permuteVec3(m.VertPos, vertNew2Old)
	if len(m.VertNormal) == numVert {
		m.VertNormal = permuteVec3(m.VertNormal, vertNew2Old)
	}
}

// ReindexVerts points the halfedges at the new vertex indices, given the
// map vertNew2Old, which may be a subset of the oldNumVert vertices.
func (m *Impl) ReindexVerts(vertNew2Old []int32, oldNumVert int) {
	vertOld2New := make([]int32, oldNumVert)
	for i := range m.NumVert() {
		vertOld2New[vertNew2Old[i]] = int32(i)
	}
	hasProp := m.NumProp > 0
	he := m.Halfedge
	for i := range he {
		if he[i].Start < 0 {
			continue
		}
		newStart := vertOld2New[he[i].Start]
		he[i].Start = newStart
		if !hasProp {
			he[i].Prop = newStart
		}
	}
}

// CompactProps removes the property vertices no halfedge refers to.
func (m *Impl) CompactProps() {
	if m.NumProp == 0 {
		return
	}
	numProp := m.NumProp
	numVerts := len(m.Properties) / numProp
	keep := make([]bool, numVerts)
	for _, h := range m.Halfedge {
		keep[h.Prop] = true
	}
	propOld2New := make([]int32, numVerts+1)
	for i, k := range keep {
		propOld2New[i+1] = propOld2New[i]
		if k {
			propOld2New[i+1]++
		}
	}
	oldProp := m.Properties
	numVertsNew := int(propOld2New[numVerts])
	props := make([]float64, numProp*numVertsNew)
	for oldIdx := range numVerts {
		if !keep[oldIdx] {
			continue
		}
		copy(props[int(propOld2New[oldIdx])*numProp:][:numProp], oldProp[oldIdx*numProp:][:numProp])
	}
	m.Properties = props
	for i := range m.Halfedge {
		m.Halfedge[i].Prop = propOld2New[m.Halfedge[i].Prop]
	}
}

// GetFaceBoxMorton returns the box and Morton code (of its centre) of each
// triangle, reusing faceBox and faceMorton if they are big enough. Removed
// triangles get NoCode, which sorts them to the end.
func (m *Impl) GetFaceBoxMorton(faceBox []la.Box, faceMorton []uint32) ([]la.Box, []uint32) {
	numTri := m.NumTri()
	faceBox = slices.Grow(faceBox[:0], numTri)[:numTri]
	faceMorton = slices.Grow(faceMorton[:0], numTri)[:numTri]
	he := m.Halfedge
	for face := range int32(numTri) {
		faceBox[face] = la.EmptyBox()
		if he.Pair(3*face) < 0 {
			faceMorton[face] = spatial.NoCode
			continue
		}
		var center la.Vec3
		for i := range int32(3) {
			pos := m.VertPos[he.Start(3*face+i)]
			center = center.Add(pos)
			faceBox[face].UnionPoint(pos)
		}
		center = center.DivS(3)
		faceMorton[face] = spatial.MortonCode(center, m.BBox)
	}
	return faceBox, faceMorton
}

// SortFaces sorts the triangles by Morton code, dropping the removed ones,
// and returns the boxes and codes in the new order.
func (m *Impl) SortFaces(faceBox []la.Box, faceMorton []uint32) ([]la.Box, []uint32) {
	numTri := m.NumTri()
	faceNew2Old := make([]int32, numTri)
	spatial.SortByKey(faceMorton, faceNew2Old, nil)

	newNumTri, _ := slices.BinarySearchFunc(faceNew2Old, spatial.NoCode, func(f int32, code uint32) int {
		if faceMorton[f] < code {
			return -1
		}
		return 1
	})
	faceNew2Old = faceNew2Old[:newNumTri]

	sortedMorton := make([]uint32, newNumTri)
	sortedBox := make([]la.Box, newNumTri)
	for i, old := range faceNew2Old {
		sortedMorton[i] = faceMorton[old]
		sortedBox[i] = faceBox[old]
	}
	m.GatherFaces(faceNew2Old)
	return sortedBox, sortedMorton
}

// GatherFaces keeps the triangles faceNew2Old, in that order.
func (m *Impl) GatherFaces(faceNew2Old []int32) {
	numTri := len(faceNew2Old)
	if len(m.MeshRelation.TriRef) == m.NumTri() {
		old := m.MeshRelation.TriRef
		triRef := make([]TriRef, numTri)
		for i, o := range faceNew2Old {
			triRef[i] = old[o]
		}
		m.MeshRelation.TriRef = triRef
	}
	if len(m.FaceNormal) == m.NumTri() {
		m.FaceNormal = permuteVec3(m.FaceNormal, faceNew2Old)
	}

	oldHalfedge := m.Halfedge
	oldTangent := m.HalfedgeTangent
	faceOld2New := make([]int32, len(oldHalfedge)/3)
	for i, o := range faceNew2Old {
		faceOld2New[o] = int32(i)
	}
	m.Halfedge = make(Halfedges, 3*numTri)
	m.HalfedgeTangent = nil
	if len(oldTangent) != 0 {
		m.HalfedgeTangent = make([]la.Vec4, 3*numTri)
	}
	reindexFaces(m.Halfedge, m.HalfedgeTangent, oldHalfedge, oldTangent, faceNew2Old, faceOld2New)
}

func reindexFaces(he Halfedges, tangent []la.Vec4, oldHe Halfedges, oldTangent []la.Vec4, faceNew2Old, faceOld2New []int32) {
	for newFace, oldFace := range faceNew2Old {
		for i := range int32(3) {
			oldEdge := 3*oldFace + i
			e := oldHe[oldEdge]
			pairedFace := e.Pair / 3
			offset := e.Pair - 3*pairedFace
			newEdge := 3*int32(newFace) + i
			he[newEdge] = Halfedge{Start: e.Start, Pair: 3*faceOld2New[pairedFace] + offset, Prop: e.Prop}
			if len(oldTangent) != 0 {
				tangent[newEdge] = oldTangent[oldEdge]
			}
		}
	}
}

func permuteVec3(in []la.Vec3, new2old []int32) []la.Vec3 {
	out := make([]la.Vec3, len(new2old))
	for i, o := range new2old {
		out[i] = in[o]
	}
	return out
}

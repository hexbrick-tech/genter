package mesh

import (
	"math"
	"slices"

	"github.com/hexbrick-tech/genter/internal/la"
	"github.com/hexbrick-tech/genter/internal/robust"
	"github.com/hexbrick-tech/genter/internal/spatial"
)

// Ported from manifold/src/impl.h and manifold/src/impl.cpp

// Impl is Manifold::Impl: a manifold triangle mesh and what goes with it.
type Impl struct {
	BBox      la.Box
	Epsilon   float64
	Tolerance float64
	NumProp   int
	Status    Error

	VertPos         []la.Vec3
	Halfedge        Halfedges
	Properties      []float64 // NumProp per property vertex
	VertNormal      []la.Vec3
	FaceNormal      []la.Vec3
	HalfedgeTangent []la.Vec4
	MeshRelation    MeshRelation
	Collider        spatial.Collider
}

// NewEmpty returns an empty Impl, as the C++ default constructor.
func NewEmpty() *Impl {
	return &Impl{BBox: la.EmptyBox(), Epsilon: -1, Tolerance: -1, MeshRelation: MeshRelation{OriginalID: -1}}
}

func (m *Impl) IsEmpty() bool { return m.NumTri() == 0 }
func (m *Impl) NumVert() int  { return len(m.VertPos) }
func (m *Impl) NumEdge() int  { return len(m.Halfedge) / 2 }
func (m *Impl) NumTri() int   { return len(m.Halfedge) / 3 }
func (m *Impl) NumPropVert() int {
	if m.NumProp == 0 {
		return m.NumVert()
	}
	return len(m.Properties) / m.NumProp
}

// MakeEmpty clears the mesh and sets its status.
func (m *Impl) MakeEmpty(status Error) {
	m.BBox = la.EmptyBox()
	m.VertPos = nil
	m.Halfedge = nil
	m.VertNormal = nil
	m.FaceNormal = nil
	m.HalfedgeTangent = nil
	m.MeshRelation = MeshRelation{OriginalID: -1}
	m.Collider = spatial.Collider{}
	m.Status = status
}

// AllHaveNormals reports whether every meshID carries normals in
// properties 0..2.
func (m *Impl) AllHaveNormals() bool {
	if len(m.MeshRelation.MeshIDTransform) == 0 {
		return false
	}
	for _, e := range m.MeshRelation.MeshIDTransform {
		if !e.HasNormals {
			return false
		}
	}
	return true
}

// ForVert calls f for each halfedge that starts at the start vertex of
// halfedge, going around it, ending with halfedge itself.
//
// It takes a closure, so keep it out of hot loops; there, unroll it:
//
//	current := halfedge
//	for {
//		current = NextHalfedge(m.Halfedge.Pair(current))
//		...
//		if current == halfedge { break }
//	}
func (m *Impl) ForVert(halfedge int32, f func(int32)) {
	current := halfedge
	for {
		current = NextHalfedge(m.Halfedge.Pair(current))
		f(current)
		if current == halfedge {
			break
		}
	}
}

// Shape is a primitive made by NewShape.
type Shape int

const (
	Tetrahedron Shape = iota
	Cube
	Octahedron
)

// NewShape returns a unit tetrahedron, cube or octahedron, transformed by
// m. The cube is in the first octant; the others are centred on the origin.
func NewShape(shape Shape, transform la.Mat3x4) *Impl {
	var vertPos []la.Vec3
	var triVerts []la.IVec3
	switch shape {
	case Tetrahedron:
		vertPos = []la.Vec3{{-1, -1, 1}, {-1, 1, -1}, {1, -1, -1}, {1, 1, 1}}
		triVerts = []la.IVec3{{2, 0, 1}, {0, 3, 1}, {2, 3, 0}, {3, 2, 1}}
	case Cube:
		vertPos = []la.Vec3{
			{0, 0, 0}, {0, 0, 1}, {0, 1, 0}, {0, 1, 1},
			{1, 0, 0}, {1, 0, 1}, {1, 1, 0}, {1, 1, 1},
		}
		triVerts = []la.IVec3{
			{1, 0, 4}, {2, 4, 0},
			{1, 3, 0}, {3, 1, 5},
			{3, 2, 0}, {3, 7, 2},
			{5, 4, 6}, {5, 1, 4},
			{6, 4, 2}, {7, 6, 2},
			{7, 3, 5}, {7, 5, 6},
		}
	case Octahedron:
		vertPos = []la.Vec3{{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}}
		triVerts = []la.IVec3{
			{0, 2, 4}, {1, 5, 3},
			{2, 1, 4}, {3, 5, 0},
			{1, 3, 4}, {0, 5, 2},
			{3, 0, 4}, {2, 5, 1},
		}
	}
	m := NewEmpty()
	m.VertPos = vertPos
	for i, v := range m.VertPos {
		m.VertPos[i] = transform.MulPoint(v)
	}
	m.CreateHalfedges(triVerts, nil)
	m.InitializeOriginal()
	m.CalculateBBox()
	m.SetEpsilon(-1, false)
	m.SortGeometry()
	m.SetNormalsAndCoplanar()
	return m
}

// FromMeshGL builds an Impl from a MeshGL. A mesh that is not an oriented
// 2-manifold, or is malformed, gives an empty Impl with its Status set.
func FromMeshGL[P Precision, I Index](meshGL *MeshGLP[P, I]) *Impl {
	m := NewEmpty()
	if meshGL.NumProp < 3 {
		m.MakeEmpty(MissingPositionProperties)
		return m
	}
	numVert := meshGL.NumVert()
	numTri := meshGL.NumTri()
	if numVert == 0 && numTri == 0 {
		m.MakeEmpty(NoError)
		return m
	}
	if numVert < 4 || numTri < 4 {
		m.MakeEmpty(NotManifold)
		return m
	}
	if len(meshGL.MergeFromVert) != len(meshGL.MergeToVert) {
		m.MakeEmpty(MergeVectorsDifferentLengths)
		return m
	}
	if len(meshGL.RunTransform) != 0 && 12*len(meshGL.RunOriginalID) != len(meshGL.RunTransform) {
		m.MakeEmpty(TransformWrongLength)
		return m
	}
	if len(meshGL.RunOriginalID) != 0 && len(meshGL.RunIndex) != 0 &&
		len(meshGL.RunOriginalID)+1 != len(meshGL.RunIndex) &&
		len(meshGL.RunOriginalID) != len(meshGL.RunIndex) {
		m.MakeEmpty(RunIndexWrongLength)
		return m
	}
	if len(meshGL.FaceID) != 0 && len(meshGL.FaceID) != numTri {
		m.MakeEmpty(FaceIDWrongLength)
		return m
	}
	if len(meshGL.HalfedgeTangent) != 0 && len(meshGL.HalfedgeTangent) < 4*len(meshGL.TriVerts) {
		m.MakeEmpty(InvalidConstruction)
		return m
	}
	for _, x := range meshGL.VertProperties {
		if !la.IsFinite(float64(x)) {
			m.MakeEmpty(NonFiniteVertex)
			return m
		}
	}
	for _, x := range meshGL.RunTransform {
		if !la.IsFinite(float64(x)) {
			m.MakeEmpty(InvalidConstruction)
			return m
		}
	}
	for _, x := range meshGL.HalfedgeTangent {
		if !la.IsFinite(float64(x)) {
			m.MakeEmpty(InvalidConstruction)
			return m
		}
	}

	var prop2vert []int32
	if len(meshGL.MergeFromVert) != 0 {
		prop2vert = make([]int32, numVert)
		for i := range prop2vert {
			prop2vert[i] = int32(i)
		}
		for i, from := range meshGL.MergeFromVert {
			to := meshGL.MergeToVert[i]
			if uint64(from) >= uint64(numVert) || uint64(to) >= uint64(numVert) {
				m.MakeEmpty(MergeIndexOutOfBounds)
				return m
			}
			prop2vert[from] = int32(to)
		}
	}

	stride := int(meshGL.NumProp)
	numProp := stride - 3
	m.NumProp = numProp
	m.Properties = make([]float64, numVert*numProp)
	m.Tolerance = float64(meshGL.Tolerance)
	// This has unreferenced duplicate positions, which
	// RemoveUnreferencedVerts removes.
	m.VertPos = make([]la.Vec3, numVert)
	vp := meshGL.VertProperties
	for i := range numVert {
		o := stride * i
		m.VertPos[i] = la.Vec3{float64(vp[o]), float64(vp[o+1]), float64(vp[o+2])}
		for j := range numProp {
			m.Properties[i*numProp+j] = float64(vp[o+3+j])
		}
	}

	m.HalfedgeTangent = make([]la.Vec4, len(meshGL.HalfedgeTangent)/4)
	for i := range m.HalfedgeTangent {
		t := meshGL.HalfedgeTangent[4*i:]
		m.HalfedgeTangent[i] = la.Vec4{float64(t[0]), float64(t[1]), float64(t[2]), float64(t[3])}
	}

	triRef := make([]TriRef, numTri)

	runEnd := uint64(len(meshGL.TriVerts))
	runIndex := make([]uint64, len(meshGL.RunIndex), len(meshGL.RunIndex)+1)
	for i, r := range meshGL.RunIndex {
		runIndex[i] = uint64(r)
	}
	switch {
	case len(runIndex) == 0:
		runIndex = []uint64{0, runEnd}
	case len(runIndex) == len(meshGL.RunOriginalID):
		runIndex = append(runIndex, runEnd)
	case len(runIndex) == 1:
		runIndex = append(runIndex, runEnd)
	}

	numRun := max(1, len(meshGL.RunOriginalID))
	startID := int32(ReserveIDs(uint32(numRun)))
	runOriginalID := meshGL.RunOriginalID
	if len(runOriginalID) == 0 {
		runOriginalID = []uint32{uint32(startID)}
	}

	nRun := len(runOriginalID)
	if len(runIndex) < nRun+1 || runIndex[0] != 0 || runIndex[nRun] != runEnd ||
		!slices.IsSorted(runIndex[:nRun+1]) {
		m.MakeEmpty(RunIndexWrongLength)
		return m
	}
	for i := range nRun {
		meshID := startID + int32(i)
		originalID := int32(runOriginalID[i])
		backside := meshGL.Backside(i)
		// Defensively require numProp >= 3, so that a run flagged with
		// normals on a MeshGL too small does not read past the properties.
		runHasN := meshGL.HasNormals(i) && numProp >= 3
		for tri := runIndex[i] / 3; tri < runIndex[i+1]/3; tri++ {
			faceID := int32(-1)
			if len(meshGL.FaceID) != 0 {
				faceID = int32(meshGL.FaceID[tri])
			}
			triRef[tri] = TriRef{MeshID: meshID, OriginalID: originalID, FaceID: faceID, CoplanarID: int32(tri)}
		}
		rel := Relation{OriginalID: originalID, Transform: la.Identity3x4, HasNormals: runHasN}
		if len(meshGL.RunTransform) != 0 {
			rel.Transform = meshGL.GetRunTransform(i)
			rel.BackSide = backside
		}
		m.MeshRelation.MeshIDTransform.Set(meshID, rel)
	}

	triProp := make([]la.IVec3, 0, numTri)
	var triVert []la.IVec3
	needsPropMap := numProp > 0 && prop2vert != nil
	if needsPropMap {
		triVert = make([]la.IVec3, 0, numTri)
	}
	m.MeshRelation.TriRef = make([]TriRef, 0, numTri)
	for i := range numTri {
		var triP, triV la.IVec3
		for j := range 3 {
			vert := uint64(meshGL.TriVerts[3*i+j])
			if vert >= uint64(numVert) {
				m.MakeEmpty(VertexOutOfBounds)
				return m
			}
			triP[j] = int32(vert)
			if prop2vert == nil {
				triV[j] = int32(vert)
			} else {
				triV[j] = prop2vert[vert]
			}
		}
		if triV[0] != triV[1] && triV[1] != triV[2] && triV[2] != triV[0] {
			if needsPropMap {
				triProp = append(triProp, triP)
				triVert = append(triVert, triV)
			} else {
				triProp = append(triProp, triV)
			}
			m.MeshRelation.TriRef = append(m.MeshRelation.TriRef, triRef[i])
		}
	}

	m.CreateHalfedges(triProp, triVert)
	if !m.IsManifold() {
		m.MakeEmpty(NotManifold)
		return m
	}

	m.CalculateBBox()
	m.SetEpsilon(-1, isFloat32[P]())

	// Pinched verts must be split before computing vertex normals, which
	// does not work with them.
	m.CleanupTopology()
	m.DedupePropVerts()
	m.SetNormalsAndCoplanar()
	m.RemoveDegenerates(0)
	m.RemoveUnreferencedVerts()
	m.SortGeometry()

	if !m.IsFinite() {
		m.MakeEmpty(NonFiniteVertex)
		return m
	}
	// A Manifold made from an input mesh is never an original: the input is.
	m.MeshRelation.OriginalID = -1
	return m
}

// RemoveUnreferencedVerts marks the vertices that no halfedge starts at
// with NaN, for SortVerts to remove.
func (m *Impl) RemoveUnreferencedVerts() {
	keep := make([]bool, m.NumVert())
	for _, h := range m.Halfedge {
		if h.Start >= 0 {
			keep[h.Start] = true
		}
	}
	for v, k := range keep {
		if !k {
			m.VertPos[v] = la.NaN3()
		}
	}
}

// InitializeOriginal makes this mesh an original: one new meshID for all
// of its triangles.
func (m *Impl) InitializeOriginal() {
	meshID := int32(ReserveIDs(1))
	m.MeshRelation.OriginalID = meshID
	numTri := m.NumTri()
	old := m.MeshRelation.TriRef
	triRef := make([]TriRef, numTri)
	for tri := range triRef {
		coplanar := int32(0)
		if tri < len(old) {
			coplanar = old[tri].CoplanarID
		}
		triRef[tri] = TriRef{MeshID: meshID, OriginalID: meshID, FaceID: -1, CoplanarID: coplanar}
	}
	m.MeshRelation.TriRef = triRef
	// Keep the AND over the old Relations, so that AsOriginal keeps it.
	hadNormals := m.AllHaveNormals()
	m.MeshRelation.MeshIDTransform = Relations{{meshID, Relation{OriginalID: meshID, Transform: la.Identity3x4, HasNormals: hadNormals}}}
}

type triPriority struct {
	area2 float64
	tri   int32
}

// SetNormalsAndCoplanar computes the face normals and groups coplanar
// neighbours, largest triangle first, under a shared CoplanarID; then the
// vertex normals.
func (m *Impl) SetNormalsAndCoplanar() {
	numTri := m.NumTri()
	m.FaceNormal = resizeVec3(m.FaceNormal, numTri)
	triRef := m.MeshRelation.TriRef
	he := m.Halfedge
	pri := make([]triPriority, numTri)
	for tri := range int32(numTri) {
		triRef[tri].CoplanarID = -1
		if he.Start(3*tri) < 0 {
			pri[tri] = triPriority{0, tri}
			continue
		}
		v := m.VertPos[he.Start(3*tri)]
		n := la.Cross(m.VertPos[he.End(3*tri)].Sub(v), m.VertPos[he.End(3*tri+1)].Sub(v))
		m.FaceNormal[tri] = la.Normalize(n)
		if math.IsNaN(m.FaceNormal[tri].X) {
			m.FaceNormal[tri] = la.Vec3{0, 0, 1}
		}
		pri[tri] = triPriority{la.Length2(n), tri}
	}

	slices.SortStableFunc(pri, func(a, b triPriority) int {
		switch {
		case a.area2 > b.area2:
			return -1
		case b.area2 > a.area2:
			return 1
		}
		return 0
	})

	var interior []int32
	for _, tp := range pri {
		if triRef[tp.tri].CoplanarID >= 0 {
			continue
		}
		triRef[tp.tri].CoplanarID = tp.tri
		if he.Start(3*tp.tri) < 0 {
			continue
		}
		base := m.VertPos[he.Start(3*tp.tri)]
		normal := m.FaceNormal[tp.tri]
		interior = append(interior[:0], 3*tp.tri, 3*tp.tri+1, 3*tp.tri+2)
		for len(interior) > 0 {
			h := NextHalfedge(he.Pair(interior[len(interior)-1]))
			interior = interior[:len(interior)-1]
			if triRef[h/3].CoplanarID >= 0 {
				continue
			}
			v := m.VertPos[he.End(h)]
			if math.Abs(la.Dot(v.Sub(base), normal)) < m.Tolerance {
				tri := h / 3
				triRef[tri].CoplanarID = tp.tri
				m.FaceNormal[tri] = normal

				if len(interior) == 0 || h != he.Pair(interior[len(interior)-1]) {
					interior = append(interior, h)
				} else {
					interior = interior[:len(interior)-1]
				}
				interior = append(interior, NextHalfedge(h))
			}
		}
	}
	m.CalculateVertNormals()
}

// DedupePropVerts makes halfedges share a property vertex where the two
// sides of an edge have exactly the same properties at the same vertex.
// CompactProps then removes the ones no longer referenced.
func (m *Impl) DedupePropVerts() {
	numProp := m.NumProp
	if numProp == 0 {
		return
	}
	he := m.Halfedge
	triRef := m.MeshRelation.TriRef
	vert2vert := make([][2]int32, len(he))
	for edgeIdx := range int32(len(he)) {
		vert2vert[edgeIdx] = [2]int32{-1, -1}
		pair := he.Pair(edgeIdx)
		if pair < 0 {
			continue
		}
		if triRef[edgeIdx/3].MeshID != triRef[pair/3].MeshID {
			continue
		}
		prop0 := int(he.Prop(edgeIdx))
		prop1 := int(he.Prop(NextHalfedge(pair)))
		propEqual := true
		for p := range numProp {
			if m.Properties[numProp*prop0+p] != m.Properties[numProp*prop1+p] {
				propEqual = false
				break
			}
		}
		if propEqual {
			vert2vert[edgeIdx] = [2]int32{int32(prop0), int32(prop1)}
		}
	}

	numPropVert := m.NumPropVert()
	vertLabels, numLabels := getLabels(vert2vert, numPropVert)

	label2vert := make([]int32, numLabels)
	for v := range numPropVert {
		label2vert[vertLabels[v]] = int32(v)
	}
	for i := range he {
		he[i].Prop = label2vert[vertLabels[he[i].Prop]]
	}
}

func getLabels(edges [][2]int32, numNodes int) ([]int32, int) {
	uf := newDisjointSets(numNodes)
	for _, e := range edges {
		if e[0] == -1 || e[1] == -1 {
			continue
		}
		uf.unite(uint32(e[0]), uint32(e[1]))
	}
	return uf.connectedComponents()
}

type createHalfedge struct {
	startVert, endVert, propVert int32
}

// CreateHalfedges builds Halfedge from triangles. With triVert nil, the
// triangles in triProp give both the vertex and the property vertex of
// each corner; otherwise triProp gives the property vertices and triVert
// the vertices.
//
// Pairs of opposed triangles (the same three vertices, facing each other)
// are removed; this may strand vertices, which RemoveUnreferencedVerts and
// SortGeometry remove later.
func (m *Impl) CreateHalfedges(triProp, triVert []la.IVec3) {
	numTri := len(triProp)
	numHalfedge := 3 * numTri
	halfedge := make([]createHalfedge, numHalfedge)

	// Sort the halfedges by (backward first, smaller vertex, larger vertex),
	// stably. The C++ switches to a bucketed sort for large vertex counts,
	// which gives the same order.
	edge := make([]uint64, numHalfedge)
	for tri := range numTri {
		props := triProp[tri]
		for i := range 3 {
			j := (i + 1) % 3
			e := 3*tri + i
			var v0, v1 int32
			if triVert == nil {
				v0, v1 = props[i], props[j]
			} else {
				v0, v1 = triVert[tri][i], triVert[tri][j]
			}
			halfedge[e] = createHalfedge{v0, v1, props[i]}
			var fwd uint64
			if v0 < v1 {
				fwd = 1
			}
			edge[e] = fwd<<63 | uint64(min(v0, v1))<<32 | uint64(max(v0, v1))
		}
	}
	ids := make([]int32, numHalfedge)
	for i := range ids {
		ids[i] = int32(i)
	}
	slices.SortFunc(ids, func(a, b int32) int {
		switch {
		case edge[a] < edge[b]:
			return -1
		case edge[a] > edge[b]:
			return 1
		}
		return int(a - b)
	})

	// Mark opposed triangles for removal.
	numEdge := numHalfedge / 2
	removed := make([]bool, numHalfedge)

	body := func(i, consecutiveStart, segmentEnd int) int {
		pair0 := ids[i]
		h0 := halfedge[pair0]
		k := consecutiveStart + numEdge
		for {
			pair1 := ids[k]
			h1 := halfedge[pair1]
			if h0.startVert != h1.endVert || h0.endVert != h1.startVert {
				break
			}
			if !removed[pair1] && halfedge[NextHalfedge(pair0)].endVert == halfedge[NextHalfedge(pair1)].endVert {
				removed[pair0] = true
				removed[pair1] = true
				if i+numEdge != k {
					// Reorder so that the remaining edges pair up, keeping
					// their relative (triangle) order; the removed ones stay
					// in place.
					dir := -1
					if i+numEdge < k {
						dir = 1
					}
					a := k
					b := k + dir
					inRange := func() bool {
						if dir > 0 {
							return a >= i+numEdge
						}
						return a <= i+numEdge
					}
					for {
						for {
							a -= dir
							if !(inRange() && removed[ids[a]]) {
								break
							}
						}
						if !inRange() {
							break
						}
						for {
							b -= dir
							if !(removed[ids[b]] && b != k) {
								break
							}
						}
						ids[b] = ids[a]
					}
					ids[i+numEdge] = pair1
				}
				break
			}
			k++
			if k >= segmentEnd+numEdge {
				break
			}
		}
		if i+1 == segmentEnd {
			return consecutiveStart
		}
		h1 := halfedge[ids[i+1]]
		if h1.startVert == h0.startVert && h1.endVert == h0.endVert {
			return consecutiveStart
		}
		return i + 1
	}

	consecutiveStart := 0
	for i := range numEdge {
		consecutiveStart = body(i, consecutiveStart, numEdge)
	}

	m.Halfedge = make(Halfedges, numHalfedge)
	he := m.Halfedge
	// With an odd number of halfedges (degenerate triangles were dropped
	// from the input) the last one sorted has no pair: IsManifold then
	// rejects the mesh.
	if numHalfedge%2 != 0 {
		leftover := ids[numHalfedge-1]
		he[leftover] = Halfedge{Start: halfedge[leftover].startVert, Pair: -1, Prop: halfedge[leftover].propVert}
	}
	for i := range numEdge {
		pair0 := ids[i]
		pair1 := ids[i+numEdge]
		if !removed[pair0] {
			he[pair0] = Halfedge{Start: halfedge[pair0].startVert, Pair: pair1, Prop: halfedge[pair0].propVert}
			he[pair1] = Halfedge{Start: halfedge[pair1].startVert, Pair: pair0, Prop: halfedge[pair1].propVert}
		} else {
			he[pair0] = Halfedge{Start: -1, Pair: -1, Prop: 0}
			he[pair1] = Halfedge{Start: -1, Pair: -1, Prop: 0}
		}
	}
}

// SetEpsilon sets epsilon from the bounding box, at least minEpsilon, and
// raises the tolerance to it (or to float precision, with useSingle).
func (m *Impl) SetEpsilon(minEpsilon float64, useSingle bool) {
	m.Epsilon = MaxEpsilon(minEpsilon, m.BBox)
	minTol := m.Epsilon
	if useSingle {
		minTol = la.StdMax(minTol, float64(la.FloatEpsilon*m.BBox.Scale()))
	}
	m.Tolerance = la.StdMax(m.Tolerance, minTol)
}

// MaxEpsilon is the epsilon of a mesh with bBox: at least minEpsilon, or
// -1 if that is not finite (shared.h).
func MaxEpsilon(minEpsilon float64, bBox la.Box) float64 {
	epsilon := la.StdMax(minEpsilon, float64(la.Precision*bBox.Scale()))
	if la.IsFinite(epsilon) {
		return epsilon
	}
	return -1
}

// CalculateVertNormals computes the angle-weighted pseudo-normal of each
// vertex from the face normals.
func (m *Impl) CalculateVertNormals() {
	numVert := m.NumVert()
	m.VertNormal = resizeVec3(m.VertNormal, numVert)
	he := m.Halfedge
	const none = math.MaxInt32
	vertHalfedge := make([]int32, numVert)
	for v := range vertHalfedge {
		vertHalfedge[v] = none
	}
	for i := range int32(len(he)) {
		v := he.Start(i)
		if v < 0 {
			continue
		}
		if i < vertHalfedge[v] {
			vertHalfedge[v] = i
		}
	}
	// The angle at the start of each halfedge, in its triangle, or -1 for a
	// degenerate triangle, which is left out of the normal. The C++ computes
	// each while walking round the vert, normalizing each edge twice; here
	// they are computed triangle by triangle, the same values.
	phi := make([]float64, len(he))
	for tri := range int32(len(he) / 3) {
		e := 3 * tri
		v0, v1, v2 := he.Start(e), he.Start(e+1), he.Start(e+2)
		if v0 < 0 || v1 < 0 || v2 < 0 {
			continue // removed: not reached from any vert
		}
		p0, p1, p2 := m.VertPos[v0], m.VertPos[v1], m.VertPos[v2]
		// d[i] is the direction of halfedge e+i
		d := [3]la.Vec3{la.Normalize(p1.Sub(p0)), la.Normalize(p2.Sub(p1)), la.Normalize(p0.Sub(p2))}
		for i := range 3 {
			// at the start of halfedge e+i, between it and the one before
			currEdge, prevEdge := d[i], d[(i+2)%3]
			a := -1.0
			if la.IsFinite(currEdge.X) && la.IsFinite(prevEdge.X) {
				dot := -la.Dot(prevEdge, currEdge)
				switch {
				case dot >= 1:
					a = 0
				case dot <= -1:
					a = la.Pi
				default:
					a = robust.Acos(dot)
				}
			}
			phi[e+int32(i)] = a
		}
	}
	for vert := range numVert {
		firstEdge := vertHalfedge[vert]
		if firstEdge == none { // not referenced
			m.VertNormal[vert] = la.Vec3{}
			continue
		}
		var normal la.Vec3
		edge := firstEdge
		for {
			edge = NextHalfedge(he.Pair(edge))
			if a := phi[edge]; a >= 0 {
				normal = normal.Add(m.FaceNormal[edge/3].Scale(a))
			}
			if edge == firstEdge {
				break
			}
		}
		m.VertNormal[vert] = la.SafeNormalize(normal)
	}
}

func resizeVec3(s []la.Vec3, n int) []la.Vec3 {
	if cap(s) >= n {
		old := len(s)
		s = s[:n]
		if n > old {
			clear(s[old:])
		}
		return s
	}
	return append(s, make([]la.Vec3, n-len(s))...)
}

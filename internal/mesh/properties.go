package mesh

import (
	"cmp"
	"math"
	"slices"

	"github.com/hexbrick-tech/genter/internal/la"
	"github.com/hexbrick-tech/genter/internal/robust"
)

// Ported from manifold/src/properties.cpp

// IsManifold reports whether this is an oriented even manifold and the
// halfedges are consistent.
func (m *Impl) IsManifold() bool {
	he := m.Halfedge
	if len(he) == 0 {
		return true
	}
	if len(he)%3 != 0 {
		return false
	}
	for edge := range int32(len(he)) {
		start := he.Start(edge)
		end := he.End(edge)
		pair := he.Pair(edge)
		if start == -1 && end == -1 && pair == -1 {
			continue
		}
		if he.Start(NextHalfedge(edge)) == -1 || he.Start(NextHalfedge(NextHalfedge(edge))) == -1 {
			return false
		}
		if pair == -1 {
			return false
		}
		if he.Pair(pair) != edge || start == end || start != he.End(pair) || end != he.Start(pair) {
			return false
		}
	}
	return true
}

// Is2Manifold reports whether this is an oriented 2-manifold: also, no two
// halfedges join the same two vertices in the same direction.
func (m *Impl) Is2Manifold() bool {
	if len(m.Halfedge) == 0 {
		return true
	}
	if !m.IsManifold() {
		return false
	}
	he := make([]FullHalfedge, len(m.Halfedge))
	for i := range he {
		he[i] = m.Halfedge.Get(int32(i))
	}
	slices.SortStableFunc(he, func(a, b FullHalfedge) int {
		if c := cmp.Compare(a.StartVert, b.StartVert); c != 0 {
			return c
		}
		return cmp.Compare(a.EndVert, b.EndVert)
	})
	for edge := 0; edge < 2*m.NumEdge()-1; edge++ {
		h := he[edge]
		if h.StartVert == -1 && h.EndVert == -1 && h.PairedHalfedge == -1 {
			continue
		}
		if h.StartVert == he[edge+1].StartVert && h.EndVert == he[edge+1].EndVert {
			return false
		}
	}
	return true
}

// MatchesTriNormals reports whether every triangle is counter-clockwise
// about its face normal.
func (m *Impl) MatchesTriNormals() bool {
	he := m.Halfedge
	if len(he) == 0 || len(m.FaceNormal) != m.NumTri() {
		return true
	}
	for face := range int32(m.NumTri()) {
		if he.Pair(3*face) < 0 {
			continue
		}
		projection := robust.GetAxisAlignedProjection(m.FaceNormal[face])
		var v [3]la.Vec2
		hi := math.Inf(-1)
		lo := math.Inf(1)
		finite := true
		for i := range int32(3) {
			p := m.VertPos[he.Start(3*face+i)]
			v[i] = projection.MulVec3(p)
			d := la.Dot(p, m.FaceNormal[face])
			if !la.IsFinite(d) {
				finite = false
				break
			}
			hi = la.StdMax(hi, d)
			lo = la.StdMin(lo, d)
		}
		if !finite {
			continue
		}
		if hi-lo > 2*m.Tolerance {
			return false
		}
		if robust.CCW(v[0], v[1], v[2], m.Epsilon*2) < 0 {
			return false
		}
	}
	return true
}

// NumDegenerateTris counts the triangles that are colinear within
// tolerance.
func (m *Impl) NumDegenerateTris() int {
	he := m.Halfedge
	if len(he) == 0 || len(m.FaceNormal) != m.NumTri() {
		return 1 // as the C++, which returns true
	}
	count := 0
	for face := range int32(m.NumTri()) {
		if he.Pair(3*face) < 0 {
			count++
			continue
		}
		projection := robust.GetAxisAlignedProjection(m.FaceNormal[face])
		var v [3]la.Vec2
		for i := range int32(3) {
			v[i] = projection.MulVec3(m.VertPos[he.Start(3*face+i)])
		}
		if robust.CCW(v[0], v[1], v[2], m.Tolerance/2) == 0 {
			count++
		}
	}
	return count
}

// Volume is the signed volume, by Kahan summation over the triangles.
func (m *Impl) Volume() float64 {
	if m.IsEmpty() {
		return 0
	}
	he := m.Halfedge
	value, compensation := 0.0, 0.0
	for tri := range int32(m.NumTri()) {
		v := m.VertPos[he.Start(3*tri)]
		crossP := la.Cross(m.VertPos[he.Start(3*tri+1)].Sub(v), m.VertPos[he.Start(3*tri+2)].Sub(v))
		value1 := float64(la.Dot(crossP, v) / 6.0)
		t := value + value1
		compensation += (value - t) + value1
		value = t
	}
	return value + compensation
}

// SurfaceArea is the surface area, by Kahan summation over the triangles.
func (m *Impl) SurfaceArea() float64 {
	if m.IsEmpty() {
		return 0
	}
	he := m.Halfedge
	value, compensation := 0.0, 0.0
	for tri := range int32(m.NumTri()) {
		v := m.VertPos[he.Start(3*tri)]
		value1 := float64(la.Length(la.Cross(m.VertPos[he.Start(3*tri+1)].Sub(v), m.VertPos[he.Start(3*tri+2)].Sub(v))) / 2.0)
		t := value + value1
		compensation += (value - t) + value1
		value = t
	}
	return value + compensation
}

// CalculateBBox sets the bounding box of the vertices, ignoring NaNs. A
// mesh with no finite vertex is made empty.
func (m *Impl) CalculateBBox() {
	inf := math.Inf(1)
	lo := la.Splat3(inf)
	for _, b := range m.VertPos {
		if math.IsNaN(lo[0]) {
			lo = b
			continue
		}
		if math.IsNaN(b[0]) {
			continue
		}
		lo = la.Min(lo, b)
	}
	hi := la.Splat3(-inf)
	for _, b := range m.VertPos {
		if math.IsNaN(hi[0]) {
			hi = b
			continue
		}
		if math.IsNaN(b[0]) {
			continue
		}
		hi = la.Max(hi, b)
	}
	m.BBox = la.Box{Min: lo, Max: hi}
	if !m.BBox.IsFinite() {
		// decimated out of existence
		m.MakeEmpty(NoError)
	}
}

// IsFinite reports whether every vertex is finite.
func (m *Impl) IsFinite() bool {
	for _, v := range m.VertPos {
		if !la.AllFinite(v) {
			return false
		}
	}
	return true
}

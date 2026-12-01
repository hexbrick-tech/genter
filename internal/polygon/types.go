// Package polygon triangulates polygons: the faces a Boolean leaves behind,
// projected to 2D, become triangles.
package polygon

import (
	"math"

	"github.com/hexbrick-tech/genter/internal/la"
)

// Ported from manifold/include/manifold/polygon.h, manifold/src/polygon_internal.h
// and Rect from manifold/include/manifold/common.h

// PolyVert is a polygon vertex: its 2D position and an index into another
// vertex array.
type PolyVert struct {
	Pos la.Vec2
	Idx int32
}

// SimplePolygonIdx is one contour, wound CCW; the last point connects to
// the first.
type SimplePolygonIdx []PolyVert

// PolygonsIdx is a set of contours: polygons and their holes, in any order.
type PolygonsIdx []SimplePolygonIdx

// Halfedge is the C++ value-style Halfedge, with its end vertex.
type Halfedge struct {
	StartVert, EndVert, PairedHalfedge, PropVert int32
}

// HalfedgeTriangulation is a triangulation as halfedges: first the contour
// halfedges (each opposite a filled contour edge), then three per triangle.
type HalfedgeTriangulation struct {
	Halfedges  []Halfedge
	ContourEnd int
	Epsilon    float64

	edge2halfedge map[uint64][]int32
}

func newHalfedgeTriangulation() HalfedgeTriangulation {
	return HalfedgeTriangulation{Epsilon: -1, edge2halfedge: map[uint64][]int32{}}
}

// AddContours adds the exterior halfedges of the contours.
func (t *HalfedgeTriangulation) AddContours(polys PolygonsIdx) {
	n := 0
	for _, poly := range polys {
		n += len(poly)
	}
	t.Halfedges = growHalfedges(t.Halfedges, n)
	for _, poly := range polys {
		for i := range poly {
			start := poly[i].Idx
			j := i + 1
			if j == len(poly) {
				j = 0
			}
			end := poly[j].Idx
			// the exterior contour halfedge, opposite the filled contour
			t.addHalfedge(end, start)
		}
	}
	t.ContourEnd = len(t.Halfedges)
}

func growHalfedges(s []Halfedge, n int) []Halfedge {
	if cap(s)-len(s) < n {
		s2 := make([]Halfedge, len(s), len(s)+n)
		copy(s2, s)
		return s2
	}
	return s
}

// ReserveTriangles makes room for numTri triangles.
func (t *HalfedgeTriangulation) ReserveTriangles(numTri int) {
	want := t.ContourEnd + 3*numTri
	if want > len(t.Halfedges) {
		t.Halfedges = growHalfedges(t.Halfedges, want-len(t.Halfedges))
	}
}

// AddTriangle adds the triangle (first, second, third).
func (t *HalfedgeTriangulation) AddTriangle(first, second, third int32) {
	t.addHalfedge(first, second)
	t.addHalfedge(second, third)
	t.addHalfedge(third, first)
}

// NumTri is the number of triangles.
func (t *HalfedgeTriangulation) NumTri() int { return (len(t.Halfedges) - t.ContourEnd) / 3 }

// Triangles lists the triangles by their vertex indices.
func (t *HalfedgeTriangulation) Triangles() []la.IVec3 {
	tris := make([]la.IVec3, 0, t.NumTri())
	for e := t.ContourEnd; e < len(t.Halfedges); e += 3 {
		tris = append(tris, la.IVec3{t.Halfedges[e].StartVert, t.Halfedges[e+1].StartVert, t.Halfedges[e+2].StartVert})
	}
	return tris
}

// Finalize drops the pairing index.
func (t *HalfedgeTriangulation) Finalize() { t.edge2halfedge = nil }

func edgeKey(start, end int32) uint64 { return uint64(uint32(start))<<32 | uint64(uint32(end)) }

func (t *HalfedgeTriangulation) addHalfedge(start, end int32) {
	halfedge := int32(len(t.Halfedges))
	data := Halfedge{start, end, -1, -1}
	rkey := edgeKey(end, start)
	if reverse := t.edge2halfedge[rkey]; len(reverse) > 0 {
		data.PairedHalfedge = reverse[len(reverse)-1]
		t.Halfedges[data.PairedHalfedge].PairedHalfedge = halfedge
		reverse = reverse[:len(reverse)-1]
		if len(reverse) == 0 {
			delete(t.edge2halfedge, rkey)
		} else {
			t.edge2halfedge[rkey] = reverse
		}
	} else {
		key := edgeKey(start, end)
		t.edge2halfedge[key] = append(t.edge2halfedge[key], halfedge)
	}
	t.Halfedges = append(t.Halfedges, data)
}

// Rect is an axis-aligned 2D box; the zero-area empty Rect has Min = +Inf
// and Max = -Inf.
type Rect struct {
	Min, Max la.Vec2
}

// EmptyRect contains nothing.
func EmptyRect() Rect {
	inf := math.Inf(1)
	return Rect{la.Vec2{inf, inf}, la.Vec2{-inf, -inf}}
}

// NewRect is the Rect spanning a and b.
func NewRect(a, b la.Vec2) Rect {
	return Rect{la.Vec2{la.MinF(a[0], b[0]), la.MinF(a[1], b[1])}, la.Vec2{la.MaxF(a[0], b[0]), la.MaxF(a[1], b[1])}}
}

// Size is Max - Min.
func (r Rect) Size() la.Vec2 { return r.Max.Sub(r.Min) }

// Scale is the largest absolute coordinate of any point inside.
func (r Rect) Scale() float64 {
	ax := la.MaxF(math.Abs(r.Min[0]), math.Abs(r.Max[0]))
	ay := la.MaxF(math.Abs(r.Min[1]), math.Abs(r.Max[1]))
	return la.MaxF(ax, ay)
}

// Contains reports whether p is inside, boundary included.
func (r Rect) Contains(p la.Vec2) bool {
	return p[0] >= r.Min[0] && p[1] >= r.Min[1] && r.Max[0] >= p[0] && r.Max[1] >= p[1]
}

// DoesOverlap reports whether the two Rects touch.
func (r Rect) DoesOverlap(o Rect) bool {
	return r.Min[0] <= o.Max[0] && r.Min[1] <= o.Max[1] && r.Max[0] >= o.Min[0] && r.Max[1] >= o.Min[1]
}

// Union grows r to contain p.
func (r *Rect) Union(p la.Vec2) {
	r.Min = la.Vec2{la.MinF(r.Min[0], p[0]), la.MinF(r.Min[1], p[1])}
	r.Max = la.Vec2{la.MaxF(r.Max[0], p[0]), la.MaxF(r.Max[1], p[1])}
}

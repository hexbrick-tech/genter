// Package mesh holds Manifold's Impl: the halfedge mesh, its construction
// from MeshGL, the topology cleanup that makes it valid, and (later) the
// Boolean that combines two of them.
package mesh

import (
	"slices"
	"sync/atomic"

	"github.com/hexbrick-tech/genter/internal/la"
)

// Ported from manifold/src/shared.h (Halfedge, Halfedges, TriRef, TmpEdge)

// Halfedge is one directed edge of a triangle. The three of triangle t are
// at 3t, 3t+1 and 3t+2, in order, so that a halfedge's end vertex is the
// start of the next one (End). A removed halfedge has Start == -1 and
// Pair == -1.
type Halfedge struct {
	Start int32 // start vertex
	Pair  int32 // the opposite halfedge
	Prop  int32 // property vertex at Start
}

// NextHalfedge is the next halfedge around the same triangle.
func NextHalfedge(current int32) int32 {
	if current%3 == 2 {
		return current - 2
	}
	return current + 1
}

// PrevHalfedge is the previous halfedge around the same triangle.
func PrevHalfedge(current int32) int32 {
	if current%3 == 0 {
		return current + 2
	}
	return current - 1
}

// Halfedges is the halfedge array of a mesh.
type Halfedges []Halfedge

// Start is the start vertex of halfedge i.
func (h Halfedges) Start(i int32) int32 { return h[i].Start }

// End is the end vertex of halfedge i: the start of the next one.
func (h Halfedges) End(i int32) int32 { return h[NextHalfedge(i)].Start }

// Pair is the halfedge opposite i.
func (h Halfedges) Pair(i int32) int32 { return h[i].Pair }

// Prop is the property vertex at the start of i.
func (h Halfedges) Prop(i int32) int32 { return h[i].Prop }

// SetEnd sets the end vertex of i, which is the start of the next one.
func (h Halfedges) SetEnd(i, vert int32) { h[NextHalfedge(i)].Start = vert }

// IsForward reports whether i runs from the lower vertex index to the higher.
func (h Halfedges) IsForward(i int32) bool { return h.Start(i) < h.End(i) }

// FullHalfedge is a Halfedge with its end vertex, as the C++ Halfedge.
type FullHalfedge struct {
	StartVert, EndVert, PairedHalfedge, PropVert int32
}

// Get returns i with its end vertex.
func (h Halfedges) Get(i int32) FullHalfedge {
	return FullHalfedge{h.Start(i), h.End(i), h.Pair(i), h.Prop(i)}
}

// TriRef records where a triangle came from.
type TriRef struct {
	// MeshID is the unique ID of the mesh instance this triangle came from.
	// Triangles with the same MeshID and CoplanarID are coplanar and came
	// from the same face.
	MeshID int32
	// OriginalID is the OriginalID of the mesh this triangle came from.
	OriginalID int32
	// FaceID is the MeshGL faceID given as input, passed along unchanged, or
	// -1.
	FaceID int32
	// CoplanarID is shared by coplanar triangles: at first a triangle index,
	// which after a Boolean may no longer be in this mesh.
	CoplanarID int32
}

// SameFace reports whether the two triangles come from the same face.
func (r TriRef) SameFace(o TriRef) bool {
	return r.MeshID == o.MeshID && r.CoplanarID == o.CoplanarID && r.FaceID == o.FaceID
}

// Ported from manifold/src/impl.h (Relation, MeshRelationD)

// Relation ties a meshID to the original mesh and transform it came from.
type Relation struct {
	OriginalID int32
	Transform  la.Mat3x4
	BackSide   bool
	// HasNormals: properties 0..2 of this meshID hold world-frame vertex
	// normals.
	HasNormals bool
}

func defaultRelation() Relation {
	return Relation{OriginalID: -1, Transform: la.Identity3x4}
}

// RelationEntry is one meshID and its Relation.
type RelationEntry struct {
	MeshID int32
	Relation
}

// Relations is the C++ std::map<int, Relation>: kept sorted by MeshID, so
// that iteration is in key order.
type Relations []RelationEntry

func (rs Relations) find(meshID int32) (int, bool) {
	return slices.BinarySearchFunc(rs, meshID, func(e RelationEntry, id int32) int {
		switch {
		case e.MeshID < id:
			return -1
		case e.MeshID > id:
			return 1
		}
		return 0
	})
}

// Get returns the Relation of meshID.
func (rs Relations) Get(meshID int32) (Relation, bool) {
	if i, ok := rs.find(meshID); ok {
		return rs[i].Relation, true
	}
	return Relation{}, false
}

// Set inserts or replaces the Relation of meshID.
func (rs *Relations) Set(meshID int32, r Relation) {
	i, ok := rs.find(meshID)
	if ok {
		(*rs)[i].Relation = r
		return
	}
	*rs = slices.Insert(*rs, i, RelationEntry{meshID, r})
}

// Delete removes meshID, if present.
func (rs *Relations) Delete(meshID int32) {
	if i, ok := rs.find(meshID); ok {
		*rs = slices.Delete(*rs, i, i+1)
	}
}

// MeshRelation is the C++ MeshRelationD.
type MeshRelation struct {
	// OriginalID is the originalID of this Manifold if it is an original;
	// -1 otherwise.
	OriginalID      int32
	MeshIDTransform Relations
	TriRef          []TriRef
}

// Ported from manifold/src/impl.cpp (meshIDCounter_, ReserveIDs)

var meshIDCounter atomic.Uint32

func init() { meshIDCounter.Store(1) }

// ReserveIDs reserves n consecutive mesh IDs and returns the first.
func ReserveIDs(n uint32) uint32 { return meshIDCounter.Add(n) - n }

// Error is Manifold::Error.
type Error int

const (
	NoError Error = iota
	NonFiniteVertex
	NotManifold
	VertexOutOfBounds
	PropertiesWrongLength
	MissingPositionProperties
	MergeVectorsDifferentLengths
	MergeIndexOutOfBounds
	TransformWrongLength
	RunIndexWrongLength
	FaceIDWrongLength
	InvalidConstruction
	ResultTooLarge
	InvalidTangents
	Cancelled
)

var errorNames = [...]string{
	"NoError", "NonFiniteVertex", "NotManifold", "VertexOutOfBounds",
	"PropertiesWrongLength", "MissingPositionProperties",
	"MergeVectorsDifferentLengths", "MergeIndexOutOfBounds",
	"TransformWrongLength", "RunIndexWrongLength", "FaceIDWrongLength",
	"InvalidConstruction", "ResultTooLarge", "InvalidTangents", "Cancelled",
}

func (e Error) String() string {
	if e >= 0 && int(e) < len(errorNames) {
		return errorNames[e]
	}
	return "Error(?)"
}

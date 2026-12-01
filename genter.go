// Package genter is a pure-Go port of Manifold
// (https://github.com/elalish/manifold): robust Boolean operations on
// manifold triangle meshes.
//
// genter is derived from Manifold v3.5.5, © The Manifold Authors, under the
// Apache License 2.0.
package genter

import (
	"github.com/hexbrick-tech/genter/internal/csg"
	"github.com/hexbrick-tech/genter/internal/la"
	"github.com/hexbrick-tech/genter/internal/mesh"
)

// Ported from manifold/src/manifold.cpp and manifold/src/constructors.cpp

// MeshGL is an indexed triangle mesh with float32 interleaved vertex
// properties, the first three of which are the position; see Manifold's
// MeshGL.
type MeshGL = mesh.MeshGL

// MeshGL64 is MeshGL with float64 properties and uint64 indices.
type MeshGL64 = mesh.MeshGL64

// Vec3 is a 3D vector.
type Vec3 = la.Vec3

// Box is an axis-aligned bounding box.
type Box = la.Box

// Error is the status of a Manifold.
type Error = mesh.Error

const (
	NoError                      = mesh.NoError
	NonFiniteVertex              = mesh.NonFiniteVertex
	NotManifold                  = mesh.NotManifold
	VertexOutOfBounds            = mesh.VertexOutOfBounds
	PropertiesWrongLength        = mesh.PropertiesWrongLength
	MissingPositionProperties    = mesh.MissingPositionProperties
	MergeVectorsDifferentLengths = mesh.MergeVectorsDifferentLengths
	MergeIndexOutOfBounds        = mesh.MergeIndexOutOfBounds
	TransformWrongLength         = mesh.TransformWrongLength
	RunIndexWrongLength          = mesh.RunIndexWrongLength
	FaceIDWrongLength            = mesh.FaceIDWrongLength
	InvalidConstruction          = mesh.InvalidConstruction
	ResultTooLarge               = mesh.ResultTooLarge
	InvalidTangents              = mesh.InvalidTangents
	Cancelled                    = mesh.Cancelled
)

// Manifold is a solid: a closed, oriented, 2-manifold triangle mesh. It is
// immutable; operations return new Manifolds. There is nothing to free.
// The zero value is empty.
//
// Boolean operations are lazy: they build a CSG tree, which is evaluated
// when the mesh is first needed. Evaluation unions meshes with disjoint
// bounding boxes without a Boolean, and flattens chains of the same
// operation into one batch, (a + b) + c into a + b + c and (a - b) - c
// into a - (b + c). An intermediate Manifold used by just one operation is
// flattened into it whether or not the caller keeps it; one used by
// several is evaluated once, by itself.
type Manifold struct {
	node *csg.Node
}

func leaf(impl *mesh.Impl) Manifold { return Manifold{csg.Leaf(impl)} }

// FromMeshGL converts a MeshGL into a Manifold, keeping its properties and
// merging positions by its merge vectors. A mesh that is not an oriented
// 2-manifold gives an empty Manifold whose Status says why. Degenerate
// triangles and needless vertices are collapsed.
func FromMeshGL(m *MeshGL) Manifold { return leaf(mesh.FromMeshGL(m)) }

// FromMeshGL64 is FromMeshGL for a MeshGL64.
func FromMeshGL64(m *MeshGL64) Manifold { return leaf(mesh.FromMeshGL(m)) }

// Merge fills in m's merge vectors by merging the vertices of open edges
// that are within tolerance; see Manifold's MeshGL::Merge. It reports
// whether it changed anything.
func Merge(m *MeshGL) bool { return mesh.Merge(m) }

// Merge64 is Merge for a MeshGL64.
func Merge64(m *MeshGL64) bool { return mesh.Merge(m) }

func invalid() Manifold {
	m := mesh.NewEmpty()
	m.MakeEmpty(InvalidConstruction)
	return leaf(m)
}

// get evaluates m and returns its mesh.
func (m Manifold) get() *mesh.Impl {
	if m.node == nil {
		return mesh.NewEmpty()
	}
	return m.node.Impl()
}

func (m Manifold) csgNode() *csg.Node {
	if m.node == nil {
		return csg.Leaf(mesh.NewEmpty())
	}
	return m.node
}

// Tetrahedron is a tetrahedron centred on the origin with one vertex at
// (1, 1, 1); the others are its reflections across the axes.
func Tetrahedron() Manifold {
	return leaf(mesh.NewShape(mesh.Tetrahedron, la.Identity3x4))
}

// Cube is a box of the given size, with a corner at the origin or, with
// center, centred on it. A negative size, or all zero, gives an empty
// Manifold.
func Cube(size Vec3, center bool) Manifold {
	if size[0] < 0 || size[1] < 0 || size[2] < 0 || la.Length(size) == 0 {
		return invalid()
	}
	t := la.Mat3x4{{size[0], 0, 0}, {0, size[1], 0}, {0, 0, size[2]}, {}}
	if center {
		t[3] = size.Neg().DivS(2)
	}
	return leaf(mesh.NewShape(mesh.Cube, t))
}

// GetMeshGL returns the mesh, ready for a renderer, with any vertex
// properties and the runs relating it to its input meshes.
func (m Manifold) GetMeshGL() MeshGL { return m.GetMeshGLNormals(-1) }

// GetMeshGLNormals is GetMeshGL with properties normalIdx..normalIdx+2
// taken as normals, which are transformed and normalized. With -1, the
// normals CalculateNormals recorded are used, if any.
func (m Manifold) GetMeshGLNormals(normalIdx int) MeshGL {
	impl := m.get()
	if normalIdx < 0 && impl.AllHaveNormals() {
		normalIdx = 0
	}
	return mesh.GetMeshGL[float32, uint32](impl, normalIdx)
}

// GetMeshGL64 is GetMeshGL with float64 properties and uint64 indices.
func (m Manifold) GetMeshGL64() MeshGL64 {
	impl := m.get()
	normalIdx := -1
	if impl.AllHaveNormals() {
		normalIdx = 0
	}
	return mesh.GetMeshGL[float64, uint64](impl, normalIdx)
}

// Status is NoError, or why the Manifold is empty.
func (m Manifold) Status() Error { return m.get().Status }

// IsEmpty reports whether the Manifold has no triangles.
func (m Manifold) IsEmpty() bool { return m.get().IsEmpty() }

// NumVert is the number of vertices.
func (m Manifold) NumVert() int { return m.get().NumVert() }

// NumEdge is the number of edges.
func (m Manifold) NumEdge() int { return m.get().NumEdge() }

// NumTri is the number of triangles.
func (m Manifold) NumTri() int { return m.get().NumTri() }

// NumProp is the number of properties per vertex, besides the position.
func (m Manifold) NumProp() int { return m.get().NumProp }

// NumPropVert is the number of property vertices.
func (m Manifold) NumPropVert() int { return m.get().NumPropVert() }

// BoundingBox is the axis-aligned box that bounds the Manifold.
func (m Manifold) BoundingBox() Box { return m.get().BBox }

// Epsilon is the precision of the vertex positions, from the size of the
// Manifold and the transforms it went through.
func (m Manifold) Epsilon() float64 { return m.get().Epsilon }

// Tolerance is the tolerance used for simplification.
func (m Manifold) Tolerance() float64 { return m.get().Tolerance }

// Genus is the topological genus: 1 - χ/2 for Euler characteristic χ.
func (m Manifold) Genus() int {
	chi := m.NumVert() - m.NumEdge() + m.NumTri()
	return 1 - chi/2
}

// SurfaceArea is the surface area.
func (m Manifold) SurfaceArea() float64 { return m.get().SurfaceArea() }

// Volume is the enclosed volume.
func (m Manifold) Volume() float64 { return m.get().Volume() }

// OriginalID is the ID of this Manifold if it is an original, else -1.
func (m Manifold) OriginalID() int { return int(m.get().MeshRelation.OriginalID) }

// ReserveIDs reserves n consecutive IDs for RunOriginalID and returns the
// first.
func ReserveIDs(n uint32) uint32 { return mesh.ReserveIDs(n) }

// OpType is a Boolean operation.
type OpType = mesh.OpType

const (
	OpAdd       = mesh.Add
	OpSubtract  = mesh.Subtract
	OpIntersect = mesh.Intersect
)

// Boolean combines m and other by op.
func (m Manifold) Boolean(other Manifold, op OpType) Manifold {
	return Manifold{m.csgNode().Boolean(other.csgNode(), op)}
}

// BatchBoolean applies op to all of ms; for OpSubtract, the rest are
// subtracted from the first. None gives an empty Manifold and one gives
// it unchanged.
func BatchBoolean(ms []Manifold, op OpType) Manifold {
	switch len(ms) {
	case 0:
		return Manifold{}
	case 1:
		return ms[0]
	}
	children := make([]*csg.Node, len(ms))
	for i, m := range ms {
		children[i] = m.csgNode()
	}
	return Manifold{csg.NewOp(children, op)}
}

// Add is the union of m and other.
func (m Manifold) Add(other Manifold) Manifold { return m.Boolean(other, OpAdd) }

// Subtract is m with other removed.
func (m Manifold) Subtract(other Manifold) Manifold { return m.Boolean(other, OpSubtract) }

// Intersect is the intersection of m and other.
func (m Manifold) Intersect(other Manifold) Manifold { return m.Boolean(other, OpIntersect) }

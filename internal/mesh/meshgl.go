package mesh

import (
	"unsafe"

	"github.com/hexbrick-tech/genter/internal/la"
)

// Ported from manifold/include/manifold/mesh.h (MeshGLP)

// Precision is the float type of a MeshGL.
type Precision interface{ ~float32 | ~float64 }

// Index is the index type of a MeshGL.
type Index interface{ ~uint32 | ~uint64 }

// MeshGLP is an indexed triangle mesh in the form a renderer takes:
// interleaved vertex properties, the first three of which are the position.
// See Manifold's MeshGLP for the meaning of each field.
type MeshGLP[P Precision, I Index] struct {
	// NumProp is the number of properties per vertex, at least 3.
	NumProp I
	// VertProperties holds NumProp values per vertex, position first.
	VertProperties []P
	// TriVerts holds three vertex indices per triangle, counter-clockwise
	// from outside.
	TriVerts []I
	// MergeFromVert and MergeToVert, of the same length, say which vertices
	// share a position: those that differ only in other properties.
	MergeFromVert []I
	MergeToVert   []I
	// RunIndex splits TriVerts into runs, one per input mesh: run i is
	// TriVerts[RunIndex[i]:RunIndex[i+1]].
	RunIndex []I
	// RunOriginalID is the originalID of each run.
	RunOriginalID []uint32
	// RunTransform holds a 3x4 column-major transform per run.
	RunTransform []P
	// RunFlags: bit 0 is backSide, bit 1 hasNormals.
	RunFlags []uint8
	// FaceID is, per triangle, the ID of the face it belongs to.
	FaceID []I
	// HalfedgeTangent holds four values per halfedge, for smoothing.
	HalfedgeTangent []P
	// Tolerance is the tolerance the mesh was made with.
	Tolerance P
}

// MeshGL is the float32 MeshGL.
type MeshGL = MeshGLP[float32, uint32]

// MeshGL64 is the float64 MeshGL.
type MeshGL64 = MeshGLP[float64, uint64]

// NumVert is the number of vertices.
func (m *MeshGLP[P, I]) NumVert() int {
	if m.NumProp == 0 {
		return 0
	}
	return len(m.VertProperties) / int(m.NumProp)
}

// NumTri is the number of triangles.
func (m *MeshGLP[P, I]) NumTri() int { return len(m.TriVerts) / 3 }

// NumRun is the number of runs.
func (m *MeshGLP[P, I]) NumRun() int { return len(m.RunOriginalID) }

// GetVertPos is the position of vertex v.
func (m *MeshGLP[P, I]) GetVertPos(v int) la.Vec3 {
	o := v * int(m.NumProp)
	return la.Vec3{float64(m.VertProperties[o]), float64(m.VertProperties[o+1]), float64(m.VertProperties[o+2])}
}

// GetRunTransform is the transform of run, or the identity.
func (m *MeshGLP[P, I]) GetRunTransform(run int) la.Mat3x4 {
	o := 12 * run
	if o+12 > len(m.RunTransform) {
		return la.Identity3x4
	}
	t := m.RunTransform[o : o+12]
	return la.Mat3x4{
		{float64(t[0]), float64(t[1]), float64(t[2])},
		{float64(t[3]), float64(t[4]), float64(t[5])},
		{float64(t[6]), float64(t[7]), float64(t[8])},
		{float64(t[9]), float64(t[10]), float64(t[11])},
	}
}

// Backside reports bit 0 of run's flags.
func (m *MeshGLP[P, I]) Backside(run int) bool {
	return run < len(m.RunFlags) && m.RunFlags[run]&1 != 0
}

// HasNormals reports bit 1 of run's flags.
func (m *MeshGLP[P, I]) HasNormals(run int) bool {
	return run < len(m.RunFlags) && m.RunFlags[run]&2 != 0
}

func isFloat32[P Precision]() bool {
	var p P
	return unsafe.Sizeof(p) == 4
}

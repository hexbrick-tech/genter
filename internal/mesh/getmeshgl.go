package mesh

import (
	"slices"

	"github.com/hexbrick-tech/genter/internal/la"
)

// Ported from manifold/src/impl.h (GetMeshGLImpl)

type vertPropPair struct{ prop, idx int32 }

// GetMeshGL writes the mesh as a MeshGL. With normalIdx >= 0, the three
// properties from normalIdx are taken as normals, transformed and
// normalized.
func GetMeshGL[P Precision, I Index](m *Impl, normalIdx int) MeshGLP[P, I] {
	numProp := m.NumProp
	numVert := m.NumPropVert()
	numTri := m.NumTri()

	isOriginal := m.MeshRelation.OriginalID >= 0
	updateNormals := !isOriginal && normalIdx >= 0

	var out MeshGLP[P, I]
	out.NumProp = I(3 + numProp)
	out.Tolerance = P(m.Tolerance)
	if isFloat32[P]() {
		out.Tolerance = P(la.StdMax(float64(out.Tolerance), float64(P(float64(la.FloatEpsilon*m.BBox.Scale())))))
	}
	out.TriVerts = make([]I, 3*numTri)

	numHalfedge := len(m.HalfedgeTangent)
	out.HalfedgeTangent = make([]P, 4*numHalfedge)
	for i, t := range m.HalfedgeTangent {
		out.HalfedgeTangent[4*i] = P(t[0])
		out.HalfedgeTangent[4*i+1] = P(t[1])
		out.HalfedgeTangent[4*i+2] = P(t[2])
		out.HalfedgeTangent[4*i+3] = P(t[3])
	}

	// sort the triangles into runs
	out.FaceID = make([]I, numTri)
	triNew2Old := make([]int32, numTri)
	for i := range triNew2Old {
		triNew2Old[i] = int32(i)
	}
	triRef := m.MeshRelation.TriRef
	// don't sort originals: keep them in order
	if !isOriginal {
		slices.SortStableFunc(triNew2Old, func(a, b int32) int {
			ra, rb := triRef[a], triRef[b]
			if ra.OriginalID != rb.OriginalID {
				if ra.OriginalID < rb.OriginalID {
					return -1
				}
				return 1
			}
			switch {
			case ra.MeshID < rb.MeshID:
				return -1
			case ra.MeshID > rb.MeshID:
				return 1
			}
			return 0
		})
	}

	// runFlags: bit 0 is backSide, bit 1 hasNormals
	addRun := func(tri int, rel Relation) {
		out.RunIndex = append(out.RunIndex, I(3*tri))
		out.RunOriginalID = append(out.RunOriginalID, uint32(rel.OriginalID))
		var flags uint8
		if rel.BackSide {
			flags |= 1
		}
		if rel.HasNormals {
			flags |= 2
		}
		out.RunFlags = append(out.RunFlags, flags)
		// for an original the transform is always the identity
		if !isOriginal {
			for col := range 4 {
				for row := range 3 {
					out.RunTransform = append(out.RunTransform, P(rel.Transform[col][row]))
				}
			}
		}
	}

	meshIDtransform := slices.Clone(m.MeshRelation.MeshIDTransform)
	lastID := int32(-1)
	for tri := range numTri {
		oldTri := triNew2Old[tri]
		ref := triRef[oldTri]
		meshID := ref.MeshID

		if ref.FaceID >= 0 {
			out.FaceID[tri] = I(uint32(ref.FaceID))
		} else {
			out.FaceID[tri] = I(uint32(ref.CoplanarID))
		}
		for i := range int32(3) {
			out.TriVerts[3*tri+int(i)] = I(uint32(m.Halfedge.Start(3*oldTri + i)))
		}

		if meshID != lastID {
			rel, ok := meshIDtransform.Get(meshID)
			if !ok {
				rel = defaultRelation()
			}
			addRun(tri, rel)
			meshIDtransform.Delete(meshID)
			lastID = meshID
		}
	}
	// runs for the originals that gave no triangle to the output
	for _, e := range meshIDtransform {
		addRun(numTri, e.Relation)
	}
	out.RunIndex = append(out.RunIndex, I(3*numTri))

	if numProp == 0 {
		out.VertProperties = make([]P, 3*numVert)
		for i, v := range m.VertPos {
			out.VertProperties[3*i] = P(v[0])
			out.VertProperties[3*i+1] = P(v[1])
			out.VertProperties[3*i+2] = P(v[2])
		}
		return out
	}

	// duplicate the verts that have different properties
	stride := int(out.NumProp)
	vert2idx := make([]int32, m.NumVert())
	for i := range vert2idx {
		vert2idx[i] = -1
	}
	bins := make([][]vertPropPair, m.NumVert())
	out.VertProperties = make([]P, 0, numVert*stride)

	for run := range len(out.RunOriginalID) {
		for tri := int(out.RunIndex[run]) / 3; tri < int(out.RunIndex[run+1])/3; tri++ {
			for i := range 3 {
				prop := m.Halfedge.Prop(3*triNew2Old[tri] + int32(i))
				vert := int32(out.TriVerts[3*tri+i])

				found := false
				for _, b := range bins[vert] {
					if b.prop == prop {
						found = true
						out.TriVerts[3*tri+i] = I(uint32(b.idx))
						break
					}
				}
				if found {
					continue
				}
				idx := int32(len(out.VertProperties) / stride)
				out.TriVerts[3*tri+i] = I(uint32(idx))
				bins[vert] = append(bins[vert], vertPropPair{prop, idx})

				pos := m.VertPos[vert]
				out.VertProperties = append(out.VertProperties, P(pos[0]), P(pos[1]), P(pos[2]))
				for p := range numProp {
					out.VertProperties = append(out.VertProperties, P(m.Properties[int(prop)*numProp+p]))
				}

				// Normalize the normal slot. A run that already carries
				// world-frame normals is only normalized; otherwise, for the
				// legacy explicit normalIdx, the run's transform is applied
				// first.
				if updateNormals {
					start := len(out.VertProperties) - stride
					var normal la.Vec3
					for k := range 3 {
						normal[k] = float64(out.VertProperties[start+3+normalIdx+k])
					}
					runHasN := !isOriginal && out.RunFlags[run]&2 != 0
					if !isOriginal && !runHasN {
						t := out.RunTransform[12*run:]
						var tr la.Mat3x4
						for c := range 4 {
							tr[c] = la.Vec3{float64(t[3*c]), float64(t[3*c+1]), float64(t[3*c+2])}
						}
						sign := 1.0
						if out.RunFlags[run]&1 != 0 {
							sign = -1.0
						}
						normal = la.NormalTransform(tr).Scale(sign).MulVec3(normal)
					}
					normal = la.SafeNormalize(normal)
					for k := range 3 {
						out.VertProperties[start+3+normalIdx+k] = P(normal[k])
					}
				}

				if vert2idx[vert] == -1 {
					vert2idx[vert] = idx
				} else {
					out.MergeFromVert = append(out.MergeFromVert, I(uint32(idx)))
					out.MergeToVert = append(out.MergeToVert, I(uint32(vert2idx[vert])))
				}
			}
		}
	}
	return out
}

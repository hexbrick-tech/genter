package mesh

import (
	"math"

	"github.com/hexbrick-tech/genter/internal/la"
)

// Ported from manifold/src/csg_tree.cpp (CsgLeafNode::Compose)

// Compose is the union of meshes whose bounding boxes are pairwise
// disjoint: their halfedges are simply concatenated. A mesh with an error
// gives an empty result with that error.
//
// The C++ composes nodes that may carry a pending transform; genter has
// no transforms yet, so every node's is the identity.
func Compose(nodes []*Impl) *Impl {
	epsilon := -1.0
	tolerance := -1.0
	bbox := la.EmptyBox()
	numVert, numEdge, numTri, numPropVert := 0, 0, 0, 0
	vertIndices := make([]int, 0, len(nodes))
	edgeIndices := make([]int, 0, len(nodes))
	triIndices := make([]int, 0, len(nodes))
	propVertIndices := make([]int, 0, len(nodes))
	numPropOut := 0
	for _, node := range nodes {
		if node.Status != NoError {
			out := NewEmpty()
			out.Status = node.Status
			return out
		}
		nodeOldScale := node.BBox.Scale()
		nodeNewScale := node.BBox.Transform(la.Identity3x4).Scale()
		nodeEpsilon := node.Epsilon
		nodeEpsilon = float64(nodeEpsilon * la.StdMax(1.0, float64(nodeNewScale/nodeOldScale)))
		nodeEpsilon = la.StdMax(nodeEpsilon, float64(la.Precision*nodeNewScale))
		if math.IsInf(nodeEpsilon, 0) || math.IsNaN(nodeEpsilon) {
			nodeEpsilon = -1
		}
		epsilon = la.StdMax(epsilon, nodeEpsilon)
		tolerance = la.StdMax(tolerance, node.Tolerance)
		bbox = bbox.Union(node.BBox)

		vertIndices = append(vertIndices, numVert)
		edgeIndices = append(edgeIndices, numEdge*2)
		triIndices = append(triIndices, numTri)
		propVertIndices = append(propVertIndices, numPropVert)
		numVert += node.NumVert()
		numEdge += node.NumEdge()
		numTri += node.NumTri()
		numProp := node.NumProp
		numPropOut = max(numPropOut, numProp)
		if numProp == 0 {
			numPropVert++
		} else {
			numPropVert += len(node.Properties) / numProp
		}
	}

	combined := NewEmpty()
	combined.Epsilon = epsilon
	combined.Tolerance = tolerance
	combined.BBox = bbox
	combined.VertPos = make([]la.Vec3, numVert)
	combined.VertNormal = make([]la.Vec3, numVert)
	combined.Halfedge = make(Halfedges, 2*numEdge)
	combined.FaceNormal = make([]la.Vec3, numTri)
	// the C++ always sizes the tangents, to zeros if no node has any
	combined.HalfedgeTangent = make([]la.Vec4, 2*numEdge)
	combined.MeshRelation.TriRef = make([]TriRef, numTri)
	if numPropOut > 0 {
		combined.NumProp = numPropOut
		combined.Properties = make([]float64, numPropOut*numPropVert)
	}

	meshIDCounterSnapshot := meshIDCounter.Load()

	for i, node := range nodes {
		copy(combined.HalfedgeTangent[edgeIndices[i]:], node.HalfedgeTangent)
		nextVert := int32(vertIndices[i])
		nextEdge := int32(edgeIndices[i])
		nextProp := int32(propVertIndices[i])
		hasProp := node.NumProp > 0
		out := combined.Halfedge[edgeIndices[i]:]
		for edge, h := range node.Halfedge {
			propVert := nextProp
			if hasProp {
				propVert = h.Prop + nextProp
			}
			out[edge] = Halfedge{Start: h.Start + nextVert, Pair: h.Pair + nextEdge, Prop: propVert}
		}

		if hasProp {
			numProp := node.NumProp
			oldProp := node.Properties
			newProp := combined.Properties[numPropOut*propVertIndices[i]:]
			for v := range len(oldProp) / numProp {
				copy(newProp[numPropOut*v:numPropOut*v+numProp], oldProp[numProp*v:numProp*v+numProp])
			}
		}

		copy(combined.VertPos[vertIndices[i]:], node.VertPos)
		copy(combined.VertNormal[vertIndices[i]:], node.VertNormal)
		copy(combined.FaceNormal[triIndices[i]:], node.FaceNormal)

		// The nodes may be copies holding the same meshIDs, so each gets an
		// offset to keep them unique.
		offset := int32(uint32(i) * meshIDCounterSnapshot)
		triRef := combined.MeshRelation.TriRef[triIndices[i]:]
		for t, ref := range node.MeshRelation.TriRef {
			ref.MeshID += offset
			triRef[t] = ref
		}
	}

	for i, node := range nodes {
		offset := int32(uint32(i) * meshIDCounterSnapshot)
		for _, e := range node.MeshRelation.MeshIDTransform {
			combined.MeshRelation.MeshIDTransform.Set(e.MeshID+offset, e.Relation)
		}
	}

	// required to remove parts that are smaller than the tolerance
	combined.RemoveDegenerates(0)
	combined.SortGeometry()
	combined.IncrementMeshIDs()
	return combined
}

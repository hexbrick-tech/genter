package mesh

import (
	"slices"

	"github.com/hexbrick-tech/genter/internal/la"
	"github.com/hexbrick-tech/genter/internal/polygon"
	"github.com/hexbrick-tech/genter/internal/robust"
)

// Ported from manifold/src/face_op.cpp

// assembleHalfedges returns the loops of halfedges of edges, as indices
// offset by startHalfedgeIdx. Each vert must start as many edges as it
// ends.
//
// The C++ uses a std::multimap from start vert to edge, erasing each edge
// as the loop finds it. find returns the first remaining edge of a vert
// (libc++ finds the lower bound), and begin the first remaining edge of the
// smallest vert, so edges are always erased from the front of their vert's
// group: a stably sorted array with a head per group does the same.
func assembleHalfedges(edges []FullHalfedge, startHalfedgeIdx int32) [][]int32 {
	n := len(edges)
	order := make([]int32, n)
	for i := range order {
		order[i] = int32(i)
	}
	slices.SortStableFunc(order, func(a, b int32) int {
		return int(edges[a].StartVert) - int(edges[b].StartVert)
	})
	// head[g] is the next unerased entry of the group starting at g
	head := make([]int32, n)
	for i := range head {
		head[i] = int32(i)
	}
	groupEnd := func(g int) int {
		key := edges[order[g]].StartVert
		e := g
		for e < n && edges[order[e]].StartVert == key {
			e++
		}
		return e
	}
	ends := make([]int32, n)
	for g := 0; g < n; {
		e := groupEnd(g)
		for i := g; i < e; i++ {
			ends[i] = int32(e)
		}
		g = e
	}
	remaining := n
	firstGroup := 0 // the smallest group that may be nonempty

	var polys [][]int32
	startEdge := int32(0)
	thisEdge := startEdge
	for {
		if thisEdge == startEdge {
			if remaining == 0 {
				break
			}
			for head[firstGroup] >= ends[firstGroup] {
				firstGroup = int(ends[firstGroup])
			}
			startEdge = order[head[firstGroup]]
			thisEdge = startEdge
			polys = append(polys, nil)
		}
		polys[len(polys)-1] = append(polys[len(polys)-1], startHalfedgeIdx+thisEdge)
		key := edges[thisEdge].EndVert
		g, found := slices.BinarySearchFunc(order, key, func(o int32, k int32) int {
			return int(edges[o].StartVert) - int(k)
		})
		if !found || head[g] >= ends[g] {
			// non-manifold edge: the C++ asserts in debug builds
			break
		}
		thisEdge = order[head[g]]
		head[g]++
		remaining--
	}
	return polys
}

// projectPolygons projects the polygons' verts to 2D.
func projectPolygons(polys [][]int32, halfedge []FullHalfedge, vertPos []la.Vec3, projection la.Mat2x3) polygon.PolygonsIdx {
	out := make(polygon.PolygonsIdx, 0, len(polys))
	for _, poly := range polys {
		s := make(polygon.SimplePolygonIdx, 0, len(poly))
		for _, edge := range poly {
			s = append(s, polygon.PolyVert{Pos: projection.MulVec3(vertPos[halfedge[edge].StartVert]), Idx: edge})
		}
		out = append(out, s)
	}
	return out
}

// writeLocalTriangles writes one or two triangles, given by faceHalfedge
// indices, pairing their shared edge and recording the boundary edges in
// contour2Tri.
func writeLocalTriangles(output Halfedges, contour2Tri []int32, faceHalfedge []FullHalfedge, firstTri int, triangles []la.IVec3) {
	var localEdges [6]la.IVec3
	firstOut := int32(3 * firstTri)
	numEdge := 0
	for _, tri := range triangles {
		for i := range 3 {
			out := firstOut + int32(numEdge)
			start := tri[i]
			end := tri[next3(i)]
			localEdges[numEdge] = la.IVec3{start, end, out}
			output[out] = Halfedge{Start: faceHalfedge[start].StartVert, Pair: -1, Prop: faceHalfedge[start].PropVert}
			numEdge++
		}
	}

	for i := range numEdge {
		edge := localEdges[i]
		pair := int32(-1)
		for j := range numEdge {
			if localEdges[j][0] == edge[1] && localEdges[j][1] == edge[0] {
				pair = localEdges[j][2]
				break
			}
		}
		if pair >= 0 {
			output[edge[2]].Pair = pair
		} else {
			contour2Tri[edge[0]] = edge[2]
		}
	}
}

func writeGeneralTriangulation(output Halfedges, contour2Tri []int32, faceHalfedge []FullHalfedge, firstTri int, t *polygon.HalfedgeTriangulation) {
	firstOut := int32(3 * firstTri)
	contourEnd := int32(t.ContourEnd)
	numTriHalfedge := 3 * t.NumTri()
	for local := range numTriHalfedge {
		out := firstOut + int32(local)
		edge := t.Halfedges[t.ContourEnd+local]
		pair := int32(-1)
		if edge.PairedHalfedge >= contourEnd {
			pair = firstOut + edge.PairedHalfedge - contourEnd
		}
		output[out] = Halfedge{Start: faceHalfedge[edge.StartVert].StartVert, Pair: pair, Prop: faceHalfedge[edge.StartVert].PropVert}
	}

	for contour := range t.ContourEnd {
		edge := t.Halfedges[contour]
		if edge.PairedHalfedge < 0 {
			continue
		}
		boundary := edge.EndVert
		contour2Tri[boundary] = firstOut + edge.PairedHalfedge - contourEnd
	}
}

func next3(i int) int {
	if i == 2 {
		return 0
	}
	return i + 1
}

func prev3(i int) int {
	if i == 0 {
		return 2
	}
	return i - 1
}

// Face2Tri triangulates the faces. faceHalfedge holds general polygonal
// faces: face f is faceHalfedge[faceEdge[f]:faceEdge[f+1]], with
// FaceNormal[f] its normal. Afterwards Halfedge holds the triangles, each
// with its face's normal and halfedgeRef (of the face's first edge).
func (m *Impl) Face2Tri(faceEdge []int32, faceHalfedge []FullHalfedge, halfedgeRef []TriRef, allowConvex bool) {
	contour2Tri := make([]int32, len(faceHalfedge))
	for i := range contour2Tri {
		contour2Tri[i] = -1
	}

	numFace := len(faceEdge) - 1
	triOffset := make([]int, len(faceEdge))
	results := map[int]*polygon.HalfedgeTriangulation{}
	for face := range numFace {
		numEdge := int(faceEdge[face+1] - faceEdge[face])
		if numEdge == 0 {
			triOffset[face] = 0
			continue
		}
		triOffset[face] = numEdge - 2
		if numEdge > 4 {
			normal := m.FaceNormal[face]
			projection := robust.GetAxisAlignedProjection(normal)
			polys := projectPolygons(
				assembleHalfedges(faceHalfedge[faceEdge[face]:faceEdge[face+1]], faceEdge[face]),
				faceHalfedge, m.VertPos, projection)
			t := polygon.TriangulateIdxHalfedges(polys, m.Epsilon, allowConvex)
			triOffset[face] = t.NumTri()
			results[face] = &t
		}
	}

	// exclusive scan
	sum := 0
	for i := range triOffset {
		n := triOffset[i]
		triOffset[i] = sum
		sum += n
	}
	numTri := sum
	m.Halfedge = make(Halfedges, 3*numTri)
	triNormal := make([]la.Vec3, numTri)
	m.MeshRelation.TriRef = make([]TriRef, numTri)
	triRef := m.MeshRelation.TriRef

	var tris [2]la.IVec3
	for face := range numFace {
		firstEdge := faceEdge[face]
		lastEdge := faceEdge[face+1]
		numEdge := int(lastEdge - firstEdge)
		if numEdge == 0 {
			continue
		}
		firstTri := triOffset[face]
		normal := m.FaceNormal[face]
		nTri := numEdge - 2

		switch numEdge {
		case 3: // a single triangle
			triEdge := la.IVec3{firstEdge, firstEdge + 1, firstEdge + 2}
			tri := la.IVec3{faceHalfedge[firstEdge].StartVert, faceHalfedge[firstEdge+1].StartVert, faceHalfedge[firstEdge+2].StartVert}
			ends := la.IVec3{faceHalfedge[firstEdge].EndVert, faceHalfedge[firstEdge+1].EndVert, faceHalfedge[firstEdge+2].EndVert}
			if ends[0] == tri[2] {
				triEdge[1], triEdge[2] = triEdge[2], triEdge[1]
				tri[1], tri[2] = tri[2], tri[1]
				ends[1], ends[2] = ends[2], ends[1]
			}
			tris[0] = triEdge
			writeLocalTriangles(m.Halfedge, contour2Tri, faceHalfedge, firstTri, tris[:1])
		case 4: // a pair of triangles
			projection := robust.GetAxisAlignedProjection(normal)
			triCCW := func(tri la.IVec3) bool {
				return robust.CCW(projection.MulVec3(m.VertPos[faceHalfedge[tri[0]].StartVert]),
					projection.MulVec3(m.VertPos[faceHalfedge[tri[1]].StartVert]),
					projection.MulVec3(m.VertPos[faceHalfedge[tri[2]].StartVert]),
					m.Epsilon) >= 0
			}

			quad := assembleHalfedges(faceHalfedge[firstEdge:lastEdge], firstEdge)[0]
			choices := [2][2]la.IVec3{
				{{quad[0], quad[1], quad[2]}, {quad[0], quad[2], quad[3]}},
				{{quad[1], quad[2], quad[3]}, {quad[0], quad[1], quad[3]}},
			}

			choice := 0
			if !(triCCW(choices[0][0]) && triCCW(choices[0][1])) {
				choice = 1
			} else if triCCW(choices[1][0]) && triCCW(choices[1][1]) {
				diag0 := m.VertPos[faceHalfedge[quad[0]].StartVert].Sub(m.VertPos[faceHalfedge[quad[2]].StartVert])
				diag1 := m.VertPos[faceHalfedge[quad[1]].StartVert].Sub(m.VertPos[faceHalfedge[quad[3]].StartVert])
				if la.Length2(diag0) > la.Length2(diag1) {
					choice = 1
				}
			}
			tris = choices[choice]
			writeLocalTriangles(m.Halfedge, contour2Tri, faceHalfedge, firstTri, tris[:])
		default: // general triangulation
			t := results[face]
			nTri = t.NumTri()
			writeGeneralTriangulation(m.Halfedge, contour2Tri, faceHalfedge, firstTri, t)
		}

		ref := halfedgeRef[firstEdge]
		for tri := range nTri {
			triNormal[firstTri+tri] = normal
			triRef[firstTri+tri] = ref
		}
	}

	for edge := range faceHalfedge {
		triEdge := contour2Tri[edge]
		if triEdge < 0 {
			continue
		}
		pair := faceHalfedge[edge].PairedHalfedge
		if pair < 0 {
			continue
		}
		m.Halfedge[triEdge].Pair = contour2Tri[pair]
	}
	m.FaceNormal = triNormal
}

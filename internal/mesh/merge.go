package mesh

import (
	"cmp"
	"math"
	"slices"

	"github.com/hexbrick-tech/genter/internal/la"
	"github.com/hexbrick-tech/genter/internal/spatial"
)

// Ported from manifold/src/sort.cpp (MergeMeshGLP)

// Merge fills in MergeFromVert and MergeToVert so that the mesh can become
// a manifold: it merges the vertices on open edges that lie within
// tolerance of each other, keeping the merges already there. It reports
// false, changing nothing, if the mesh is already closed or is invalid.
// The result is not guaranteed to be manifold.
func Merge[P Precision, I Index](mesh *MeshGLP[P, I]) bool {
	if mesh.NumProp < 3 || len(mesh.MergeFromVert) != len(mesh.MergeToVert) {
		return false
	}
	numVert := mesh.NumVert()
	numTri := mesh.NumTri()
	inRange := func(s []I) bool {
		for _, v := range s {
			if uint64(v) >= uint64(numVert) {
				return false
			}
		}
		return true
	}
	if !inRange(mesh.MergeFromVert) || !inRange(mesh.MergeToVert) || !inRange(mesh.TriVerts) {
		return false
	}

	merge := make([]int32, numVert)
	for i := range merge {
		merge[i] = int32(i)
	}
	for i, from := range mesh.MergeFromVert {
		merge[from] = int32(mesh.MergeToVert[i])
	}

	// the C++ std::multiset of open edges: a count per edge
	openEdges := map[[2]int32]int{}
	for tri := range numTri {
		for i := range 3 {
			next := (i + 1) % 3
			edge := [2]int32{merge[mesh.TriVerts[3*tri+next]], merge[mesh.TriVerts[3*tri+i]]}
			if openEdges[edge] > 0 {
				openEdges[edge]--
				if openEdges[edge] == 0 {
					delete(openEdges, edge)
				}
			} else {
				openEdges[[2]int32{edge[1], edge[0]}]++
			}
		}
	}
	if len(openEdges) == 0 {
		return false
	}

	keys := make([][2]int32, 0, len(openEdges))
	for e := range openEdges {
		keys = append(keys, e)
	}
	slices.SortFunc(keys, func(a, b [2]int32) int {
		if c := cmp.Compare(a[0], b[0]); c != 0 {
			return c
		}
		return cmp.Compare(a[1], b[1])
	})
	var openVerts []int32
	for _, e := range keys {
		for range openEdges[e] {
			openVerts = append(openVerts, e[0])
		}
	}
	numOpenVert := len(openVerts)

	stride := int(mesh.NumProp)
	var bBox la.Box
	for i := range 3 {
		lo, hi := math.Inf(1), math.Inf(-1)
		for v := i; v < len(mesh.VertProperties); v += stride {
			f := float64(mesh.VertProperties[v])
			lo = la.StdMin(lo, f)
			hi = la.StdMax(hi, f)
		}
		bBox.Min.Set(i, lo)
		bBox.Max.Set(i, hi)
	}

	precision := la.Precision
	if isFloat32[P]() {
		precision = la.FloatEpsilon
	}
	tolerance := la.StdMax(float64(mesh.Tolerance), float64(precision*bBox.Scale()))

	vertBox := make([]la.Box, numOpenVert)
	vertMorton := make([]uint32, numOpenVert)
	half := float64(tolerance / 2.0) // a conversion, or x/2 becomes x*0.5 and fuses with the add
	for i, vert := range openVerts {
		center := mesh.GetVertPos(int(vert))
		vertBox[i] = la.Box{Min: center.SubS(half), Max: center.AddS(half)}
		vertMorton[i] = spatial.MortonCode(center, bBox)
	}

	vertNew2Old := make([]int32, numOpenVert)
	spatial.SortByKey(vertMorton, vertNew2Old, nil)
	sortedMorton := make([]uint32, numOpenVert)
	sortedBox := make([]la.Box, numOpenVert)
	sortedVerts := make([]int32, numOpenVert)
	for i, o := range vertNew2Old {
		sortedMorton[i] = vertMorton[o]
		sortedBox[i] = vertBox[o]
		sortedVerts[i] = openVerts[o]
	}

	collider := spatial.NewCollider(sortedBox, sortedMorton)
	uf := newDisjointSets(numVert)
	for _, p := range collider.CollideBoxes(sortedBox, true, nil) {
		uf.unite(uint32(sortedVerts[p.Query]), uint32(sortedVerts[p.Leaf]))
	}
	for i, from := range mesh.MergeFromVert {
		uf.unite(uint32(from), uint32(mesh.MergeToVert[i]))
	}

	mesh.MergeToVert = mesh.MergeToVert[:0]
	mesh.MergeFromVert = mesh.MergeFromVert[:0]
	for v := range uint32(numVert) {
		mergeTo := uf.find(v)
		if mergeTo != v {
			mesh.MergeFromVert = append(mesh.MergeFromVert, I(v))
			mesh.MergeToVert = append(mesh.MergeToVert, I(mergeTo))
		}
	}
	return true
}

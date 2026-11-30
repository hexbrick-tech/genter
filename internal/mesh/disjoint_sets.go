package mesh

// Ported from manifold/src/disjoint_sets.h, the sequential behaviour only
// (every compare-and-swap succeeds). Each entry holds the rank in its high
// 32 bits and the parent in its low 32.

type disjointSets struct {
	data []uint64
}

func newDisjointSets(n int) disjointSets {
	d := make([]uint64, n)
	for i := range d {
		d[i] = uint64(i)
	}
	return disjointSets{d}
}

func (s *disjointSets) rank(id uint32) uint32   { return uint32(s.data[id]>>32) & 0x7FFFFFFF }
func (s *disjointSets) parent(id uint32) uint32 { return uint32(s.data[id]) }

func (s *disjointSets) find(id uint32) uint32 {
	for id != s.parent(id) {
		value := s.data[id]
		newParent := s.parent(uint32(value))
		newValue := (value & 0xFFFFFFFF00000000) | uint64(newParent)
		s.data[id] = newValue
		id = newParent
	}
	return id
}

func (s *disjointSets) unite(id1, id2 uint32) uint32 {
	id1 = s.find(id1)
	id2 = s.find(id2)
	if id1 == id2 {
		return id1
	}
	r1, r2 := s.rank(id1), s.rank(id2)
	if r1 > r2 || (r1 == r2 && id1 < id2) {
		r1, r2 = r2, r1
		id1, id2 = id2, id1
	}
	s.data[id1] = uint64(r1)<<32 | uint64(id2)
	if r1 == r2 {
		s.data[id2] = uint64(r2+1)<<32 | uint64(id2)
	}
	return id2
}

// connectedComponents labels each element with its component, numbered in
// order of first appearance, and returns the labels and their count.
func (s *disjointSets) connectedComponents() ([]int32, int) {
	components := make([]int32, len(s.data))
	lonelyNodes := 0
	toLabel := map[uint32]int32{}
	for i := range s.data {
		// components of one element skip the map
		root := s.find(uint32(i))
		if s.rank(root) == 0 {
			components[i] = int32(len(toLabel) + lonelyNodes)
			lonelyNodes++
			continue
		}
		if label, ok := toLabel[root]; ok {
			components[i] = label
		} else {
			label := int32(len(toLabel) + lonelyNodes)
			toLabel[root] = label
			components[i] = label
		}
	}
	return components, len(toLabel) + lonelyNodes
}

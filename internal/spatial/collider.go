package spatial

import (
	"math"
	"math/bits"

	"github.com/hexbrick-tech/genter/internal/la"
)

// Ported from manifold/src/collider.h

const (
	kInitialLength  = 128
	kLengthMultiple = 4
	kRoot           = 1
)

// Nodes are numbered so that even nodes are leaves and odd nodes are
// internal; the root is node 1.
func isLeaf(node int32) bool             { return node%2 == 0 }
func isInternal(node int32) bool         { return node%2 == 1 }
func node2Internal(node int32) int32     { return (node - 1) / 2 }
func internal2Node(internal int32) int32 { return internal*2 + 1 }
func node2Leaf(node int32) int32         { return node / 2 }
func leaf2Node(leaf int32) int32         { return leaf * 2 }

// Collider is a radix tree (Karras 2012) over boxes sorted by Morton code.
type Collider struct {
	nodeBBox         []la.Box
	nodeParent       []int32
	internalChildren [][2]int32
}

// NewCollider builds the tree over leafBB, whose Morton codes, in the same
// order, are leafMorton (which must be sorted).
func NewCollider(leafBB []la.Box, leafMorton []uint32) Collider {
	var c Collider
	n := len(leafBB)
	if n == 0 {
		return c
	}
	numNodes := 2*n - 1
	c.nodeBBox = make([]la.Box, numNodes)
	c.nodeParent = make([]int32, numNodes)
	for i := range c.nodeParent {
		c.nodeParent[i] = -1
	}
	c.internalChildren = make([][2]int32, n-1)
	for i := range c.internalChildren {
		c.internalChildren[i] = [2]int32{-1, -1}
	}
	t := radixTree{nodeParent: c.nodeParent, internalChildren: c.internalChildren, leafMorton: leafMorton}
	for internal := range int32(n - 1) {
		t.build(internal)
	}
	c.UpdateBoxes(leafBB)
	return c
}

// Empty reports whether the collider has no leaves.
func (c *Collider) Empty() bool { return len(c.internalChildren) == 0 }

func (c *Collider) numInternal() int { return len(c.internalChildren) }

func (c *Collider) numLeaves() int {
	if len(c.internalChildren) == 0 {
		return 0
	}
	return len(c.internalChildren) + 1
}

// BoundingBox is the box of the root, or an empty box.
func (c *Collider) BoundingBox() la.Box {
	switch len(c.nodeBBox) {
	case 0:
		return la.EmptyBox()
	case 1: // a single leaf: no internal node (the C++ would read past the end)
		return c.nodeBBox[0]
	}
	return c.nodeBBox[internal2Node(0)]
}

// UpdateBoxes replaces the leaf boxes, keeping the tree, and recomputes the
// internal ones.
func (c *Collider) UpdateBoxes(leafBB []la.Box) {
	for i, b := range leafBB {
		c.nodeBBox[2*i] = b
	}
	counter := make([]int32, c.numInternal())
	for leaf := range int32(c.numLeaves()) {
		node := leaf2Node(leaf)
		for {
			node = c.nodeParent[node]
			internal := node2Internal(node)
			old := counter[internal]
			counter[internal]++
			if old == 0 {
				break
			}
			ch := c.internalChildren[internal]
			c.nodeBBox[node] = c.nodeBBox[ch[0]].Union(c.nodeBBox[ch[1]])
			if node == kRoot {
				break
			}
		}
	}
}

// Transform maps every box by an axis-aligned transform.
func (c *Collider) Transform(m la.Mat3x4) {
	for i := range c.nodeBBox {
		c.nodeBBox[i] = c.nodeBBox[i].Transform(m)
	}
}

// Clone returns a deep copy.
func (c *Collider) Clone() Collider {
	return Collider{
		nodeBBox:         append([]la.Box(nil), c.nodeBBox...),
		nodeParent:       append([]int32(nil), c.nodeParent...),
		internalChildren: append([][2]int32(nil), c.internalChildren...),
	}
}

// IsAxisAligned reports whether every row of the 3x3 part of m has exactly
// two zeros, so that boxes map to boxes.
func IsAxisAligned(m la.Mat3x4) bool {
	for row := range 3 {
		count := 0
		for col := range 3 {
			if m[col].At(row) == 0 {
				count++
			}
		}
		if count != 2 {
			return false
		}
	}
	return true
}

// Pair is a collision: the query's index and the leaf's.
type Pair struct {
	Query, Leaf int32
}

// CollideBoxes appends to out every (query, leaf) whose boxes overlap, in
// query order and, for each query, in the tree's depth-first order. With
// self, a query is not paired with the leaf of the same index.
func (c *Collider) CollideBoxes(queries []la.Box, self bool, out []Pair) []Pair {
	if len(c.internalChildren) == 0 {
		return out
	}
	inf := math.Inf(1)
	var stack [64]int32
	for qi := range queries {
		query := queries[qi]
		if query.Min.X == inf {
			continue
		}
		queryIdx := int32(qi)
		top := -1
		node := int32(kRoot)
		for {
			ch := c.internalChildren[node2Internal(node)]
			child1, child2 := ch[0], ch[1]

			overlap1 := c.nodeBBox[child1].DoesOverlap(query)
			if overlap1 && isLeaf(child1) {
				if leaf := node2Leaf(child1); !self || leaf != queryIdx {
					out = append(out, Pair{queryIdx, leaf})
				}
			}
			traverse1 := overlap1 && isInternal(child1)

			overlap2 := c.nodeBBox[child2].DoesOverlap(query)
			if overlap2 && isLeaf(child2) {
				if leaf := node2Leaf(child2); !self || leaf != queryIdx {
					out = append(out, Pair{queryIdx, leaf})
				}
			}
			traverse2 := overlap2 && isInternal(child2)

			if !traverse1 && !traverse2 {
				if top < 0 {
					break
				}
				node = stack[top]
				top--
			} else {
				if traverse1 {
					node = child1
				} else {
					node = child2
				}
				if traverse1 && traverse2 {
					top++
					stack[top] = child2
				}
			}
		}
	}
	return out
}

// CollidePoints is CollideBoxes for points, each tested against the XY
// extent of the boxes (projected along z).
func (c *Collider) CollidePoints(queries []la.Vec3, out []Pair) []Pair {
	if len(c.internalChildren) == 0 {
		return out
	}
	var stack [64]int32
	for qi := range queries {
		query := queries[qi]
		queryIdx := int32(qi)
		top := -1
		node := int32(kRoot)
		for {
			ch := c.internalChildren[node2Internal(node)]
			child1, child2 := ch[0], ch[1]

			overlap1 := c.nodeBBox[child1].DoesOverlapXY(query)
			if overlap1 && isLeaf(child1) {
				out = append(out, Pair{queryIdx, node2Leaf(child1)})
			}
			traverse1 := overlap1 && isInternal(child1)

			overlap2 := c.nodeBBox[child2].DoesOverlapXY(query)
			if overlap2 && isLeaf(child2) {
				out = append(out, Pair{queryIdx, node2Leaf(child2)})
			}
			traverse2 := overlap2 && isInternal(child2)

			if !traverse1 && !traverse2 {
				if top < 0 {
					break
				}
				node = stack[top]
				top--
			} else {
				if traverse1 {
					node = child1
				} else {
					node = child2
				}
				if traverse1 && traverse2 {
					top++
					stack[top] = child2
				}
			}
		}
	}
	return out
}

type radixTree struct {
	nodeParent       []int32
	internalChildren [][2]int32
	leafMorton       []uint32
}

func (t *radixTree) prefixLength(i, j int32) int {
	if j < 0 || int(j) >= len(t.leafMorton) {
		return -1
	}
	if t.leafMorton[i] == t.leafMorton[j] {
		// use the index to disambiguate
		return 32 + bits.LeadingZeros32(uint32(i)^uint32(j))
	}
	return bits.LeadingZeros32(t.leafMorton[i] ^ t.leafMorton[j])
}

func (t *radixTree) rangeEnd(i int32) int32 {
	// direction of the range (+1 or -1)
	d := t.prefixLength(i, i+1) - t.prefixLength(i, i-1)
	var dir int32
	switch {
	case d > 0:
		dir = 1
	case d < 0:
		dir = -1
	}
	// conservative range length, increasing exponentially
	commonPrefix := t.prefixLength(i, i-dir)
	maxLength := int32(kInitialLength)
	for t.prefixLength(i, i+dir*maxLength) > commonPrefix {
		maxLength *= kLengthMultiple
	}
	// precise range length, by binary search
	length := int32(0)
	for step := maxLength / 2; step > 0; step /= 2 {
		if t.prefixLength(i, i+dir*(length+step)) > commonPrefix {
			length += step
		}
	}
	return i + dir*length
}

func (t *radixTree) findSplit(first, last int32) int32 {
	commonPrefix := t.prefixLength(first, last)
	// the furthest object that shares more than commonPrefix bits with the
	// first one, by binary search
	split := first
	step := last - first
	for {
		step = (step + 1) >> 1
		newSplit := split + step
		if newSplit < last {
			if t.prefixLength(first, newSplit) > commonPrefix {
				split = newSplit
			}
		}
		if step <= 1 {
			break
		}
	}
	return split
}

func (t *radixTree) build(internal int32) {
	first := internal
	last := t.rangeEnd(first)
	if first > last {
		first, last = last, first
	}
	split := t.findSplit(first, last)
	child1 := internal2Node(split)
	if split == first {
		child1 = leaf2Node(split)
	}
	split++
	child2 := internal2Node(split)
	if split == last {
		child2 = leaf2Node(split)
	}
	t.internalChildren[internal] = [2]int32{child1, child2}
	node := internal2Node(internal)
	t.nodeParent[child1] = node
	t.nodeParent[child2] = node
}

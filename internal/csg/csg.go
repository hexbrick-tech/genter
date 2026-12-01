// Package csg is the lazy CSG tree: Boolean operations are recorded and
// evaluated together, so that chains of the same operation are batched and
// meshes with disjoint bounding boxes are composed without a Boolean.
package csg

import (
	"sync"

	"github.com/hexbrick-tech/genter/internal/mesh"
)

// Ported from manifold/src/csg_tree.cpp

// evalMu serializes building and evaluating trees: evaluation records
// results in the nodes, and nodes may be shared between trees.
var evalMu sync.Mutex

// Node is a node of the CSG tree: a leaf holding a mesh, or an operation
// on its children. An evaluated operation keeps its result in place of its
// children (the C++ cache_), and is still an operation: a parent pushes a
// stack frame for it, which matters to the order of the parent's batch.
// But the C++ replaces a Manifold's node by the result leaf when the
// Manifold is evaluated, so later operations built from it see a leaf:
// handleLeaf is that leaf.
//
// The C++ flattens an operation into its parent's batch only if nothing
// else holds it (a shared_ptr use count). Go has no reference counts, so
// genter counts only the operations a node is a child of: as if callers
// drop the intermediate Manifolds they built a tree from, which is what
// `acc = acc.Add(x)` does.
type Node struct {
	leaf       bool
	impl       *mesh.Impl // the mesh of a leaf, or the result of an operation
	op         mesh.OpType
	children   []*Node
	parents    int32 // the operations this is a child of
	handleLeaf *Node
}

// Leaf returns a leaf holding impl.
func Leaf(impl *mesh.Impl) *Node { return &Node{leaf: true, impl: impl} }

// IsLeaf reports whether n is a leaf.
func (n *Node) IsLeaf() bool { return n.leaf }

// handle is the node a Manifold holding n refers to.
func (n *Node) handle() *Node {
	if n.handleLeaf != nil {
		return n.handleLeaf
	}
	return n
}

// NewOp returns the operation op on children, applied in order (for
// Subtract, the rest are subtracted from the first).
func NewOp(children []*Node, op mesh.OpType) *Node {
	evalMu.Lock()
	defer evalMu.Unlock()
	return newOp(children, op)
}

// newOp takes ownership of children, replacing evaluated Manifolds' nodes
// by their result leaves.
func newOp(children []*Node, op mesh.OpType) *Node {
	for i, c := range children {
		c = c.handle()
		children[i] = c
		c.parents++
	}
	return &Node{op: op, children: children}
}

// Boolean returns the operation op on n and second.
func (n *Node) Boolean(second *Node, op mesh.OpType) *Node {
	evalMu.Lock()
	defer evalMu.Unlock()
	n, second = n.handle(), second.handle()
	// CsgNode::Boolean: a leaf lets an operation second build the tree
	// when op commutes.
	if n.IsLeaf() && !second.IsLeaf() && (op == mesh.Add || op == mesh.Intersect) {
		return newOp([]*Node{second, n}, op)
	}
	return newOp([]*Node{n, second}, op)
}

// Impl evaluates n, if it is not already evaluated, and returns its mesh.
// It is the C++ Manifold::GetCsgLeafNode.
func (n *Node) Impl() *mesh.Impl {
	evalMu.Lock()
	defer evalMu.Unlock()
	if n.leaf {
		return n.impl
	}
	if n.impl == nil {
		n.toLeaf()
	}
	if n.handleLeaf == nil {
		n.handleLeaf = Leaf(n.impl)
	}
	return n.impl
}

// setResult records the result of the operation n, which replaces its
// children.
func (n *Node) setResult(impl *mesh.Impl) {
	for _, c := range n.children {
		c.parents--
	}
	n.impl = impl
	n.children = nil
}

// SimpleBoolean is the Boolean of two meshes.
func SimpleBoolean(a, b *mesh.Impl, op mesh.OpType) *mesh.Impl {
	return mesh.NewBoolean3(a, b, op).Result(op)
}

// heapNode is a mesh in BatchBoolean's heap, with its insertion order.
type heapNode struct {
	impl   *mesh.Impl
	serial uint64
}

// heapLess is the C++ MeshCompare: by vertex count, then insertion order.
// It is a strict total order, so a max-heap pops the same node however it
// is implemented.
func heapLess(a, b heapNode) bool {
	aVert, bVert := a.impl.NumVert(), b.impl.NumVert()
	if aVert != bVert {
		return aVert < bVert
	}
	return a.serial < b.serial
}

func heapPush(h []heapNode, x heapNode) []heapNode {
	h = append(h, x)
	i := len(h) - 1
	for i > 0 {
		p := (i - 1) / 2
		if !heapLess(h[p], h[i]) {
			break
		}
		h[p], h[i] = h[i], h[p]
		i = p
	}
	return h
}

// heapPop removes the greatest node.
func heapPop(h []heapNode) ([]heapNode, heapNode) {
	top := h[0]
	last := len(h) - 1
	h[0] = h[last]
	h = h[:last]
	i := 0
	for {
		l := 2*i + 1
		if l >= len(h) {
			break
		}
		c := l
		if r := l + 1; r < len(h) && heapLess(h[l], h[r]) {
			c = r
		}
		if !heapLess(h[i], h[c]) {
			break
		}
		h[i], h[c] = h[c], h[i]
		i = c
	}
	return h, top
}

// BatchBoolean applies op, Add or Intersect, to all of results, pairing
// the largest meshes first (the C++ comment says smallest, but its heap
// is a max-heap), four pairs per round as the sequential C++ does.
func BatchBoolean(op mesh.OpType, results []*mesh.Impl) *mesh.Impl {
	switch len(results) {
	case 0:
		return mesh.NewEmpty()
	case 1:
		return results[0]
	case 2:
		return SimpleBoolean(results[0], results[1], op)
	}
	h := make([]heapNode, 0, len(results))
	for i, r := range results {
		h = heapPush(h, heapNode{r, uint64(i)})
	}
	nextSerial := uint64(len(results))
	var tmp []heapNode
	for len(h) > 1 {
		for i := 0; i < 4 && len(h) > 1; i++ {
			var a, b heapNode
			h, a = heapPop(h)
			h, b = heapPop(h)
			tmp = append(tmp, heapNode{SimpleBoolean(a.impl, b.impl, op), nextSerial})
			nextSerial++
		}
		for _, r := range tmp {
			h = heapPush(h, r)
		}
		tmp = tmp[:0]
	}
	return h[0].impl
}

// kMaxUnionSize bounds BatchUnion's quadratic disjointness check: beyond
// it, the children are unioned in chunks from the back.
const kMaxUnionSize = 1000

// BatchUnion is the union of children, composing as many as possible:
// they are split greedily into sets with pairwise disjoint bounding boxes,
// each set is composed, and the results are unioned by BatchBoolean.
func BatchUnion(children []*mesh.Impl) *mesh.Impl {
	if len(children) == 0 {
		return mesh.NewEmpty()
	}
	children = append([]*mesh.Impl(nil), children...)
	for len(children) > 1 {
		start := 0
		if len(children) > kMaxUnionSize {
			start = len(children) - kMaxUnionSize
		}
		chunk := children[start:]
		var disjointSets [][]int
	outer:
		for i, ci := range chunk {
			for s, set := range disjointSets {
				disjoint := true
				for _, j := range set {
					if ci.BBox.DoesOverlap(chunk[j].BBox) {
						disjoint = false
						break
					}
				}
				if disjoint {
					disjointSets[s] = append(set, i)
					continue outer
				}
			}
			disjointSets = append(disjointSets, []int{i})
		}
		impls := make([]*mesh.Impl, 0, len(disjointSets))
		for _, set := range disjointSets {
			if len(set) == 1 {
				impls = append(impls, chunk[set[0]])
				continue
			}
			tmp := make([]*mesh.Impl, len(set))
			for k, j := range set {
				tmp[k] = chunk[j]
			}
			impls = append(impls, mesh.Compose(tmp))
		}
		children = append(children[:start], BatchBoolean(mesh.Add, impls))
		// move it to the front, as the chunks are taken from the back and
		// it should be quite complicated
		last := len(children) - 1
		children[0], children[last] = children[last], children[0]
	}
	return children[0]
}

// frame is the C++ CsgStackFrame: an operation being flattened into its
// parent's batch or evaluated.
type frame struct {
	finalize bool
	parentOp mesh.OpType
	posDest  *[]*mesh.Impl
	negDest  *[]*mesh.Impl
	node     *Node
	pos, neg []*mesh.Impl
}

// toLeaf evaluates the operation n and records its result. It is the C++
// CsgOpNode::ToLeafNode: a depth-first walk with an explicit stack, whose
// order decides the order of the batches and of the meshIDs.
//
// An operation is flattened into its parent's batch when it has the
// parent's operation and no other parent, or has a single child. Subtract
// is special: its first operand's negative children join its own, so
// (a - b) - c is a - (b + c), and the rest are flattened as a union, so
// a - (b + (c + d)) is a - (b + c + d).
func (n *Node) toLeaf() {
	stack := []*frame{{parentOp: n.op, node: n}}
	for len(stack) > 0 {
		f := stack[len(stack)-1]
		node := f.node
		if f.finalize {
			if node.impl == nil {
				node.setResult(evaluate(node.op, f))
			}
			if f.posDest != nil {
				*f.posDest = append(*f.posDest, node.impl)
			}
			stack = stack[:len(stack)-1]
			continue
		}
		if node.impl != nil {
			// evaluated: the C++ collapses an operation holding just its
			// result (this is not the root, whose result is returned
			// before the walk)
			*f.posDest = append(*f.posDest, node.impl)
			stack = stack[:len(stack)-1]
			continue
		}
		op := node.op
		canCollapse := f.posDest != nil &&
			((op == f.parentOp && node.parents <= 1) || len(node.children) == 1)
		posDest, negDest := &f.pos, &f.neg
		if canCollapse {
			stack = stack[:len(stack)-1]
			posDest, negDest = f.posDest, f.negDest
		} else {
			f.finalize = true
		}
		for i, child := range node.children {
			negative := op == mesh.Subtract && i != 0
			dest1 := posDest
			if negative {
				dest1 = negDest
			}
			var dest2 *[]*mesh.Impl
			if op == mesh.Subtract && i == 0 {
				dest2 = negDest
			}
			if child.leaf {
				*dest1 = append(*dest1, child.impl)
				continue
			}
			childOp := op
			if negative {
				childOp = mesh.Add
			}
			stack = append(stack, &frame{parentOp: childOp, posDest: dest1, negDest: dest2, node: child})
		}
	}
}

// evaluate applies op to a frame's batches.
func evaluate(op mesh.OpType, f *frame) *mesh.Impl {
	switch op {
	case mesh.Add:
		return BatchUnion(f.pos)
	case mesh.Intersect:
		return BatchBoolean(mesh.Intersect, f.pos)
	}
	if len(f.pos) == 0 {
		// nothing to subtract from
		return mesh.NewEmpty()
	}
	positive := BatchUnion(f.pos)
	if len(f.neg) == 0 {
		return positive
	}
	return SimpleBoolean(positive, BatchUnion(f.neg), mesh.Subtract)
}

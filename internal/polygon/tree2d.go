package polygon

import (
	"math"
	"slices"

	"github.com/hexbrick-tech/genter/internal/la"
)

// Ported from manifold/src/tree2d.h and manifold/src/tree2d.cpp

// A 2D tree, alternately split in x and y, stored in place: each range's
// middle element splits it.

func buildTwoDTreeImpl(points []PolyVert, sortX bool) {
	if sortX {
		slices.SortStableFunc(points, func(a, b PolyVert) int { return cmpLess(a.Pos[0], b.Pos[0]) })
	} else {
		slices.SortStableFunc(points, func(a, b PolyVert) int { return cmpLess(a.Pos[1], b.Pos[1]) })
	}
	if len(points) < 2 {
		return
	}
	buildTwoDTreeImpl(points[:len(points)/2], !sortX)
	buildTwoDTreeImpl(points[len(points)/2+1:], !sortX)
}

// cmpLess orders by a < b, as the C++ comparator (cmp.Compare would order
// NaNs differently).
func cmpLess(a, b float64) int {
	if a < b {
		return -1
	}
	if b < a {
		return 1
	}
	return 0
}

// BuildTwoDTree arranges points into the tree, in place.
func BuildTwoDTree(points []PolyVert) {
	if len(points) <= 8 {
		return
	}
	buildTwoDTreeImpl(points, true)
}

// QueryTwoDTree appends to out the index (into points) of every point in r.
func QueryTwoDTree(points []PolyVert, r Rect, out []int32) []int32 {
	if len(points) <= 8 {
		for i := range points {
			if r.Contains(points[i].Pos) {
				out = append(out, int32(i))
			}
		}
		return out
	}
	inf := math.Inf(1)
	current := Rect{la.Vec2{-inf, -inf}, la.Vec2{inf, inf}}

	level := 0
	lo, hi := 0, len(points) // the current view
	var rectStack [64]Rect
	var viewStack [64][2]int
	var levelStack [64]int
	stackPointer := 0

	for {
		if hi-lo <= 8 {
			for i := lo; i < hi; i++ {
				if r.Contains(points[i].Pos) {
					out = append(out, int32(i))
				}
			}
			stackPointer--
			if stackPointer < 0 {
				break
			}
			level = levelStack[stackPointer]
			lo, hi = viewStack[stackPointer][0], viewStack[stackPointer][1]
			current = rectStack[stackPointer]
			continue
		}

		// conceptual left and right trees
		left := current
		right := current
		mid := lo + (hi-lo)/2
		middle := points[mid]
		if level%2 == 0 {
			left.Max[0] = middle.Pos[0]
			right.Min[0] = middle.Pos[0]
		} else {
			left.Max[1] = middle.Pos[1]
			right.Min[1] = middle.Pos[1]
		}

		if r.Contains(middle.Pos) {
			out = append(out, int32(mid))
		}
		if left.DoesOverlap(r) {
			if right.DoesOverlap(r) {
				rectStack[stackPointer] = right
				viewStack[stackPointer] = [2]int{mid + 1, hi}
				levelStack[stackPointer] = level + 1
				stackPointer++
			}
			current = left
			hi = mid
			level++
		} else {
			current = right
			lo = mid + 1
			level++
		}
	}
	return out
}

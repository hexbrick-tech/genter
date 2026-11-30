package spatial

import (
	"cmp"
	"math/rand/v2"
	"slices"
	"testing"

	"github.com/hexbrick-tech/genter/internal/la"
)

func TestMortonCode(t *testing.T) {
	box := la.Box{Min: la.Vec3{0, 0, 0}, Max: la.Vec3{1, 1, 1}}
	if c := MortonCode(la.Vec3{0, 0, 0}, box); c != 0 {
		t.Errorf("origin = %#x", c)
	}
	if c := MortonCode(la.Vec3{1, 1, 1}, box); c != 0x3FFFFFFF {
		t.Errorf("far corner = %#x", c)
	}
	if c := MortonCode(la.NaN3(), box); c != NoCode {
		t.Errorf("NaN = %#x", c)
	}
	// x is the most significant of each triple
	if c := MortonCode(la.Vec3{1, 0, 0}, box); c != 0x24924924 {
		t.Errorf("x = %#x", c)
	}
}

// SortByKey must give exactly the stable order.
func FuzzSortByKey(f *testing.F) {
	f.Add(uint64(1), 10, uint32(4))
	f.Add(uint64(2), 1000, uint32(0xFFFFFFFF))
	f.Fuzz(func(t *testing.T, seed uint64, n int, mask uint32) {
		if n < 0 || n > 5000 {
			return
		}
		r := rand.New(rand.NewPCG(seed, 0))
		keys := make([]uint32, n)
		for i := range keys {
			keys[i] = r.Uint32() & mask
		}
		got := make([]int32, n)
		SortByKey(keys, got, nil)
		want := make([]int32, n)
		for i := range want {
			want[i] = int32(i)
		}
		slices.SortStableFunc(want, func(a, b int32) int { return cmp.Compare(keys[a], keys[b]) })
		if !slices.Equal(got, want) {
			t.Fatalf("SortByKey differs from the stable sort")
		}
	})
}

// The collider must find exactly the overlapping pairs.
func FuzzCollider(f *testing.F) {
	f.Add(uint64(1), 50, 40)
	f.Add(uint64(7), 1, 3)
	f.Fuzz(func(t *testing.T, seed uint64, nLeaf, nQuery int) {
		if nLeaf < 1 || nLeaf > 500 || nQuery < 0 || nQuery > 200 {
			return
		}
		r := rand.New(rand.NewPCG(seed, 1))
		randBox := func() la.Box {
			c := la.Vec3{r.Float64(), r.Float64(), r.Float64()}
			h := la.Vec3{r.Float64() * 0.1, r.Float64() * 0.1, r.Float64() * 0.1}
			return la.Box{Min: c.Sub(h), Max: c.Add(h)}
		}
		leaves := make([]la.Box, nLeaf)
		codes := make([]uint32, nLeaf)
		unit := la.Box{Min: la.Vec3{}, Max: la.Vec3{1, 1, 1}}
		for i := range leaves {
			leaves[i] = randBox()
			codes[i] = MortonCode(leaves[i].Center(), unit)
		}
		order := make([]int32, nLeaf)
		SortByKey(codes, order, nil)
		sortedLeaves := make([]la.Box, nLeaf)
		sortedCodes := make([]uint32, nLeaf)
		for i, o := range order {
			sortedLeaves[i], sortedCodes[i] = leaves[o], codes[o]
		}
		c := NewCollider(sortedLeaves, sortedCodes)
		queries := make([]la.Box, nQuery)
		for i := range queries {
			queries[i] = randBox()
		}
		got := c.CollideBoxes(queries, false, nil)
		var want []Pair
		if nLeaf > 1 { // a single leaf has no internal node, and no collisions
			for q, qb := range queries {
				for l, lb := range sortedLeaves {
					if lb.DoesOverlap(qb) {
						want = append(want, Pair{int32(q), int32(l)})
					}
				}
			}
		}
		byPair := func(a, b Pair) int {
			if c := cmp.Compare(a.Query, b.Query); c != 0 {
				return c
			}
			return cmp.Compare(a.Leaf, b.Leaf)
		}
		slices.SortFunc(got, byPair)
		if !slices.Equal(got, want) {
			t.Fatalf("got %d pairs, want %d", len(got), len(want))
		}
		if nLeaf > 1 {
			bb := c.BoundingBox()
			for _, l := range sortedLeaves {
				if bb.Union(l) != bb {
					t.Fatalf("bounding box %v does not contain %v", bb, l)
				}
			}
		}
	})
}

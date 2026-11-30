// Package spatial holds the Morton codes, the radix sort that orders by
// them, and the collider: the BVH over Morton-sorted boxes that finds
// overlapping pairs.
package spatial

import (
	"math"

	"github.com/hexbrick-tech/genter/internal/la"
)

// Ported from manifold/src/collider.h (SpreadBits3, MortonCode) and
// manifold/src/sort.cpp (kNoCode)

// NoCode is the Morton code of a removed element (a NaN position): it sorts
// after every real code, which use only the low 30 bits.
const NoCode uint32 = 0xFFFFFFFF

func spreadBits3(v uint32) uint32 {
	v = 0xFF0000FF & (v * 0x00010001)
	v = 0x0F00F00F & (v * 0x00000101)
	v = 0xC30C30C3 & (v * 0x00000011)
	v = 0x49249249 & (v * 0x00000005)
	return v
}

// MortonCode is the 30-bit Morton code of position within bBox, or NoCode
// if position is NaN (a removed vertex).
func MortonCode(position la.Vec3, bBox la.Box) uint32 {
	if math.IsNaN(position[0]) {
		return NoCode
	}
	return ColliderMortonCode(position, bBox)
}

// ColliderMortonCode is Collider::MortonCode: no NaN check.
func ColliderMortonCode(position la.Vec3, bBox la.Box) uint32 {
	xyz := position.Sub(bBox.Min).Div(bBox.Max.Sub(bBox.Min))
	xyz = la.Min(la.Splat3(1023), la.Max(la.Vec3{}, xyz.Scale(1024)))
	x := spreadBits3(uint32(xyz[0]))
	y := spreadBits3(uint32(xyz[1]))
	z := spreadBits3(uint32(xyz[2]))
	return x*4 + y*2 + z
}

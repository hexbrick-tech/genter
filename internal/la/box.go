package la

import "math"

// Ported from manifold/include/manifold/common.h (struct Box)

// Box is an axis-aligned box. The zero-size default from EmptyBox has Min
// at +Inf and Max at -Inf, so that any Union with a point gives that point.
type Box struct {
	Min, Max Vec3
}

// EmptyBox is Manifold's default Box: it contains nothing.
func EmptyBox() Box {
	inf := math.Inf(1)
	return Box{Min: Vec3{inf, inf, inf}, Max: Vec3{-inf, -inf, -inf}}
}

// NewBox returns the box that contains p1 and p2.
func NewBox(p1, p2 Vec3) Box { return Box{Min: Min(p1, p2), Max: Max(p1, p2)} }

// Size is Max - Min.
func (b Box) Size() Vec3 { return b.Max.Sub(b.Min) }

// Center is 0.5 * (Max + Min).
func (b Box) Center() Vec3 { return b.Max.Add(b.Min).Scale(0.5) }

// Scale is the largest absolute coordinate of any point in the box.
func (b Box) Scale() float64 {
	absMax := Max(Abs(b.Min), Abs(b.Max))
	return MaxF(absMax[0], MaxF(absMax[1], absMax[2]))
}

// Contains reports whether p is in the box, including its boundary.
func (b Box) Contains(p Vec3) bool {
	return p[0] >= b.Min[0] && p[1] >= b.Min[1] && p[2] >= b.Min[2] &&
		b.Max[0] >= p[0] && b.Max[1] >= p[1] && b.Max[2] >= p[2]
}

// UnionPoint grows the box to contain p.
func (b *Box) UnionPoint(p Vec3) {
	b.Min = Min(b.Min, p)
	b.Max = Max(b.Max, p)
}

// Union returns the box that contains b and o.
func (b Box) Union(o Box) Box { return Box{Min: Min(b.Min, o.Min), Max: Max(b.Max, o.Max)} }

// Transform maps the box by an axis-aligned transform (rotations that are
// multiples of 90°); any other transform gives a box that may not bound.
func (b Box) Transform(m Mat3x4) Box {
	minT := m.MulPoint(b.Min)
	maxT := m.MulPoint(b.Max)
	return Box{Min: Min(minT, maxT), Max: Max(minT, maxT)}
}

// DoesOverlap reports whether b and o overlap, including touching.
func (b Box) DoesOverlap(o Box) bool {
	return b.Min[0] <= o.Max[0] && b.Min[1] <= o.Max[1] && b.Min[2] <= o.Max[2] &&
		b.Max[0] >= o.Min[0] && b.Max[1] >= o.Min[1] && b.Max[2] >= o.Min[2]
}

// DoesOverlapXY reports whether p, projected along z, falls within the box's
// XY extent, including its boundary.
func (b Box) DoesOverlapXY(p Vec3) bool {
	return p[0] <= b.Max[0] && p[0] >= b.Min[0] && p[1] <= b.Max[1] && p[1] >= b.Min[1]
}

// IsFinite reports whether both corners are finite.
func (b Box) IsFinite() bool { return AllFinite(b.Min) && AllFinite(b.Max) }

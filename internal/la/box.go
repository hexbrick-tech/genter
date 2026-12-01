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
	return MaxF(absMax.X, MaxF(absMax.Y, absMax.Z))
}

// Contains reports whether p is in the box, including its boundary.
func (b Box) Contains(p Vec3) bool {
	return p.X >= b.Min.X && p.Y >= b.Min.Y && p.Z >= b.Min.Z &&
		b.Max.X >= p.X && b.Max.Y >= p.Y && b.Max.Z >= p.Z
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
	return b.Min.X <= o.Max.X && b.Min.Y <= o.Max.Y && b.Min.Z <= o.Max.Z &&
		b.Max.X >= o.Min.X && b.Max.Y >= o.Min.Y && b.Max.Z >= o.Min.Z
}

// DoesOverlapXY reports whether p, projected along z, falls within the box's
// XY extent, including its boundary.
func (b Box) DoesOverlapXY(p Vec3) bool {
	return p.X <= b.Max.X && p.X >= b.Min.X && p.Y <= b.Max.Y && p.Y >= b.Min.Y
}

// IsFinite reports whether both corners are finite.
func (b Box) IsFinite() bool { return AllFinite(b.Min) && AllFinite(b.Max) }

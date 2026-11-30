// Package la holds the small fixed-size vectors and matrices genter works
// with, and the axis-aligned Box.
//
// The operations follow Manifold's linalg.h (include/manifold/linalg.h)
// term for term: a dot product is ((0 + x*x') + y*y') + z*z', a matrix times
// a vector sums its columns left to right, and min/max are a < b ? a : b.
// Every product is wrapped in float64() so that the Go compiler never fuses
// it into an FMA (the Go spec allows fusion even across statements; only an
// explicit conversion prevents it). internal/robust builds its predicates on
// these, so their order must not change.
package la

import "math"

// Vec2 is a 2D vector of float64.
type Vec2 [2]float64

// Vec3 is a 3D vector of float64.
type Vec3 [3]float64

// Vec4 is a 4D vector of float64.
type Vec4 [4]float64

// IVec3 is a triple of int32 indices, such as the vertices of a triangle.
type IVec3 [3]int32

// Mat3 is a 3x3 matrix stored by column.
type Mat3 [3]Vec3

// Mat3x4 is an affine transform: 3 rows and 4 columns, stored by column
// (the 4th column is the translation).
type Mat3x4 [4]Vec3

// Mat2x3 has 2 rows and 3 columns, stored by column: it maps a Vec3 to a
// Vec2.
type Mat2x3 [3]Vec2

// Identity3x4 is the identity transform.
var Identity3x4 = Mat3x4{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}, {0, 0, 0}}

// Splat3 returns a Vec3 with every component s.
func Splat3(s float64) Vec3 { return Vec3{s, s, s} }

// NaN3 returns a Vec3 of NaNs, which marks a vertex for removal.
func NaN3() Vec3 { n := math.NaN(); return Vec3{n, n, n} }

func (a Vec3) Add(b Vec3) Vec3 { return Vec3{a[0] + b[0], a[1] + b[1], a[2] + b[2]} }
func (a Vec3) Sub(b Vec3) Vec3 { return Vec3{a[0] - b[0], a[1] - b[1], a[2] - b[2]} }
func (a Vec3) Neg() Vec3       { return Vec3{-a[0], -a[1], -a[2]} }

// Mul multiplies component by component.
func (a Vec3) Mul(b Vec3) Vec3 {
	return Vec3{float64(a[0] * b[0]), float64(a[1] * b[1]), float64(a[2] * b[2])}
}

// Div divides component by component.
func (a Vec3) Div(b Vec3) Vec3 { return Vec3{a[0] / b[0], a[1] / b[1], a[2] / b[2]} }

// Scale multiplies every component by s.
func (a Vec3) Scale(s float64) Vec3 {
	return Vec3{float64(a[0] * s), float64(a[1] * s), float64(a[2] * s)}
}

// DivS divides every component by s.
func (a Vec3) DivS(s float64) Vec3 { return Vec3{a[0] / s, a[1] / s, a[2] / s} }

// AddS adds s to every component.
func (a Vec3) AddS(s float64) Vec3 { return Vec3{a[0] + s, a[1] + s, a[2] + s} }

// SubS subtracts s from every component.
func (a Vec3) SubS(s float64) Vec3 { return Vec3{a[0] - s, a[1] - s, a[2] - s} }

// Dot is ((0 + a.x*b.x) + a.y*b.y) + a.z*b.z, as linalg's sum(a*b).
func Dot(a, b Vec3) float64 {
	s := 0 + float64(a[0]*b[0])
	s = s + float64(a[1]*b[1])
	return s + float64(a[2]*b[2])
}

// Cross is the cross product a × b.
func Cross(a, b Vec3) Vec3 {
	return Vec3{
		float64(a[1]*b[2]) - float64(a[2]*b[1]),
		float64(a[2]*b[0]) - float64(a[0]*b[2]),
		float64(a[0]*b[1]) - float64(a[1]*b[0]),
	}
}

// Length2 is Dot(a, a).
func Length2(a Vec3) float64 { return Dot(a, a) }

// Length is the Euclidean length of a.
func Length(a Vec3) float64 { return math.Sqrt(Length2(a)) }

// Normalize divides a by its length; a zero vector gives NaNs.
func Normalize(a Vec3) Vec3 { return a.DivS(Length(a)) }

// SafeNormalize is Normalize, but a vector that cannot be normalized gives
// zero (shared.h).
func SafeNormalize(a Vec3) Vec3 {
	v := Normalize(a)
	if !IsFinite(v[0]) {
		return Vec3{}
	}
	return v
}

// Distance2 is the squared distance from a to b.
func Distance2(a, b Vec3) float64 { return Length2(b.Sub(a)) }

// Min is linalg's min: a < b ? a : b, per component (a NaN in a gives b).
func Min(a, b Vec3) Vec3 { return Vec3{minf(a[0], b[0]), minf(a[1], b[1]), minf(a[2], b[2])} }

// Max is linalg's max: a < b ? b : a, per component (a NaN in a gives a).
func Max(a, b Vec3) Vec3 { return Vec3{maxf(a[0], b[0]), maxf(a[1], b[1]), maxf(a[2], b[2])} }

// Abs is the absolute value, per component.
func Abs(a Vec3) Vec3 { return Vec3{math.Abs(a[0]), math.Abs(a[1]), math.Abs(a[2])} }

func minf(a, b float64) float64 {
	if a < b {
		return a
	}
	return b
}

func maxf(a, b float64) float64 {
	if a < b {
		return b
	}
	return a
}

// MinF is linalg's scalar min: a < b ? a : b.
func MinF(a, b float64) float64 { return minf(a, b) }

// MaxF is linalg's scalar max: a < b ? b : a.
func MaxF(a, b float64) float64 { return maxf(a, b) }

// IsFinite reports whether x is neither infinite nor NaN.
func IsFinite(x float64) bool { return x-x == 0 }

// AllFinite reports whether every component of a is finite.
func AllFinite(a Vec3) bool { return IsFinite(a[0]) && IsFinite(a[1]) && IsFinite(a[2]) }

func (a Vec2) Add(b Vec2) Vec2 { return Vec2{a[0] + b[0], a[1] + b[1]} }
func (a Vec2) Sub(b Vec2) Vec2 { return Vec2{a[0] - b[0], a[1] - b[1]} }

// Scale multiplies every component by s.
func (a Vec2) Scale(s float64) Vec2 { return Vec2{float64(a[0] * s), float64(a[1] * s)} }

// Dot2 is (0 + a.x*b.x) + a.y*b.y.
func Dot2(a, b Vec2) float64 {
	s := 0 + float64(a[0]*b[0])
	return s + float64(a[1]*b[1])
}

// Length2D is the Euclidean length of a.
func Length2D(a Vec2) float64 { return math.Sqrt(Dot2(a, a)) }

// MulVec3 is m * v: ((col0*v.x + col1*v.y) + col2*v.z).
func (m Mat3) MulVec3(v Vec3) Vec3 {
	var r Vec3
	for i := 0; i < 3; i++ {
		s := float64(m[0][i]*v[0]) + float64(m[1][i]*v[1])
		r[i] = s + float64(m[2][i]*v[2])
	}
	return r
}

// Mul is the matrix product m * n.
func (m Mat3) Mul(n Mat3) Mat3 { return Mat3{m.MulVec3(n[0]), m.MulVec3(n[1]), m.MulVec3(n[2])} }

// Scale multiplies every entry by s.
func (m Mat3) Scale(s float64) Mat3 { return Mat3{m[0].Scale(s), m[1].Scale(s), m[2].Scale(s)} }

// Transpose returns the transpose of m.
func (m Mat3) Transpose() Mat3 {
	return Mat3{
		{m[0][0], m[1][0], m[2][0]},
		{m[0][1], m[1][1], m[2][1]},
		{m[0][2], m[1][2], m[2][2]},
	}
}

// Determinant follows linalg's expansion along the first column.
func (m Mat3) Determinant() float64 {
	x, y, z := m[0], m[1], m[2]
	t0 := float64(x[0] * (float64(y[1]*z[2]) - float64(z[1]*y[2])))
	t1 := float64(x[1] * (float64(y[2]*z[0]) - float64(z[2]*y[0])))
	t2 := float64(x[2] * (float64(y[0]*z[1]) - float64(z[0]*y[1])))
	return (t0 + t1) + t2
}

// adjugate follows linalg's adjugate for 3x3.
func (m Mat3) adjugate() Mat3 {
	x, y, z := m[0], m[1], m[2]
	d := func(a, b, c, e float64) float64 { return float64(a*b) - float64(c*e) }
	return Mat3{
		{d(y[1], z[2], z[1], y[2]), d(z[1], x[2], x[1], z[2]), d(x[1], y[2], y[1], x[2])},
		{d(y[2], z[0], z[2], y[0]), d(z[2], x[0], x[2], z[0]), d(x[2], y[0], y[2], x[0])},
		{d(y[0], z[1], z[0], y[1]), d(z[0], x[1], x[0], z[1]), d(x[0], y[1], y[0], x[1])},
	}
}

// Inverse is adjugate(m) / determinant(m), as linalg.
func (m Mat3) Inverse() Mat3 {
	a := m.adjugate()
	det := m.Determinant()
	return Mat3{a[0].DivS(det), a[1].DivS(det), a[2].DivS(det)}
}

// Mat3 returns the 3x3 part of m.
func (m Mat3x4) Mat3() Mat3 { return Mat3{m[0], m[1], m[2]} }

// MulPoint is m * vec4(p, 1): (((col0*x + col1*y) + col2*z) + col3*1).
func (m Mat3x4) MulPoint(p Vec3) Vec3 {
	var r Vec3
	for i := 0; i < 3; i++ {
		s := float64(m[0][i]*p[0]) + float64(m[1][i]*p[1])
		s = s + float64(m[2][i]*p[2])
		r[i] = s + float64(m[3][i]*1.0)
	}
	return r
}

// Compose is m * Mat4(n): the transform n followed by m.
func (m Mat3x4) Compose(n Mat3x4) Mat3x4 {
	var r Mat3x4
	for c := 0; c < 3; c++ {
		r[c] = m.mulVec4(n[c], 0)
	}
	r[3] = m.mulVec4(n[3], 1)
	return r
}

func (m Mat3x4) mulVec4(v Vec3, w float64) Vec3 {
	var r Vec3
	for i := 0; i < 3; i++ {
		s := float64(m[0][i]*v[0]) + float64(m[1][i]*v[1])
		s = s + float64(m[2][i]*v[2])
		r[i] = s + float64(m[3][i]*w)
	}
	return r
}

// AllFinite reports whether every entry of m is finite.
func (m Mat3x4) AllFinite() bool {
	return AllFinite(m[0]) && AllFinite(m[1]) && AllFinite(m[2]) && AllFinite(m[3])
}

// MulVec3 is m * v: ((col0*v.x + col1*v.y) + col2*v.z).
func (m Mat2x3) MulVec3(v Vec3) Vec2 {
	var r Vec2
	for i := 0; i < 2; i++ {
		s := float64(m[0][i]*v[0]) + float64(m[1][i]*v[1])
		r[i] = s + float64(m[2][i]*v[2])
	}
	return r
}

// NormalTransform is the transform for normals that goes with transform:
// inverse(transpose(mat3(transform))) (shared.h).
func NormalTransform(transform Mat3x4) Mat3 {
	return transform.Mat3().Transpose().Inverse()
}

// StdMin is C++ std::min: b < a ? b : a (a NaN in b gives a). It differs
// from MinF, linalg's min, in which argument wins on NaN and on ±0.
func StdMin(a, b float64) float64 {
	if b < a {
		return b
	}
	return a
}

// StdMax is C++ std::max: a < b ? b : a, which is the same as MaxF.
func StdMax(a, b float64) float64 {
	if a < b {
		return b
	}
	return a
}

// FloatEpsilon is std::numeric_limits<float>::epsilon().
const FloatEpsilon = 1.1920928955078125e-07

// Precision is Manifold's kPrecision (utils.h): the relative size of
// epsilon against the bounding box.
const Precision = 1e-12

// Pi is kPi.
const Pi = 3.14159265358979323846264338327950288

package la

import (
	"math"
	"testing"
)

func TestDotMatchesLinalgOrder(t *testing.T) {
	// linalg's sum starts from +0, so a sum of -0s is +0
	negZero := math.Copysign(0, -1)
	d := Dot(Vec3{negZero, negZero, negZero}, Vec3{1, 1, 1})
	if math.Signbit(d) {
		t.Errorf("Dot of -0s = -0, want +0")
	}
	// left to right: (1e16 + 1) - 1e16 loses the 1
	if got := Dot(Vec3{1e16, 1, -1e16}, Vec3{1, 1, 1}); got != 0 {
		t.Errorf("Dot = %g, want 0 (left-to-right rounding)", got)
	}
}

func TestMinMaxNaN(t *testing.T) {
	n := math.NaN()
	// linalg: a < b ? a : b
	if got := MinF(n, 1); got != 1 {
		t.Errorf("MinF(NaN, 1) = %g", got)
	}
	if got := MinF(1, n); !math.IsNaN(got) {
		t.Errorf("MinF(1, NaN) = %g", got)
	}
	// std::min: b < a ? b : a
	if got := StdMin(1, n); got != 1 {
		t.Errorf("StdMin(1, NaN) = %g", got)
	}
	if got := StdMin(n, 1); !math.IsNaN(got) {
		t.Errorf("StdMin(NaN, 1) = %g", got)
	}
}

func TestBox(t *testing.T) {
	b := EmptyBox()
	b.UnionPoint(Vec3{1, -2, 3})
	b.UnionPoint(Vec3{-1, 2, 0})
	if b.Min != (Vec3{-1, -2, 0}) || b.Max != (Vec3{1, 2, 3}) {
		t.Errorf("box = %v", b)
	}
	if b.Scale() != 3 {
		t.Errorf("Scale = %g", b.Scale())
	}
	if !b.DoesOverlap(Box{Min: Vec3{1, 2, 3}, Max: Vec3{4, 4, 4}}) {
		t.Error("touching boxes should overlap")
	}
	if b.DoesOverlap(Box{Min: Vec3{1.5, 0, 0}, Max: Vec3{4, 4, 4}}) {
		t.Error("separate boxes overlap")
	}
	rot := Mat3x4{{0, 1, 0}, {-1, 0, 0}, {0, 0, 1}, {10, 0, 0}} // 90° about z, then +10 x
	r := b.Transform(rot)
	if r.Min != (Vec3{8, -1, 0}) || r.Max != (Vec3{12, 1, 3}) {
		t.Errorf("rotated box = %v", r)
	}
}

func FuzzInverse(f *testing.F) {
	f.Add(1.0, 2.0, 3.0, 0.5, -1.0, 4.0, 2.0, 0.0, 1.0)
	f.Fuzz(func(t *testing.T, a, b, c, d, e, g, h, i, j float64) {
		m := Mat3{{a, b, c}, {d, e, g}, {h, i, j}}
		for _, col := range m {
			for _, x := range [3]float64{col.X, col.Y, col.Z} {
				if !IsFinite(x) || math.Abs(x) > 1e6 || (x != 0 && math.Abs(x) < 1e-6) {
					return
				}
			}
		}
		det := m.Determinant()
		if math.Abs(det) < 1e-3 {
			return
		}
		p := m.Mul(m.Inverse())
		for col := range 3 {
			for row := range 3 {
				want := 0.0
				if col == row {
					want = 1
				}
				if math.Abs(p[col].At(row)-want) > 1e-6 {
					t.Fatalf("m * inverse(m) = %v", p)
				}
			}
		}
	})
}

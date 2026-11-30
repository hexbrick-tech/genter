package robust

import (
	"math"
	"testing"

	"github.com/hexbrick-tech/genter/internal/la"
)

func TestCCW(t *testing.T) {
	tests := []struct {
		p0, p1, p2 la.Vec2
		tol        float64
		want       int
	}{
		{la.Vec2{0, 0}, la.Vec2{1, 0}, la.Vec2{0, 1}, 0, 1},
		{la.Vec2{0, 0}, la.Vec2{0, 1}, la.Vec2{1, 0}, 0, -1},
		{la.Vec2{0, 0}, la.Vec2{1, 0}, la.Vec2{2, 0}, 0, 0},
		// within tolerance of colinear
		{la.Vec2{0, 0}, la.Vec2{1, 0}, la.Vec2{2, 1e-9}, 1e-6, 0},
		{la.Vec2{0, 0}, la.Vec2{1, 0}, la.Vec2{2, 1e-9}, 0, 1},
		// coincident points
		{la.Vec2{1, 1}, la.Vec2{1, 1}, la.Vec2{1, 1}, 0, 0},
	}
	for _, tt := range tests {
		if got := CCW(tt.p0, tt.p1, tt.p2, tt.tol); got != tt.want {
			t.Errorf("CCW(%v, %v, %v, %g) = %d, want %d", tt.p0, tt.p1, tt.p2, tt.tol, got, tt.want)
		}
	}
}

func TestGetAxisAlignedProjection(t *testing.T) {
	tests := []struct {
		normal la.Vec3
		p      la.Vec3
		want   la.Vec2
	}{
		{la.Vec3{0, 0, 1}, la.Vec3{1, 2, 3}, la.Vec2{1, 2}},
		{la.Vec3{0, 0, -1}, la.Vec3{1, 2, 3}, la.Vec2{-1, 2}},
		{la.Vec3{0, 1, 0}, la.Vec3{1, 2, 3}, la.Vec2{3, 1}},
		{la.Vec3{0, -1, 0}, la.Vec3{1, 2, 3}, la.Vec2{-3, 1}},
		{la.Vec3{1, 0, 0}, la.Vec3{1, 2, 3}, la.Vec2{2, 3}},
		{la.Vec3{-1, 0, 0}, la.Vec3{1, 2, 3}, la.Vec2{-2, 3}},
		// ties go to the later case in the C++ order: x
		{la.Vec3{1, 1, 1}, la.Vec3{1, 2, 3}, la.Vec2{2, 3}},
	}
	for _, tt := range tests {
		if got := GetAxisAlignedProjection(tt.normal).MulVec3(tt.p); got != tt.want {
			t.Errorf("project %v along %v = %v, want %v", tt.p, tt.normal, got, tt.want)
		}
	}
}

func TestShadows(t *testing.T) {
	if !Shadows(1, 2, 1) || Shadows(2, 1, -1) || !Shadows(1, 1, -1) || Shadows(1, 1, 1) {
		t.Error("Shadows")
	}
}

func TestAcosSpecial(t *testing.T) {
	tests := []struct{ x, want float64 }{
		{1, 0},
		{-1, math.Pi},
		{0, math.Pi / 2},
		{0.5, math.Pi / 3},
		{-0.5, 2 * math.Pi / 3},
	}
	for _, tt := range tests {
		if got := Acos(tt.x); math.Abs(got-tt.want) > 4e-16 {
			t.Errorf("Acos(%g) = %.17g, want %.17g", tt.x, got, tt.want)
		}
	}
	for _, x := range []float64{1.0000001, -2, math.Inf(1), math.NaN()} {
		if got := Acos(x); !math.IsNaN(got) {
			t.Errorf("Acos(%g) = %g, want NaN", x, got)
		}
	}
}

// acosGolden is acos from glibc (via Python's math.acos), which agrees
// with musl's to within an ulp.
var acosGolden = [][2]float64{
	{-1.0, 3.141592653589793},
	{-0.999999999, 3.1415479322308717},
	{-0.9999, 3.127450400112281},
	{-0.99, 3.000053180265366},
	{-0.9, 2.6905658417935308},
	{-0.75, 2.4188584057763776},
	{-0.5000001, 2.0943952178632532},
	{-0.5, 2.0943951023931957},
	{-0.4999999, 2.0943949869231453},
	{-0.3, 1.8754889808102941},
	{-0.1, 1.6709637479564565},
	{-1e-08, 1.5707963367948967},
	{-1e-17, 1.5707963267948966},
	{0.0, 1.5707963267948966},
	{1e-300, 1.5707963267948966},
	{1e-17, 1.5707963267948966},
	{1e-08, 1.5707963167948966},
	{0.1, 1.4706289056333368},
	{0.3, 1.2661036727794992},
	{0.4999999, 1.0471976666666478},
	{0.5, 1.0471975511965979},
	{0.5000001, 1.0471974357265401},
	{0.75, 0.7227342478134157},
	{0.9, 0.45102681179626236},
	{0.99, 0.1415394733244273},
	{0.9999, 0.014142253477512098},
	{0.999999, 0.0014142136802445852},
	{0.999999999, 4.4721358921319356e-05},
	{0.9999999999999998, 2.1073424255447017e-08},
	{1.0, 0.0},
	{0.24580338977940386, 1.3224479030823082},
	{0.4835739785214588, 1.0660630674283416},
	{0.5903871311313933, 0.9392579251625776},
	{0.8849005675541006, 0.48451583419510014},
	{0.4797971494798614, 1.0703728294564232},
	{0.844649993330834, 0.5648853256496417},
	{-0.9419895434327705, 2.79930573610506},
	{-0.0687546912437893, 1.6396053032120634},
	{0.8867134339966274, 0.48060921802538653},
	{0.2979491062738484, 1.2682528689180954},
	{0.8018009835012454, 0.640493434357459},
	{-0.7735880706937113, 2.4552802699241543},
	{-0.06186190443567252, 1.6326977558383138},
	{-0.5068543347603394, 2.102328056375414},
	{0.08752171847186085, 1.4831624845908271},
	{0.14788237585620156, 1.42236956488642},
	{-0.9737716208221956, 2.912054671681297},
	{-0.5665403990723037, 2.173097721051444},
	{-0.44103526797777937, 2.027548188766753},
	{0.8326907436171038, 0.5868470153946491},
	{0.5314509032582835, 1.010483869226864},
	{-0.6807915752839235, 2.3196391019830562},
	{0.594293982862409, 0.9344088232316186},
	{-0.7224651632021937, 2.3781574644377828},
	{0.2349050409322333, 1.3336754525263617},
	{-0.7466015348994606, 2.4137352674431236},
	{-0.9964502755949307, 3.057309482246631},
	{0.7428094894485642, 0.7335392983006321},
	{-0.5810872350097642, 2.190860311363421},
	{-0.5690376615505355, 2.176131422876181},
}

func TestAcosGolden(t *testing.T) {
	for _, g := range acosGolden {
		x, want := g[0], g[1]
		got := Acos(x)
		ulp := math.Nextafter(want, math.Inf(1)) - want
		if math.Abs(got-want) > ulp {
			t.Errorf("Acos(%.17g) = %.17g, glibc %.17g", x, got, want)
		}
	}
}

// Go's math.Acos is accurate only away from ±1 (it goes through 1 - x*x),
// so it is a reference only for |x| <= 0.5.
func FuzzAcos(f *testing.F) {
	for _, x := range []float64{-0.5, -0.3, -1e-9, 0, 1e-300, 0.3, 0.5} {
		f.Add(x)
	}
	f.Fuzz(func(t *testing.T, x float64) {
		if math.IsNaN(x) || x < -0.5 || x > 0.5 {
			return
		}
		got, want := Acos(x), math.Acos(x)
		ulp := math.Nextafter(want, math.Inf(1)) - want
		if math.Abs(got-want) > 2*ulp {
			t.Errorf("Acos(%.17g) = %.17g, math.Acos = %.17g", x, got, want)
		}
	})
}

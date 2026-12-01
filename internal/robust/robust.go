// Package robust holds the expressions that decide topology: orientation
// tests, symbolic perturbation and the deterministic trigonometry they rely
// on.
//
// Manifold is robust not because these are exact, but because the same
// expression always gives the same answer. Every function here is written in
// the same operation order as the C++ code it names. Do not refactor the
// algebra (factor, reorder or combine terms), and keep every product wrapped
// in float64() so that it is never fused into an FMA.
package robust

import (
	"math"

	"github.com/hexbrick-tech/genter/internal/la"
)

// Ported from manifold/src/utils.h (CCW)

// CCW reports whether p0, p1, p2 wind counter-clockwise (1), clockwise (-1),
// or are colinear within tol (0).
func CCW(p0, p1, p2 la.Vec2, tol float64) int {
	v1 := p1.Sub(p0)
	v2 := p2.Sub(p0)
	area := float64(v1[0]*v2[1]) - float64(v1[1]*v2[0])
	base2 := la.MaxF(la.Dot2(v1, v1), la.Dot2(v2, v2))
	if float64(float64(area*area)*4) <= float64(float64(base2*tol)*tol) {
		return 0
	}
	if area > 0 {
		return 1
	}
	return -1
}

// Ported from manifold/src/shared.h (WithSign, Shadows, Interpolate,
// GetAxisAlignedProjection)

// WithSign returns v if pos, else -v.
func WithSign(pos bool, v float64) float64 {
	if pos {
		return v
	}
	return -v
}

// Shadows is p < q with symbolic perturbation: when p == q exactly, dir < 0
// breaks the tie.
func Shadows(p, q, dir float64) bool {
	if p == q {
		return dir < 0
	}
	return p < q
}

// Interpolate returns the (y, z) of segment aL-aR at x, measuring from
// whichever end is nearer in x to keep the rounding error low.
func Interpolate(aL, aR la.Vec3, x float64) la.Vec2 {
	dxL := x - aL[0]
	dxR := x - aR[0]
	useL := math.Abs(dxL) < math.Abs(dxR)
	dLR := aR.Sub(aL)
	d := dxR
	if useL {
		d = dxL
	}
	lambda := d / dLR[0]
	if !la.IsFinite(lambda) || !la.IsFinite(dLR[1]) || !la.IsFinite(dLR[2]) {
		return la.Vec2{aL[1], aL[2]}
	}
	baseY, baseZ := aR[1], aR[2]
	if useL {
		baseY, baseZ = aL[1], aL[2]
	}
	return la.Vec2{
		float64(lambda*dLR[1]) + baseY,
		float64(lambda*dLR[2]) + baseZ,
	}
}

// GetAxisAlignedProjection projects onto the axis plane closest to normal,
// keeping the orientation; unlike a projection along the normal, it adds no
// rounding error.
func GetAxisAlignedProjection(normal la.Vec3) la.Mat2x3 {
	absNormal := la.Abs(normal)
	var xyzMax float64
	// projection is the C++ mat3x2 (3 rows, 2 columns), by column
	var projection [2]la.Vec3
	switch {
	case absNormal[2] > absNormal[0] && absNormal[2] > absNormal[1]:
		projection = [2]la.Vec3{{1, 0, 0}, {0, 1, 0}}
		xyzMax = normal[2]
	case absNormal[1] > absNormal[0]:
		projection = [2]la.Vec3{{0, 0, 1}, {1, 0, 0}}
		xyzMax = normal[1]
	default:
		projection = [2]la.Vec3{{0, 1, 0}, {0, 0, 1}}
		xyzMax = normal[0]
	}
	if xyzMax < 0 {
		projection[0] = projection[0].Scale(-1)
	}
	// transpose: the result has 2 rows and 3 columns
	return la.Mat2x3{
		{projection[0][0], projection[1][0]},
		{projection[0][1], projection[1][1]},
		{projection[0][2], projection[1][2]},
	}
}

// Ported from manifold/src/boolean3.cpp (Intersect)

// Intersect finds where segments a (aL-aR) and b (bL-bR) cross in the
// x-y plane, given that their y differences change sign. It returns x, y,
// and the z of each segment there.
func Intersect(aL, aR, bL, bR la.Vec3) la.Vec4 {
	dyL := bL[1] - aL[1]
	dyR := bR[1] - aR[1]
	useL := math.Abs(dyL) < math.Abs(dyR)
	dx := aR[0] - aL[0]
	d := dyR
	if useL {
		d = dyL
	}
	lambda := d / (dyL - dyR)
	if !la.IsFinite(lambda) {
		lambda = 0
	}
	var xyzz la.Vec4
	baseX := aR[0]
	if useL {
		baseX = aL[0]
	}
	xyzz[0] = float64(lambda*dx) + baseX
	aDy := aR[1] - aL[1]
	bDy := bR[1] - bL[1]
	useA := math.Abs(aDy) < math.Abs(bDy)
	dy := bDy
	if useA {
		dy = aDy
	}
	var baseY float64
	switch {
	case useL && useA:
		baseY = aL[1]
	case useL:
		baseY = bL[1]
	case useA:
		baseY = aR[1]
	default:
		baseY = bR[1]
	}
	xyzz[1] = float64(lambda*dy) + baseY
	baseZ, baseW := aR[2], bR[2]
	if useL {
		baseZ, baseW = aL[2], bL[2]
	}
	xyzz[2] = float64(lambda*(aR[2]-aL[2])) + baseZ
	xyzz[3] = float64(lambda*(bR[2]-bL[2])) + baseW
	return xyzz
}

// Ported from manifold/src/shared.h (GetBarycentric)

func next3(i int) int {
	if i == 2 {
		return 0
	}
	return i + 1
}

// GetBarycentric returns the barycentric coordinates of v in the triangle
// triPos, snapping to exactly a vertex (a 1) or an edge (a 0) within
// tolerance. A degenerate triangle is treated as a line or a point.
func GetBarycentric(v la.Vec3, triPos la.Mat3, tolerance float64) la.Vec3 {
	edges := la.Mat3{triPos[2].Sub(triPos[1]), triPos[0].Sub(triPos[2]), triPos[1].Sub(triPos[0])}
	d2 := la.Vec3{la.Dot(edges[0], edges[0]), la.Dot(edges[1], edges[1]), la.Dot(edges[2], edges[2])}
	longSide := 2
	if d2[0] > d2[1] && d2[0] > d2[2] {
		longSide = 0
	} else if d2[1] > d2[2] {
		longSide = 1
	}
	crossP := la.Cross(edges[0], edges[1])
	area2 := la.Dot(crossP, crossP)
	tol2 := float64(tolerance * tolerance)

	var uvw la.Vec3
	for i := range 3 {
		dv := v.Sub(triPos[i])
		if la.Dot(dv, dv) < tol2 {
			// exactly equal within tolerance of a vert
			uvw[i] = 1
			return uvw
		}
	}

	if d2[longSide] < tol2 { // point
		return la.Vec3{1, 0, 0}
	} else if area2 > float64(d2[longSide]*tol2) { // triangle
		for i := range 3 {
			j := next3(i)
			crossPv := la.Cross(edges[i], v.Sub(triPos[j]))
			area2v := la.Dot(crossPv, crossPv)
			// exactly on an edge within tolerance
			if area2v < float64(d2[i]*tol2) {
				uvw[i] = 0
			} else {
				uvw[i] = la.Dot(crossPv, crossP)
			}
		}
		return uvw.DivS(uvw[0] + uvw[1] + uvw[2])
	}
	// line
	nextV := next3(longSide)
	alpha := la.Dot(v.Sub(triPos[nextV]), edges[longSide]) / d2[longSide]
	uvw[longSide] = 0
	uvw[nextV] = 1 - alpha
	uvw[next3(nextV)] = alpha
	return uvw
}

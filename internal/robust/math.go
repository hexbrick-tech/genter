package robust

import "math"

// Ported from manifold/include/manifold/math.h, which adapts the FreeBSD
// msun / musl implementations:
//
// Copyright (C) 1993 by Sun Microsystems, Inc. All rights reserved.
// Developed at SunPro/SunSoft, a Sun Microsystems, Inc. business.
// Permission to use, copy, modify, and distribute this software is freely
// granted, provided that this notice is preserved.

const (
	acosPio2Hi = 1.57079632679489655800e+00
	acosPio2Lo = 6.12323399573676603587e-17
	acosPS0    = 1.66666666666666657415e-01
	acosPS1    = -3.25565818622400915405e-01
	acosPS2    = 2.01212532134862925881e-01
	acosPS3    = -4.00555345006794114027e-02
	acosPS4    = 7.91534994289814532176e-04
	acosPS5    = 3.47933107596021167570e-05
	acosQS1    = -2.40339491173441421878e+00
	acosQS2    = 2.02094576023350569471e+00
	acosQS3    = -6.88283971605453293030e-01
	acosQS4    = 7.70381505559019352791e-02
	// 0x1p-120f, which the C++ adds as a float promoted to double
	tiny = 0x1p-120
)

func acosR(z float64) float64 {
	p := float64(z * (acosPS0 + float64(z*(acosPS1+float64(z*(acosPS2+float64(z*(acosPS3+float64(z*(acosPS4+float64(z*acosPS5)))))))))))
	q := 1.0 + float64(z*(acosQS1+float64(z*(acosQS2+float64(z*(acosQS3+float64(z*acosQS4)))))))
	return p / q
}

// Acos is Manifold's deterministic math::acos.
func Acos(x float64) float64 {
	xx := math.Float64bits(x)
	hx := uint32(xx >> 32)
	ix := hx & 0x7fffffff
	if ix >= 0x3ff00000 {
		lx := uint32(xx)
		if ((ix - 0x3ff00000) | lx) == 0 {
			if hx>>31 != 0 {
				return float64(2*acosPio2Hi) + tiny
			}
			return 0
		}
		return math.NaN()
	}
	if ix < 0x3fe00000 {
		if ix <= 0x3c600000 {
			return acosPio2Hi + tiny
		}
		return acosPio2Hi - (x - (acosPio2Lo - float64(x*acosR(float64(x*x)))))
	}
	if hx>>31 != 0 {
		z := float64((1.0 + x) * 0.5)
		s := math.Sqrt(z)
		w := float64(acosR(z)*s) - acosPio2Lo
		return float64(2 * (acosPio2Hi - (s + w)))
	}
	z := float64((1.0 - x) * 0.5)
	s := math.Sqrt(z)
	df := math.Float64frombits(math.Float64bits(s) & 0xffffffff00000000)
	c := (z - float64(df*df)) / (s + df)
	w := float64(acosR(z)*s) + c
	return float64(2 * (df + w))
}

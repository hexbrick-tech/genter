package difftest

import (
	"testing"

	"github.com/hexbrick-tech/genter"
	"github.com/hexbrick-tech/genter/internal/la"
)

// BenchmarkSphereBoolean subtracts one UV sphere (n rings) from another,
// including the MeshGL conversions in and out, as karabako does. bench.mjs
// measures the same with manifold-3d.
func BenchmarkSphereBoolean(b *testing.B) {
	for _, n := range []int{16, 64} {
		sa := sphere(n, la.Vec3{0, 0, 0}, 1)
		sb := sphere(n, la.Vec3{0.5, 0.3, 0.2}, 1)
		ga, gb := toMeshGL(sa), toMeshGL(sb)
		b.Run(map[int]string{16: "n=16", 64: "n=64"}[n], func(b *testing.B) {
			for b.Loop() {
				ma := genter.FromMeshGL(&ga)
				mb := genter.FromMeshGL(&gb)
				r := ma.Subtract(mb)
				_ = r.GetMeshGL()
			}
		})
	}
}

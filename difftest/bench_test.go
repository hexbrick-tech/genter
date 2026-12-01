package difftest

import (
	"encoding/json"
	"fmt"
	"math"
	"math/rand/v2"
	"os"
	"os/exec"
	"path/filepath"
	"testing"

	"github.com/hexbrick-tech/genter"
	"github.com/hexbrick-tech/genter/internal/la"
	"github.com/hexbrick-tech/genter/internal/mesh"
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

// cylinder is a regular n-gon prism around the z axis through (cx, cy).
func cylinder(n int, cx, cy, radius, z0, z1 float64) glMesh {
	m := glMesh{NumProp: 3}
	for _, z := range []float64{z0, z1} {
		for i := range n {
			a := 2 * math.Pi * float64(i) / float64(n)
			m.VertProperties = append(m.VertProperties, float32(cx+radius*math.Cos(a)), float32(cy+radius*math.Sin(a)), float32(z))
		}
	}
	for i := 1; i+1 < n; i++ {
		m.TriVerts = append(m.TriVerts, 0, uint32(i+1), uint32(i))
		m.TriVerts = append(m.TriVerts, uint32(n), uint32(n+i), uint32(n+i+1))
	}
	for i := range n {
		j := (i + 1) % n
		m.TriVerts = append(m.TriVerts, uint32(i), uint32(j), uint32(n+j), uint32(i), uint32(n+j), uint32(n+i))
	}
	return m
}

// chainCase is a part as karabako builds one: a plate, then a chain of
// cut holes and added bosses, each an extruded sketch with faceIDs.
func chainCase(numStep int) testCase {
	r := rand.New(rand.NewPCG(3, 3))
	plate := fromImpl(mesh.NewShape(mesh.Cube, la.Mat3x4{{20, 0, 0}, {0, 20, 0}, {0, 0, 2}, {}}))
	randFaceIDs(r, &plate)
	c := testCase{Name: "chain", Steps: []step{{Op: "mesh", Mesh: &plate}}}
	for i := range numStep {
		var m glMesh
		op := "subtract"
		x, y := 1+18*r.Float64(), 1+18*r.Float64()
		if i%3 == 2 {
			op = "add"
			m = prism(r, la.Mat3x4{{1.5, 0, 0}, {0, 1.5, 0}, {0, 0, 1}, {x, y, 2}})
		} else {
			m = cylinder(24, x, y, 0.3+r.Float64(), -1, 4)
			randFaceIDs(r, &m)
		}
		c.Steps = append(c.Steps, step{Op: "mesh", Mesh: &m}, step{Op: op, Args: []int{len(c.Steps) - 1, len(c.Steps)}})
	}
	return c
}

// BenchmarkChain runs chainCase through genter, MeshGL conversions
// included. TestDiffChain checks it against manifold-3d and, with
// DIFFTEST_BENCH set, times it there with bench.mjs.
func BenchmarkChain(b *testing.B) {
	for _, n := range []int{10, 40} {
		c := chainCase(n)
		b.Run(fmt.Sprintf("steps=%d", n), func(b *testing.B) {
			for b.Loop() {
				runGo(c)
			}
		})
	}
}

func TestDiffChain(t *testing.T) {
	for _, n := range []int{10, 40} {
		c := chainCase(n)
		cpp := runCpp(t, []testCase{c})
		if d := diff(cpp[0], runGo(c)); d != "" {
			t.Errorf("steps=%d: %s", n, d)
		}
		t.Logf("steps=%d: %d tris, genus %d", n, cpp[0].NumTri, cpp[0].Genus)
		if os.Getenv("DIFFTEST_BENCH") != "" {
			in := filepath.Join(t.TempDir(), "chain.json")
			data, _ := json.Marshal(c)
			if err := os.WriteFile(in, data, 0o644); err != nil {
				t.Fatal(err)
			}
			cmd := exec.Command("node", "bench.mjs", in)
			cmd.Env = append(os.Environ(), "MANIFOLD3D="+manifold3D(t))
			out, err := cmd.CombinedOutput()
			if err != nil {
				t.Fatalf("node: %v\n%s", err, out)
			}
			t.Logf("steps=%d: %s", n, out)
		}
	}
}

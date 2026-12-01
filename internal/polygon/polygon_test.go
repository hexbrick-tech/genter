package polygon

import (
	"bufio"
	"fmt"
	"math"
	"os"
	"strconv"
	"testing"

	"github.com/hexbrick-tech/genter/internal/la"
	"github.com/hexbrick-tech/genter/internal/robust"
)

// Ported from manifold/test/polygon_test.cpp; testdata/ is manifold/test/polygons.

func turn180(polys [][]la.Vec2) [][]la.Vec2 {
	out := make([][]la.Vec2, len(polys))
	for i, poly := range polys {
		out[i] = make([]la.Vec2, len(poly))
		for j, v := range poly {
			out[i][j] = la.Vec2{v[0] * -1, v[1] * -1}
		}
	}
	return out
}

func duplicate(polys [][]la.Vec2) [][]la.Vec2 {
	xMin, xMax := math.Inf(1), math.Inf(-1)
	for _, poly := range polys {
		for _, v := range poly {
			xMin = la.StdMin(xMin, v[0])
			xMax = la.StdMax(xMax, v[0])
		}
	}
	shift := xMax - xMin
	out := append([][]la.Vec2(nil), polys...)
	for _, poly := range polys {
		p := make([]la.Vec2, len(poly))
		for j, v := range poly {
			p[j] = la.Vec2{v[0] + shift, v[1]}
		}
		out = append(out, p)
	}
	return out
}

// checkTriangulation checks that every edge is paired and, for epsilon >=
// 0, that the triangles are CCW within it.
func checkTriangulation(t *testing.T, polys [][]la.Vec2, epsilon float64, tris []la.IVec3) {
	t.Helper()
	var pos []la.Vec2
	for _, poly := range polys {
		pos = append(pos, poly...)
	}
	edges := map[[2]int32]int{}
	for _, tri := range tris {
		for i := range 3 {
			edges[[2]int32{tri[i], tri[(i+1)%3]}]++
		}
	}
	idx := int32(0)
	for _, poly := range polys {
		if len(poly) < 3 {
			idx += int32(len(poly))
			continue
		}
		for i := range poly {
			j := (i + 1) % len(poly)
			// the contour edge, from the outside
			edges[[2]int32{idx + int32(j), idx + int32(i)}]++
		}
		idx += int32(len(poly))
	}
	for e, n := range edges {
		if edges[[2]int32{e[1], e[0]}] != n {
			t.Fatalf("edge %v is not paired", e)
		}
	}
	if epsilon < 0 {
		return
	}
	for _, tri := range tris {
		if robust.CCW(pos[tri[0]], pos[tri[1]], pos[tri[2]], 2*epsilon) < 0 {
			t.Errorf("triangle %v is CW", tri)
			return
		}
	}
}

func testPoly(t *testing.T, polys [][]la.Vec2, expectedNumTri int, epsilon float64) {
	t.Helper()
	tris := Triangulate(polys, epsilon, true)
	if len(tris) != expectedNumTri {
		t.Errorf("basic: %d triangles, want %d", len(tris), expectedNumTri)
	}
	checkTriangulation(t, polys, epsilon, tris)
	turned := turn180(polys)
	tris = Triangulate(turned, epsilon, true)
	if len(tris) != expectedNumTri {
		t.Errorf("turn 180: %d triangles, want %d", len(tris), expectedNumTri)
	}
	checkTriangulation(t, turned, epsilon, tris)
	dup := duplicate(polys)
	tris = Triangulate(dup, epsilon, true)
	if len(tris) != 2*expectedNumTri {
		t.Errorf("duplicate: %d triangles, want %d", len(tris), 2*expectedNumTri)
	}
	checkTriangulation(t, dup, epsilon, tris)
}

type polyCase struct {
	name           string
	expectedNumTri int
	epsilon        float64
	polys          [][]la.Vec2
}

func readPolygonTests(t *testing.T, file string) []polyCase {
	f, err := os.Open(file)
	if err != nil {
		t.Fatal(err)
	}
	defer f.Close()
	sc := bufio.NewScanner(f)
	sc.Buffer(make([]byte, 1<<20), 1<<20)
	sc.Split(bufio.ScanWords)
	word := func() string {
		if !sc.Scan() {
			return ""
		}
		return sc.Text()
	}
	num := func() float64 {
		w := word()
		x, err := strconv.ParseFloat(w, 64)
		if err != nil {
			t.Fatalf("%s: %v", file, err)
		}
		return x
	}
	var cases []polyCase
	for {
		name := word()
		if name == "" {
			break
		}
		c := polyCase{name: name}
		c.expectedNumTri = int(num())
		c.epsilon = num()
		numPolys := int(num())
		for range numPolys {
			n := int(num())
			poly := make([]la.Vec2, n)
			for j := range poly {
				poly[j][0] = num()
				poly[j][1] = num()
			}
			c.polys = append(c.polys, poly)
		}
		cases = append(cases, c)
	}
	return cases
}

func TestPolygonCorpus(t *testing.T) {
	for _, file := range []string{"polygon_corpus.txt", "sponge.txt", "zebra.txt", "zebra3.txt"} {
		for _, c := range readPolygonTests(t, "testdata/"+file) {
			t.Run(fmt.Sprintf("%s/%s", file, c.name), func(t *testing.T) {
				testPoly(t, c.polys, c.expectedNumTri, c.epsilon)
			})
		}
	}
}

func TestShortContours(t *testing.T) {
	square := []la.Vec2{{0, 0}, {1, 0}, {1, 1}, {0, 1}}
	if n := len(Triangulate([][]la.Vec2{{}}, -1, true)); n != 0 {
		t.Errorf("empty: %d", n)
	}
	if n := len(Triangulate([][]la.Vec2{{{0, 0}}}, -1, true)); n != 0 {
		t.Errorf("point: %d", n)
	}
	if n := len(Triangulate([][]la.Vec2{{{0, 0}, {1, 0}}}, -1, true)); n != 0 {
		t.Errorf("segment: %d", n)
	}
	if n := len(Triangulate([][]la.Vec2{{}, square}, -1, true)); n != 2 {
		t.Errorf("empty + square: %d", n)
	}
	if n := len(Triangulate([][]la.Vec2{square, {{2, 2}}}, -1, true)); n != 2 {
		t.Errorf("square + point: %d", n)
	}
}

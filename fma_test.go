package genter_test

import (
	"os/exec"
	"regexp"
	"testing"
)

// TestNoFMA compiles genter for arm64, where Go fuses x*y + z into one FMA
// instruction unless the product is wrapped in float64(), and fails if any
// fused instruction is left. A fused product rounds differently from the
// C++ code, which breaks the consistency the predicates rely on. Note that
// the compiler also turns x/2 into x*0.5, which then fuses.
func TestNoFMA(t *testing.T) {
	if testing.Short() {
		t.Skip("rebuilds the module for arm64")
	}
	cmd := exec.Command("go", "build", "-a", "-gcflags=github.com/hexbrick-tech/genter/...=-S", "./...")
	cmd.Env = append(cmd.Environ(), "GOARCH=arm64", "GOOS=linux")
	out, err := cmd.CombinedOutput()
	if err != nil {
		t.Fatalf("go build: %v\n%s", err, out)
	}
	fma := regexp.MustCompile(`(?m)^.*\b(FN?M(ADD|SUB)[DS])\b.*$`)
	if found := fma.FindAll(out, 20); len(found) > 0 {
		for _, f := range found {
			t.Errorf("fused multiply-add: %s", f)
		}
	}
}

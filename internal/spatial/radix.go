package spatial

// SortByKey fills new2old with the permutation that sorts keys ascending,
// stably: equal keys keep their index order, exactly as the C++
// stable_sort over an index sequence. new2old must have len(keys); scratch
// is reused if it is big enough, and the (possibly grown) scratch is
// returned for the next call.
//
// It is an LSD radix sort, 8 bits at a time, skipping passes in which every
// key has the same digit.
func SortByKey(keys []uint32, new2old []int32, scratch []int32) []int32 {
	n := len(keys)
	new2old = new2old[:n]
	for i := range n {
		new2old[i] = int32(i)
	}
	if n < 2 {
		return scratch
	}
	if cap(scratch) < n {
		scratch = make([]int32, n)
	}
	tmp := scratch[:n]
	src, dst := new2old, tmp
	var count [256]int
	for shift := uint(0); shift < 32; shift += 8 {
		count = [256]int{}
		for _, k := range keys {
			count[(k>>shift)&0xFF]++
		}
		if count[(keys[0]>>shift)&0xFF] == n {
			continue
		}
		sum := 0
		for d := range 256 {
			c := count[d]
			count[d] = sum
			sum += c
		}
		for _, idx := range src {
			d := (keys[idx] >> shift) & 0xFF
			dst[count[d]] = idx
			count[d]++
		}
		src, dst = dst, src
	}
	if &src[0] != &new2old[0] {
		copy(new2old, src)
	}
	return scratch
}

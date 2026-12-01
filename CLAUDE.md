# genter — 作業メモ

Manifold（https://github.com/elalish/manifold）を Pure Go で再実装する。
名前は sinter（焼結）と genus（種数）を組み合わせたもの。

## 参照先
- 移植元: `~/src/github.com/elalish/manifold` を **v3.5.5** で checkout（karabako が使う npm `manifold-3d` 3.5.5 と同じ版）。読むだけにして、ビルドもスクリプト実行もしない。
- 利用側: `~/src/karabako`。Go wasm が三角形を JSON で書き出し、`web/src/kernel.ts` が manifold-3d で add / subtract して、`faceID`・`volume()`・`getMesh()` を使う。現状、genter に置き換える対象はこの経路。
- ライセンス: Apache-2.0（原本で確認済み。NOTICE ファイルなし）。LICENSE は原本のコピー。

## 不変条件（最優先）
1. **一貫性を壊さない**: Manifold の堅牢性は symbolic perturbation と「同じ式からは必ず同じ結果が出る」ことで成り立っている。
   - `internal/robust` の式は C++ 版と同じ演算順序で書く。代数的な変形はしない。
   - FMA への融合を抑止する: 積は `float64(a*b) + c` のように明示的に変換する。Go の仕様では文をまたいでも融合されうる（変数への代入では止まらない）。
   - **2 のべき乗での除算も融合する**: コンパイラが `x / 2.0` を `x * 0.5` に変えてから後続の加算と融合する。`float64(x / 2.0)` で包む。
   - `TestNoFMA`（ルートの fma_test.go）が arm64 向けにビルドしてアセンブリに FMA 命令が残っていないか検査する。`go test -short` では省略される。
   - linalg の順序に合わせる: `dot` は `((0 + x*x') + y*y') + z*z'`、`mat * vec` は `((c0*x + c1*y) + c2*z) + c3*w`、`min(a,b)` は `a < b ? a : b`。
   - 三角関数は Manifold の `include/manifold/math.h`（musl 由来の決定的実装）を移植したもの（`robust.Acos` など）を使う。Go の `math.Acos` は使わない。`math.Sqrt` は IEEE で正確なので使ってよい。
2. **内部は float64**。MeshGL の入出力だけ float32。
3. 最適化は、差分テストが通る状態を保ったまま 1 つずつ入れる。
4. **逐次版の C++ に合わせる**: manifold-3d（wasm）は `MANIFOLD_PAR=-1` でビルドされている。並列版と逐次版で結果の順序が変わりうる箇所（`FlagStore`、`DedupeEdges` など）は逐次版を移植する。
5. meshID は C++ と同じくプロセス全体のカウンタ（1 から）で採番する。出力の run の並びに効く。

## パッケージ構成（モジュール `github.com/hexbrick-tech/genter`、リポジトリ https://github.com/hexbrick-tech/genter）
```
genter.go          公開 API（Manifold, MeshGL, CrossSection）
internal/la/       Vec3, Mat3x4, Box — 自由に最適化してよい（ただし robust から呼ぶ演算は順序を変えない）
internal/robust/   判定に関わる式・symbolic perturbation・決定的三角関数 — 演算順序は固定
internal/spatial/  Morton 符号、radix sort、collider（Karras 方式の BVH）
internal/polygon/  三角形分割（polygon.cpp 相当）
internal/mesh/     halfedge 構造、Boolean3、結果の組み立て
internal/csg/      CSG ツリー、遅延変換、バッチユニオン、交わらないものの合成
difftest/          manifold-3d との差分テスト
```
- 依存の向きは csg → mesh → spatial/polygon → robust/la の一方向のみ。
- halfedge は C++ 3.5.5 の `Halfedges` と同じく endVert を持たず、`End(i) = Start(Next(i))` とする（`[]Halfedge{Start, Pair, Prop int32}`）。

## 移植順序
1. MeshGL の入出力と halfedge 構造の構築 ← 済（Merge、Cube / Tetrahedron / Octahedron、体積・表面積・genus を含む）
2. `Boolean3` と結果の組み立て（コア部分）← 済。manifold-3d との差分テストでビット単位まで一致
3. 三角形分割 ← 済（`Face2Tri` が必要とするため手順 2 と同時に。polygon.cpp・tree2d）
4. CSG ツリー層（遅延変換・バッチ処理）← 次。`Impl::Transform`（svd.h の `SpectralNorm` が必要）、交わらないものの `Compose`、`BatchUnion` / `BatchBoolean`、`ToLeafNode` の平坦化。現状の公開 API `Boolean` は Boolean3 を直接呼ぶので、bbox が交わらない Add と、演算の連鎖は manifold-3d と結果が異なる
5. その他（quickhull、smoothing、SDF、CrossSection と Clipper2 相当など。使う範囲だけ）

## テスト
- Manifold の `test/` を参照して移植する。最初は体積・表面積・genus・manifold であるかの判定を一致条件にし、三角形数や頂点数の厳密な一致は後回しにする。
- 差分テスト（`difftest/`）: Go がランダムな入力を作り、`run.mjs` が Node で manifold-3d に通し、出力（MeshGL の全配列、体積・表面積のビット列、genus）を完全一致で比べる。manifold-3d の場所は `MANIFOLD3D`（既定は karabako の node_modules）。node か manifold-3d がなければ skip。件数・シードは `DIFFTEST_N` / `DIFFTEST_SEED`。
  - runOriginalID はプロセスごとの meshID カウンタで値が違うので、各入力を作る直前の `ReserveIDs(0)` で対応づけて比べる。入力の `OriginalID()` は両方とも -1。
  - 単発の `a.add(b)`（bbox が交わる）、`subtract`、`intersect` は C++ でも `SimpleBoolean` = `Boolean3(a, b, op).Result(op)` になるので、現時点でも完全一致を要求できる。
- `FuzzBoolean`（任意のアフィン変換）と `FuzzBooleanGrid`（格子上の箱。面・辺・頂点が一致する）は体積の関係式と manifold 性を検査する。
- `la` / `robust` は単体でテーブルテストと fuzzing を行う。
- `robust.Acos` の基準値は glibc（Python の `math.acos`）。Go の `math.Acos` は ±1 付近で精度が落ちる（`1 - x*x` を経由する）ので、|x| ≤ 0.5 でしか比較に使えない。
- `TestCrossPlatformDigest`（internal/mesh）は出力のビット列のハッシュを固定値と比べる。amd64 と wasm で一致を確認済み。変わったら、意図した変更かどうかを確かめてから値を更新する。
- wasm 上のテスト: `GOOS=js GOARCH=wasm GOWASM=satconv,signext go test -exec="$PWD/scripts/go_js_wasm_exec" ./...`（ツールチェーン付属のものは実行権限がなく、環境変数が多いと wasm_exec.js が拒否するため、ラッパーを使う）。
- Go の `MeshGL` のゼロ値は `NumProp == 0` で、`MissingPositionProperties` になる（C++ の既定値は 3）。
- `TestBooleanDigest`（internal/mesh）は Boolean の出力のハッシュ。amd64 と wasm で一致を確認済み。
- 三角形分割は Manifold の `test/polygons/*.txt` を `internal/polygon/testdata` に置いて回す（三角形数が C++ のテストの期待値と一致）。

## C++ 標準ライブラリの挙動に合わせた箇所
manifold-3d は Emscripten（libc++）でビルドされているので、順序が規格で決まっていない箇所は libc++ の実装に合わせる。
- `PairUp` の `std::partition` は安定でなく、後の `stable_sort` で同順位（同じ edgePos と collisionId。包含数が ±2 以上のとき）の並びに効く。libc++ の双方向イテレータ版を `partitionStarts` として移植した。差分テストで同順位のケースが実際に発生し、一致することを確認済み。
- `std::multimap::find` は libc++ では lower_bound（同じキーで最初に挿入されたもの）を返す（`assembleHalfedges`）。
- `std::multiset::insert` は同じキーの範囲の末尾に入る。耳のキュー（`earQueue`）は (cost, 挿入順) をキーにしたヒープ、穴の集合は x の降順で同順位は挿入順。
- `std::map` の走査はキー順（`edgesP`・`edgesNew` は Go の map にしてキーをソートしてから回す）。

## 実装規約（性能）
- メッシュデータはポインタを含まない構造体の連続した slice にする（GC のスキャン対象から外すため）。
- 作業用バッファは使い回す（`s = s[:0]`）。容量は事前に見積もって確保する。
- ホットループに interface・クロージャ・ジェネリクスを入れない。C++ の `for_each` とラムダは素の for ループに展開する。
- ベクトル・行列は固定長配列の値型にし、小さいものはループを手で展開する。gonum は使わない。
- ソートは Morton 符号に radix sort を使う（C++ の `stable_sort` と同じ結果になる安定ソート）。それ以外は `slices.SortFunc` / `slices.SortStableFunc` を使う（`sort.Slice` は使わない）。
- wasm はシングルスレッドなので、goroutine による並列化はネイティブで要素数が大きいときだけ有効にする。並列化しても結果が逐次版と一致すること。

## ビルドと計測
- Go 1.27（go.mod で指定。GOTOOLCHAIN=auto で取得される）。ベンチマークは `b.Loop()`。
- `GOWASM=satconv,signext`
- `-gcflags=-m` でエスケープを、`-gcflags=-d=ssa/check_bce/debug=1` で境界チェックを確認する。
- PGO: 代表的な負荷でネイティブのプロファイルを取り `default.pgo` にする。wasm での効果は実測で確かめる。
- `wasm-opt -O3` と TinyGo は比較用（要検証）。
- ベンチマーク比較は `benchstat`。wasm 上では Node（`go_js_wasm_exec`）か wazero / wasmtime で実行する。**判断は wasm 上の数値で行う。**
- 着手前の基準計測（未実施）: 現在の構成（karabako の kernel.ts）で「1 回の演算あたりの境界コスト（JSON 化 + JS 側の Mesh 構築・コピー + getMesh）」と「Manifold 内部の計算時間」の比。
- 現状の速度（2026-12-01、最適化前）: `BenchmarkSphereBoolean`（difftest。UV 球どうしの subtract、MeshGL の入出力込み）と `bench.mjs`（同じ処理を manifold-3d で）。n=64（各 8064 三角形）で manifold-3d 56 ms、Go ネイティブ 170 ms、Go wasm 218 ms。約 6 割が `FromMeshGL`（頂点法線、RemoveDegenerates、SortGeometry）で、特定の関数に集中してはいない。三角形分割では `slices.SortStableFunc`（in-place の symMerge）が目立つ。

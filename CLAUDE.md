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
4. CSG ツリー層 ← karabako が使う範囲は済（遅延評価、`Compose`、`BatchUnion` / `BatchBoolean`、`ToLeafNode` の平坦化。演算の連鎖も manifold-3d とビット単位まで一致）。残り: 変換（`Impl::Transform`。svd.h の `SpectralNorm` が必要。葉と演算ノードの `transform_`、`Compose` の変換付きの経路）
5. その他（quickhull、smoothing、SDF、CrossSection と Clipper2 相当など。使う範囲だけ）

## テスト
- Manifold の `test/` を参照して移植する。最初は体積・表面積・genus・manifold であるかの判定を一致条件にし、三角形数や頂点数の厳密な一致は後回しにする。
- 差分テスト（`difftest/`）: Go がランダムな入力を作り、`run.mjs` が Node で manifold-3d に通し、出力（MeshGL の全配列、体積・表面積のビット列、genus）を完全一致で比べる。manifold-3d の場所は `MANIFOLD3D`（既定は karabako の node_modules）。node か manifold-3d がなければ skip。件数・シードは `DIFFTEST_N` / `DIFFTEST_SEED`。
  - runOriginalID はプロセスごとの meshID カウンタで値が違うので、各入力を作る直前の `ReserveIDs(0)` で対応づけて比べる。入力の `OriginalID()` は両方とも -1。
  - 各ケースは「手順」の列（入力メッシュか、それ以前の手順に対する演算。二項の add / subtract / intersect と、BatchBoolean の union / difference / intersection）。最後の手順が結果。途中の手順を共有するもの、途中で評価する（`eval`）もの、bbox が離れた入力（Compose の経路）を含む。
  - JS 側は各ハンドルを最後に使った直後に delete する（下記の平坦化の規則に合わせるため）。後の手順がまだ使う演算ノードがあるときは、その前に評価する手順を作らない（Go からは区別できない）。
  - `TestDiffLargeUnion` は kMaxUnionSize（1000）を超える union、`TestDiffChain` は karabako 風の連鎖（板に穴とボスを交互に）。
- `FuzzBoolean`（任意のアフィン変換）と `FuzzBooleanGrid`（格子上の箱。面・辺・頂点が一致する）は体積の関係式と manifold 性を検査する。
- `la` / `robust` は単体でテーブルテストと fuzzing を行う。
- `robust.Acos` の基準値は glibc（Python の `math.acos`）。Go の `math.Acos` は ±1 付近で精度が落ちる（`1 - x*x` を経由する）ので、|x| ≤ 0.5 でしか比較に使えない。
- `TestCrossPlatformDigest`（internal/mesh）は出力のビット列のハッシュを固定値と比べる。amd64 と wasm で一致を確認済み。変わったら、意図した変更かどうかを確かめてから値を更新する。
- wasm 上のテスト: `GOOS=js GOARCH=wasm GOWASM=satconv,signext go test -exec="$PWD/scripts/go_js_wasm_exec" ./...`（ツールチェーン付属のものは実行権限がなく、環境変数が多いと wasm_exec.js が拒否するため、ラッパーを使う）。
- Go の `MeshGL` のゼロ値は `NumProp == 0` で、`MissingPositionProperties` になる（C++ の既定値は 3）。
- `TestBooleanDigest`（internal/mesh）は Boolean の出力のハッシュ。amd64 と wasm で一致を確認済み。
- 三角形分割は Manifold の `test/polygons/*.txt` を `internal/polygon/testdata` に置いて回す（三角形数が C++ のテストの期待値と一致）。

## CSG ツリーの平坦化（C++ との意図的な違い）
C++ は演算ノードを親のバッチに平坦化するかどうかを shared_ptr の参照数で決める（親 1 つとスタックだけが持っていれば平坦化）。つまり、呼び出し側が途中の Manifold を持ち続けていると平坦化されない。Go には参照数がないので、genter は**親の演算の数だけ**を数える（`csg.Node.parents`）。呼び出し側が途中の Manifold を手放した場合（`acc = acc.Add(x)`）と同じ結果になる。
- karabako の現在の kernel.ts は途中の Manifold を `made` に全部持つので平坦化されない。genter に置き換えると出力は変わる（妥当なメッシュではある）。
- 作ったまま使わなかった演算も子の `parents` に数えられるので、その子は平坦化されなくなる（C++ では破棄されれば平坦化される）。
- 評価済みの演算ノードは結果を持った演算ノードのまま残す（C++ の `cache_`）。親はそれにもスタックフレームを積むので、バッチ内の順序は葉と異なる。一方、Manifold 経由で評価したノードは、以後その Manifold から作る演算では葉として扱う（C++ の `GetCsgLeafNode` がハンドルのノードを葉に置き換えるのに合わせた `handleLeaf`）。
- `BatchBoolean` のヒープは (頂点数, 挿入順) の全順序なので、ヒープの実装によらず取り出し順が決まる（C++ のコメントは小さい順と書くが、実際は最大ヒープで大きい順）。
- `Compose` は接線がなくても `halfedgeTangent` を 0 で埋めて確保する（C++ と同じ）。結果の MeshGL に 0 の接線が出る。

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
- ベクトル（`la.Vec2/3/4`）は**構造体**の値型にする（`struct{ X, Y, Z float64 }`）。Go のコンパイラは 4 フィールドまでの構造体をレジスタ（SSA）に載せるが、要素数 2 以上の配列は必ずメモリに置くので、配列だと演算のたびにスタックへの読み書きと重なったコピーが起きる（配列から構造体にして wasm で約 3 割速くなった。正規化だけのマイクロベンチでは 5〜7 倍）。添字が実行時に決まるときは `At(i)` / `Set(i, x)`。ホットな関数の中で小さな配列を作ってコピーするのも避ける（ポインタか個別の変数で渡す）。行列（`Mat3x4` など）と `IVec3` はまだ配列。gonum は使わない。
- 位置指定の構造体リテラル（`la.Vec3{x, y, z}`）を使うので、vet は `go vet -composites=false ./...` で回す。
- wasm では関数呼び出しが高い（引数と戻り値が線形メモリを通る）。ホットループでは呼び出しを減らす（インライン化の予算 80 に収まるよう関数を分ける。例: `shadowXF` / `shadowXB`）。
- ソートは Morton 符号に radix sort を使う（C++ の `stable_sort` と同じ結果になる安定ソート）。それ以外は `slices.SortFunc` / `slices.SortStableFunc` を使う（`sort.Slice` は使わない）。
- wasm はシングルスレッドなので、goroutine による並列化はネイティブで要素数が大きいときだけ有効にする。並列化しても結果が逐次版と一致すること。

## ビルドと計測
- Go 1.27（go.mod で指定。GOTOOLCHAIN=auto で取得される）。ベンチマークは `b.Loop()`。
- `GOWASM=satconv,signext`
- `-gcflags=-m` でエスケープを、`-gcflags=-d=ssa/check_bce/debug=1` で境界チェックを確認する。
- PGO: 代表的な負荷でネイティブのプロファイルを取り `default.pgo` にする。wasm での効果は実測で確かめる。
- `wasm-opt -O3` と TinyGo は比較用（要検証）。
- ベンチマーク比較は `benchstat`。wasm 上では Node（`go_js_wasm_exec`）か wazero / wasmtime で実行する。**判断は wasm 上の数値で行う。**
- karabako への組み込み（2026-12-01）: karabako の `internal/kernel` が kernel.ts と同じ処理を genter で行い、`?kernel=genter` で切り替える（既定は manifold-3d）。kernel.ts は使い終わった被演算子を delete するよう変更し、両者の出力が一致する（karabako の `TestSameAsWebKernel` がランダムな設計 2000 件で確認）。
- 境界コストの計測（karabako の `KERNEL_BENCH=1 go test -run TestBenchKernels ./internal/kernel`。engine.wasm と kernel.ts を Node で）: JSON.parse は 0.3〜2 ms、Go 側の評価と JSON 化は 4〜31 ms で、境界は小さい。支配的なのは Boolean の計算で、genter は manifold-3d の約 3.5〜4 倍（板＋30 フィーチャ: kernel.ts 72 ms、genter 約 290 ms）。つまり既定を genter にするには計算の高速化が要る。`GOWASM=satconv,signext` の有無で差はなかった。最適化の第 1 弾の後（2026-12-01）は板＋30 フィーチャで kernel.ts 71 ms に対して genter 約 176 ms（全体では manifold-3d モード 102 ms、genter モード 207 ms）。
- 現状の速度（2026-12-01、最適化前）: `BenchmarkSphereBoolean`（difftest。UV 球どうしの subtract、MeshGL の入出力込み）と `bench.mjs`（同じ処理を manifold-3d で）。n=64（各 8064 三角形）で manifold-3d 56 ms、Go ネイティブ 170 ms、Go wasm 218 ms。`BenchmarkChain`（karabako 風の連鎖、`DIFFTEST_BENCH=1 go test -run TestDiffChain ./difftest` で manifold-3d 側を計測）は 10 手順で manifold-3d 16 ms、Go ネイティブ 51 ms、Go wasm 75 ms。40 手順で 105 / 312 / 458 ms。約 6 割が `FromMeshGL`（頂点法線、RemoveDegenerates、SortGeometry）で、特定の関数に集中してはいない。三角形分割では `slices.SortStableFunc`（in-place の symMerge）が目立つ。
- 最適化の第 1 弾（2026-12-01）: ベクトルを構造体に、kernel12 で同じ shadow01 を 1 回だけ計算（C++ は 18 回中 9 回が重複）、shadow01 の符号判定をインライン化して 0 なら残りを呼ばない、頂点法線の角度を三角形ごとに計算、DedupeEdges で終点の重複がなければ 2 周目を省く、winding03 の二分探索を前進するだけの走査に。wasm で Chain 10 手順 75 → 47 ms、40 手順 458 → 281 ms、Sphere n=64 218 → 144 ms（manifold-3d の 2.7〜2.9 倍）。ネイティブは 40 手順 312 → 190 ms。
  - 試して見送ったもの: kernel12 で同じクエリ辺の面どうしが共有する辺・頂点の結果をメモ化（探索とコピーで逆に 15% 遅い）、PGO（wasm で 3%）、`wasm-opt -O3`（3〜4%、1 分かかる）。境界チェックを全部外しても 6〜7%、GC を止めても 7% 程度。
  - 第 2 弾: kernel12 で 9 個の shadow01 の符号がすべて 0 なら kernel02/kernel11 を呼ばずに返す（連鎖では 40% がこれ）、三角形分割の辺の対応表を `map[uint64][]int32` から「map に最後の 1 つ＋前のものへのリンク」に（キーごとの slice の確保をなくす）、vertCollider の事前確保。wasm で Chain 10 手順 47 → 42 ms、40 手順 281 → 256 ms（manifold-3d の 2.4〜2.6 倍）。
  - Go の wasm バックエンドは i64 のローカルを 16 個、f64 を 16 個しか使わず、大きな関数（kernel12 など）は退避と再読込だらけになる（kernel12 だけで store 247 個）。整数はすべて i64 で、アドレス計算のたびに wrap / extend が入る。kernel12 の配列を個別の変数に展開しても、collider の問い合わせの前に根の箱で弾いても、速くならなかった。
  - 残りは 40 ほどの関数に 1〜5% ずつ散っている（wasm の Node プロファイル: `node --cpu-prof` で `wasm_exec_node.js` を走らせると Go の関数名が出る）。大きいのは kernel12（自身で 12%）、三角形分割（12%）、collider の構築（6%）、DedupeEdges（5%）、SortGeometry。

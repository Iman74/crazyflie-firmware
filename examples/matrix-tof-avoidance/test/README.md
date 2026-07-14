# matrix-tof-avoidance host-side tests

Tests the pure decision-logic functions in `../src/tof_process.c`
(obstacle/ceiling/ground classification, blob detection, corner-escape) on
the host, with plain `gcc` — no firmware build, no flashing, no Ruby/Rake/
Ceedling toolchain.

## Why not the repo-wide Ceedling/Rake suite (`tools/test/gcc.yml`)?

That suite exists and is a real option, but requires a Ruby + Rake + Ceedling
toolchain that isn't installed in every dev environment this project is
built from. `tof_process.c` has zero FreeRTOS/hardware dependency — it's
pure functions over plain arrays — so a dependency-free plain-gcc harness
gets the same testing value with a much smaller footprint. If the Ruby
toolchain is ever set up, wiring these same test files into
`tools/test/gcc.yml`'s `source_path`/`unit_tests_path` instead is
straightforward — the actual test logic doesn't need to change either way.

## How

`log.h`/`param.h`/`debug.h` are replaced with minimal local stubs
(`stubs/`) so the test build never touches the real firmware's build-time
config tree (`autoconf.h`, `console.h`, Kbuild output) — the pure logic
under test doesn't need any of that, only the macro *shapes*
(`LOG_ADD`, `PARAM_ADD`, `DEBUG_PRINT`) that `tof_process.c` calls at file
scope.

`test_tof_process.c` `#include`s `../src/tof_process.c` directly (not just
its header) specifically so the file's `static` functions — the actual
decision logic — are reachable from tests, without loosening their
visibility in the real firmware build just to satisfy a test.

`tinytest.h` is a ~40-line assert-and-count harness — no assertion-message
framework, no test discovery magic, just `TT_CASE`/`TT_CHECK`/`TT_RUN`. It
exists so this directory has zero external dependencies at all.

## Run

```sh
./run.sh
```

or directly:

```sh
gcc -std=c11 -Wall -Wextra -O0 -g -DUNIT_TEST_MODE \
    -I stubs -I ../../../src/deck/drivers/interface \
    -o build/test_tof_process test_tof_process.c -lm
./build/test_tof_process
```

Exit code is 0 iff every check passed.

## Adding scenarios

Each `TT_CASE(name) { ... }` block is one test; register it with a
`TT_RUN(name);` line in `main()`. Scenario-style tests (many named input
frames checked against one expected output) use a small table + loop
inside a single `TT_CASE` — see the tests around `classifyScene()` for the
pattern once the decision-tree refactor lands.

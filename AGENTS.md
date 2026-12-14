# YAWT Agent Guidelines

## Product Philosophy & Core Goals

1. **Works out of the box**: Minimize manual tuning, babysitting, and post-hoc fixes. Algorithms should self-calibrate (e.g., from per-worm clean-frame baselines, body length, and FPS) rather than relying on fragile magic pixel or frame-count constants that break across cameras, magnifications, or frame rates.
2. **High reproducibility**: Running the pipeline repeatedly on the same inputs should yield consistent, deterministic results and end metrics. Avoid nondeterministic iteration order (e.g., unsorted `QSet` exports) and order-dependent warm-up bias wherever possible. (Minor random merge-break differences during tracking are acceptable as long as end metrics remain consistent.)
3. **Non-destructive UI interactions & fixes**: Any user-initiated correction or edit in the UI (following the pattern established by head/tail swaps in `FacingTimeline`) must:
   - Preview clearly what will change before mutating stored data.
   - Require explicit user confirmation before taking effect.
   - Record corrections cleanly (e.g., via the annotation correction log) and persist atomically without silently corrupting prior run outputs.

## Architecture & Vocabulary

- **Canonical terminology**: Follow [ONTOLOGY.md](ONTOLOGY.md). Use existing domain terms without introducing synonyms; update `ONTOLOGY.md` when introducing new concepts.
- **Layer dependency direction**: `utils` ← `data` ← `core` ← `gui`. `plugins` depends on `data` (plus `gui` only for the session-subscribed plot widget). `debug` depends on `core` types; `core` references `debug` only through forward declarations and optional sinks.
- **Key design docs**:
  - [docs/centerline_pipeline.md](docs/centerline_pipeline.md) — post-tracking centerline passes, topology states, routing, and naming.
  - [docs/disk_access.md](docs/disk_access.md) — background I/O and atomic run saving.
  - [docs/plugin_reference.md](docs/plugin_reference.md) — YAML analysis plugin variables and bindings.
  - [docs/reference_annotations.md](docs/reference_annotations.md) — `--debug` Reference annotation format.

## Build, Test & Portability

- **Stack**: C++17, CMake, Qt 6, OpenCV 4. Changes must compile cleanly on both macOS (Clang) and Windows (MSVC / Qt 6.8+). Include direct Qt/STL headers explicitly rather than relying on transitive includes.
- **Build** (assuming configured `build/`):
  ```bash
  cmake --build build -j4
  ```
- **Run regression suite**:
  ```bash
  ctest --test-dir build --output-on-failure
  ```
- **Centerline regression runner** (optional second argument exports DEBUG artifacts):
  ```bash
  python3 scripts/test_centerline_endpoints.py build
  ```
- Add or update regression tests whenever fixing bugs or changing tracking, centerline, export, or UI correction behavior.

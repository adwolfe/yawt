# Centerline Pipeline: Vocabulary and Structure

This page defines the code names that appear in comments and debug output for the
post-tracking centerline pass: **Phase A / B / C**, **Sweep 0 / 1**, **Step 1–5**,
**Pass 1–2**, **D-1 … D-4**, **B-1**, **S-0 / S-1**, and the retired **D-2 / D-3 / 0-tip ring cut**. The names date from the pass's incremental
development and are kept because they are embedded in log lines, the Debug tab, and
`Debug::CenterlineBranch`. This is the only place they are defined.

Code: `src/core/centerlineworker.cpp` (orchestration), `src/core/centerlineprocessor.cpp`
(per-frame work), `src/core/centerlinetypes.h` (types), `src/core/centerlinegeometry.cpp`
(geometry helpers).

## What the pass does

Tracking produces, per worm per frame, a `DetectedBlob` (contour, holes, area) and a
`TrackPoint` (centroid, search window, quality). The centerline pass runs afterwards on
a background thread (`CenterlineWorker::doWork`) and, for every non-lost frame, fills in:

- `DetectedBlob::centerline.points` — an ordered polyline from head to tail
- `DetectedBlob::centerline.tipCandidates` with `headTipIdx` / `tailTipIdx`
- `DetectedBlob::centerline.topology` — `Clean`, `SelfCrossed`, `Merged`, or `Lost`
- per-worm `TipFeatureBaseline` statistics in `TrackingDataStorage`

When it finishes, `TrackingManager::handleCenterlineFinished` calls
`TrackingDataStorage::refreshDerivedTrackData()`, which copies body length and head/tail
tip positions onto the track points, and writes `<basename>_headtail_swaps.xlsx`.

## Phases (what kind of information)

The "phases" name three layers of per-worm knowledge that were added in that order.
They are not execution stages; all three are computed inside Step 1 of every frame.

| Name | Meaning | Type | Where computed |
|---|---|---|---|
| **Phase A** | Per-worm **tip-feature baseline**: running mean and variance of tip curvature magnitude, tip width, and body length, sampled only on `Clean` frames. Used as a length prior and as a curvature threshold. | `Centerline::TipFeatureBaseline` (Welford online stats) | `TrackingDataStorage::recordTipFeatureSample` / `recordBodyLengthSample`, fed from Step 1 |
| **Phase B** | Per-frame **tip candidates**: points on the outer contour that could be a head or tail. Sources: skeleton degree-1 endpoints, contour curvature peaks, or a hypothesised hidden end chosen by S-1. | `Tracking::TipCandidate` on `DetectedBlob::centerline.tipCandidates` | `Centerline::detectEndpoints`, steps (b)–(e) |
| **Phase C** | **Head/tail assignment** and its prerequisites. | | |
| Phase C.1 | Assigning the head and tail roles to two candidates using the previous frame's positions and velocities. | `EndpointResult::headIdx` / `tailIdx` → `DetectedBlob::centerline.headTipIdx` / `tailTipIdx`; predictor state in `Centerline::HeadTailPredictor` | `detectEndpoints`, step (g) |
| Phase C.2 | **Topology classification** of the blob so that later steps know whether both tips are trustworthy. | `Tracking::TopologyState` | `detectEndpoints`, step (f) |

Topology values:

| Value | Rule |
|---|---|
| `Clean` | No hole in the mask, exactly two skeleton endpoints, not in a merge group |
| `SelfCrossed` | A hole (ring) is present, or fewer than two skeleton endpoints were found |
| `Merged` | The worm is in a merge group on this frame (`inMergeGroup` overrides the geometric result) |
| `Lost` | No valid blob |

## Sweep 0 and passes (how frames are visited)

`CenterlineWorker::doWork` processes worms one at a time. For each worm:

**Sweep 0 — body-length learning.** Read-only walk over every non-ring, non-merged,
non-lost frame. A throwaway skeleton centerline is built on a temporary copy of each blob
and its arc length recorded. `refLength` is the median. Nothing is written to storage.

**Pass 1 — clean islands.** Every frame runs `Centerline::processFrame` on its own (no
predictor; self-crossed route selection is deferred to Pass 2 so Pass 1 only builds clean
paths, accumulates the tip-feature baseline, and reclassifies tightly coiled hole-less blobs
via synthetic holes). Consecutive clean frames are linked into **islands**: each
frame's centerline is compared with the previous one, both as-is and reversed (mean
point-to-point distance), and reversed if that matches better, so each physical end is
tracked without being named. A frame whose shape jumps by more than a third of the body
length, or matches both ways about equally, starts a new island. Islands of at least one
second of frames (`kMinIslandSeconds`) **anchor** contact bridges; shorter ones are solved
as part of the neighbouring gap. Frame order does not matter, so the keyframe plays no role.

**Pass 2 — contact bridges** (`Centerline::processTrackContinuity`, `centerlinetrack.cpp`).
Every **gap** between anchors (self-crossed frames, short clean runs, merged or lost frames)
is solved as one sequence with both neighbouring islands fixed. Each self-crossed frame lists
its candidate routes (`enumerateSelfCrossedRoutes`, with the neighbouring islands' length as
the body length); a shortest-path search then picks one route per frame, in either
direction, scoring:

- per frame: length deviation, junction turning, unused real visible tips (`unusedTipCost`),
  overlap/retrace flags, and end type (visible tip, short branch, hidden);
- per step: mean midline displacement, each end's displacement (a guessed hidden end gets a
  wider allowance), a visible end vanishing or a hidden one reappearing (with a crossing-handoff
  discount when two ends physically meet via overlap sliding at steady chirality), and
  **3D right-hand-rule binormal chirality** continuity (`rightHandChirality`,
  $\sum (\hat{t}_{i-1} \times \hat{t}_i)_z / 2\pi$); a whole-turn persistence floor across each
  unbroken `SelfCrossed` run ensures a swapped path cannot drift its right-hand thumb across
  zero for free; transition sigmas self-calibrate from each worm's own clean-island motion
  and body length so costs adapt across magnifications and frame rates;
- on 0-tip closed rings, the thickest skeleton pixel (distance-transform maximum) is seeded
  as an additional candidate cut/start node so translating rings still resolve;
- when `CenterlineSnakeParams::enabled` is true, chosen `B-1` bridged polylines receive
  zero-shrinkage Taubin smoothing plus gentle DT-ridge recentering inside the blob mask with
  both endpoints pinned;
- a frame may be skipped at a fixed cost (up to three in a row) and is then filled from its
  neighbours and flagged.

The search runs once for each pairing of the right island's ends. The cheaper pairing
orients the right island; the cost difference is the bridge **margin**. Islands linked by a
bridge with margin ≥ `reviewMargin` (4) form one **continuity chain** with consistent
labels. A weaker bridge still records its best guess as a weak link, and its frames are
flagged for review.

## Steps (what happens on one frame)

**Step 1 — detect endpoints.** `detectEndpoints(blob, predictor, baseline, inMergeGroup)`
is a pure function that performs, in order: (a) padded local mask and distance transform,
(b) Guo–Hall skeletonisation into a `SkeletonGraph`, (c) pruning to at most two
degree-1 endpoints by longest path, (d) signed curvature along the outer contour with
local maxima, (e) extension of each skeleton endpoint to the strongest reachable
curvature peak for non-clean frames, or a terminal-axis boundary intersection for clean frames, (f) topology classification
(Phase C.2), (g) head/tail assignment (Phase C.1). Results are written back to the blob.
On `Clean` frames the tip features are sampled into the baseline (Phase A).

**Step 2 — build the centerline.** Dispatch on topology:

| Branch | Condition | Method |
|---|---|---|
| **D-1** clean graph path | `Clean` | Shortest path through the skeleton graph from head tip to tail tip |
| **D-1** synthetic-hole retry | D-1 path is shorter than half the body length (worm tightly coiled but no hole detected) | Punch a synthetic hole where the body overlaps, re-skeletonise, and run S-1 on it; restore the D-1 path if that fails |
| **B-1** contact bridge | `SelfCrossed` frame inside a gap (the worker's normal path) | Route chosen by the two-sided sequence in Pass 2 |
| **S-1** self-crossed route selection | `SelfCrossed`, when `processFrame` runs on its own (Pass 1 output, later replaced by B-1) | Choose among skeleton routes (below) |
| **S-0** self-crossed unresolved | S-1 found no route within the body-length window | No centerline; the visible tips and their roles are still stored |
| **D-4** fallback contour skeleton | `Merged`, or D-1 failed to produce a centerline | Legacy `Tracking::populateCenterlineFromContour` |

**S-1 route selection** (`src/core/centerlineroutes.cpp`). The skeleton is compressed into
endpoints, junction clusters, and the branches between them. Walks start at a visible
endpoint (or, with none visible, at a forced node from hints or the distance-transform peak).
Self-loop edges are traversed in **both** clockwise and counter-clockwise directions so loop
orientation never depends on skeleton pixel scan order. At a junction, a walk may cross at
most one already-used non-loop edge (forward-overlap sliding along a shared neck or parallel
teardrop stalk up to body length $L$), or continue around a self-loop in the same direction,
or—on non-loop branches only—fold back 180° (`retrace`). A walk may also end at another
endpoint, at a junction, part-way along a branch once it reaches the body length, or close on
a hidden start when the two ends touch.
Candidates are resampled and rejected unless their length is within 75–115 % of the body
length. Both head/tail assignments of each survivor are scored, lowest wins:

- length deviation from the body length;
- end type: a visible tip costs nothing, a short branch (no longer than the body half-width
  plus one pixel) a little, and a hidden end more — much more when that end was observed in
  the previous frame, since a visible end rarely vanishes; leaving a real degree-1 tip unused
  while inventing hidden ends adds `unusedTipCost`;
- distance of each end from its role prediction, as a likelihood whose spread grows with the
  number of frames since the role was last observed;
- loop chirality: the 3D right-hand-rule chirality (`rightHandChirality`, head→tail) must
  keep the sign of the last trusted centerline once both are clearly curved;
- sharp turns taken inside a junction (bodies cross roughly straight) and a small overlap
  cost when sliding along a shared edge.

The body length is the clean-frame baseline once it has 30 samples, otherwise the Sweep 0
median; never the previous frame's output.

**Step 3 — resample** the polyline to `CenterlineSnakeParams::nPoints` evenly spaced
points. The body-length sample for Phase A is taken from this resampled curve.

**Step 4 — snake refinement** (`Clean` frames only, when `CenterlineSnakeParams::enabled`
is true). An active contour is relaxed toward the distance-transform ridge under tension,
rigidity, and bilinear normal-projected image forces (`CenterlineSnakeParams`, clamped per
iteration to prevent folds) with both tips pinned, then resampled to equal arc-length
spacing so interior samples (including the midpoint) stay uniformly distributed. A finished
centerline is never reversed afterwards; orientation is enforced while S-1/B-1 chooses a route.

**Step 5 — predictor update.** Head, tail, and centre positions are stored in
`HeadTailPredictor`. Each end also carries an **age**: frames since it was last observed as
a real tip. A hypothesised hidden end updates the position but not the age, and velocity is
kept only for an end observed in both preceding frames. On the next frame the predictor is
rebuilt from stored frames in sweep order with the same rule (`loadPreviousFrameContext`),
looking back up to 60 frames for each end's last observation. The 3D right-hand chirality of the
latest trusted centerline (a clean frame with two tips, or an S-1 route with two visible ends
and a matching length) is kept in `CenterlineSweepState` as the orientation reference.

Head/tail assignment in `detectEndpoints` step (g) uses the same age-weighted likelihood.
On a clean frame that follows a clean frame, the previous centerline's order is a second
check on the two tips.

## Naming and review (per worm, after the bridges)

1. **Motion per chain** (`refineChainsByMotion`). Over consecutive clean frames of a chain,
   interior centerline displacements are projected onto the local forward body tangent so
   crawling along curved postures is measured accurately. A chain needs at least one second
   of clean frames, cumulative tangential travel of at least 0.5 body lengths, and minority
   direction fraction within `maxReversalFraction` (relaxed to 0.38 for long chains ≥ 5 s
   with ≥ 3 body lengths travel and ≥ 1.5 body lengths net progress); otherwise it is left
   undecided. A decided chain is flipped as a unit, contact frames included.
2. **Geometry & foraging per chain** (`refineChainsByGeometry`). Five per-tip statistics
   (contour asymmetry, near-tip centerline curvature variance, tip curvature magnitude, tip
   width/taper, and lateral tip foraging sweep relative to body midpoint) are calibrated via
   Cohen's *d* strictly on motion-decided chains (before weak bridges run). Undecided chains
   with ≥ 1 s of clean frames are scored by a Cohen's *d*-weighted standardized difference.
3. **Continuity across weak links** (`propagateAcrossWeakLinks`). Any remaining undecided
   chain inherits orientation from decided neighbours across weak bridges in descending
   margin order (strongest bridge path first).
   Flips from all three are XORed into `headTailSwapEvent` (sorted ascending) and written as
   `SWAP` in `<basename>_headtail_swaps.xlsx`.
4. **Review flags.** Frames from weak bridges, skipped or unresolved bridge frames, bridge
   frames with a high cost, and chains nothing could name get `BlobCenterline::needsReview`
   with a reason (saved in `worms.json`), `REVIEW` in the head/tail workbook, a count in the
   processing summary, and a `REVIEW:` line in their DEBUG log.
5. **Midpoint smoothing** (optional, `setSmoothCenterline`). A degree-2 Savitzky–Golay
   filter over an FPS-scaled window (~0.28 s by default, half-window clamped to `[2, 15]`,
   or overridden via `setSgHalfWindow`) smooths the
   centerline midpoint used for the trace. On `Clean` frames, the filtered midpoint
   guides a second snake relaxation while the detected head and tail remain pinned.
   Frames with a filtered midpoint outside the blob mask keep their original centerline.

## Pass 4: Multi-worm merge centerline estimation (opt-in)

When enabled via the **Estimate centerlines during merges (Pass 4)** checkbox in
`TrackingProgressDialog` (or `CenterlineWorker::setEstimateMergedCenterlines(true)` /
`TrackingManager::setEstimateMergedCenterlines(true)`), a cross-worm pass runs in
`src/core/centerlinemerge.cpp` after all per-worm Passes 1–3 and clean midpoint smoothing
have settled:

1. **True shared-blob span discovery**: groups worms strictly by
   `TrackPointQuality::Merged` plus identical shared contour (so already-split boundary
   frames are never treated as merged). Spans whose median blob area is below `0.65×` the
   sum of participating worms' clean median areas (e.g., ROI-clipped single-worm false
   merges) are skipped automatically.
2. **Joint 2-worm route-pair Viterbi DP**: projects every degree-1 skeleton tip outward onto
   the merged contour, enumerates per-worm length-fitting skeleton routes (omitting 180°
   retraces), scores `(A, B)` pairs jointly using tip exclusivity, joint unexplained real
   tips, 128-point bitmask union mask coverage, and DT-aware overlap (penalizing sharing
   thin single-worm arms while allowing overlap in thick crossing cores/ribbons), and
   solves the span via Viterbi DP anchored to settled entry and/or exit centerlines using
   per-worm motion scales and 3D right-hand chirality.
3. **Dual-ridge parallel separation**: detects locally parallel overlapping segments inside
   thick merged regions (`DT > 1.15 × halfWidth`) and offsets the two curves laterally along
   the local normal using temporally diffused left-vs-right side voting from non-overlapping
   flanks and boundary anchors, clamped strictly inside the blob mask before Taubin polish.
4. **Non-destructive ID-swap detection & 3+ worm fallback**: evaluates the swapped exit
   pairing `(A_in→B_out, B_in→A_out)` against the DP terminal states to flag suspected
   tracker ID swaps for review without mutating worm identities. For 3+ worm pileups,
   worms with both entry and exit anchors receive mask-clamped bidirectional interpolation
   flagged for review.
5. **Clean separability**: every merge-estimated frame preserves `TrackPointQuality::Merged`
   and `TopologyState::Merged`. In `<basename>_tracks.xlsx`, the primary `Centerlines`
   sheet stays strictly single-worm only, and a fifth sheet `Centerlines (with Merges)`
   (with an explicit `Source` column: `Single` vs `MergedEstimate`) is added automatically
   whenever merge estimates are present.

## Coordinate frames

"Video" coordinates are pixels in the source frame; every point
stored on a `DetectedBlob` or `TrackPoint` is in this frame. Inside `detectEndpoints`
the skeleton, distance transform, and `SkeletonGraph::points` are **local** to
`EndpointResult::localBounds`; add the bounds origin to convert back.

## History

The pass was rewritten from a five-pass design into the sweep/step structure above. The
design document for that rewrite (`CENTERLINE_REWRITE_PLAN.md`) was deleted from the tree
in commit `dcce759` and is not the reference for current behaviour; this page is.

### Authoritative visible-tip position and DEBUG cap views

Clean frames fit a terminal body axis to six interior skeleton samples spaced one
pixel apart along the shortest path between endpoints. The first forward
intersection of that axis with a contour segment supplies `TrueTip::point`.
Intersecting segments directly makes the position independent of contour vertex
density, including `CHAIN_APPROX_SIMPLE` compression. Neither curvature scores
nor averages of contour corners select clean tips. If the fit is degenerate or
has no local forward exit, the closest contour-segment point is used instead.
Non-clean frames retain their existing peak/snap and hidden-tip routing.

The selected point is shared by role assignment, stored candidates, D-1 endpoints,
snake pins, and predictor updates. Curvature and width remain supporting contour
features; they do not change the selected clean-frame position.

`TipCandidate::Source::AxisBoundary` identifies axis intersections (yellow in the
candidate overlay). DEBUG cap views show uniformly spaced interior samples and
the fitted ray in cyan, the raw skeleton endpoint in white, and the selected
boundary point in yellow. The log records the fit origin, samples, direction,
estimator, and reason. Existing cap image filenames are retained.

D-2 (two known tips), D-3 (one known tip, hidden prediction) and the 0-tip ring cut were
replaced by S-1. Their `Debug::CenterlineBranch` values remain so older exports still
parse; S-1 reuses the D-3 route debug fields (`04c_d3_possible_paths.png` shows the top
four candidates, the selected one first).

Run `python3 scripts/test_centerline_endpoints.py build` against a configured
CMake Unix Makefiles build. An optional second argument specifies a directory for
DEBUG exports. Regressions include the recorded worm 4 truncation contours and
worm 1 frames 1534-1541, with checks for boundary membership and invariance to
contour densification and reversal, and two worm 5 self-contact sequences (frames
543-590 and 766-791) swept backward, which check body-length consistency and that a
continuously visible end keeps its role.

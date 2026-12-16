[![Release Binaries](https://github.com/adwolfe/yawt/actions/workflows/release.yml/badge.svg?branch=main)](https://github.com/adwolfe/yawt/actions/workflows/release.yml) [![Build & Test](https://github.com/adwolfe/yawt/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/adwolfe/yawt/actions/workflows/ci.yml)

## YET ANOTHER WORM TRACKER

#### Because why not? 

This was written to process *C. elegans* chemotaxis behavior and follows a simple flow: if I know how many worms there are in an experiment (say, 8) then I should be able to start from a point where I can see all 8 worms and track outwards from that. This was written to see whether that is a better way of doing things.

## How It Works

### 1. Pre-processing & Frame Range

- **Thresholding & Background Subtraction**: In the Processing tab, choose **Light/Dark** background polarity and thresholding settings (with optional Gaussian blur). Enabling **Subtract background** (below **Enable blur**) removes stationary debris before thresholding by estimating a temporal median background from up to 31 frames evenly spaced across the video. The same background is used for preview and tracking, is rebuilt when the video changes, and is saved with tracking settings (older runs default to off). Adjust the threshold after enabling subtraction if needed; objects that remain stationary across most sampled frames may also be removed.
- **Frame Range**: Use **Start frame** and **Stop frame** above **Begin Tracking** to process an inclusive range of zero-based frame numbers. The scrub bar keeps the full video scale with gray bars over excluded frames; scrubbing, frame navigation, and playback stay inside the selected range. The worms' selection frame (**keyframe**) must be inside the range, and outputs keep the original video frame numbers. Opening a video resets the range to the full video.

### 2. Multi-Worm Tracking

1. **Keyframe selection**: Mark each worm (plus optional regions and start/end/center reference points) on a single shared **keyframe** where all target worms are clearly separated.
2. **Bidirectional tracking**: Independent per-worm trackers run **forward and backward** outward from the keyframe across the selected frame range. Each tracker scans a fixed-size **search window** centered on its worm and records per-frame contour geometry, position, and a persisted **quality** label:
   - `Single` — confident single-worm blob.
   - `Merged` — blob shared by two or more colliding worms.
   - `Split` — first frame resolved after separating from a merge.
   - `Lost` — target not found (the tracker attempts recovery near the last known position).
3. **Merge & split handling**: When worms touch and fuse into one connected component, their trackers enter a shared **merge group** (`TrackingMerged`). When the merged blob splits apart, trackers pause (`PausedForSplit`) so `TrackingManager` resolves the split and assigns each worm to a post-split blob before tracking resumes.

### 3. Centerline Analysis (Post-Tracking)

When **Compute centerlines** is enabled (on by default), a post-tracking pass extracts an ordered **head-to-tail centerline** for every worm, self-calibrating body length, body half-width, and motion scales from each worm's own clean frames (see [docs/centerline_pipeline.md](docs/centerline_pipeline.md) for algorithm details):

1. **Clean frames & islands (Pass 1)**: Skeletonizes single-worm `Clean` blobs, fits terminal body axes onto the outer contour to locate visible tips, and links consecutive clean frames into internally consistent islands.
2. **Self-contact & omega-turn bridging (Pass 2)**: Bridges coiled, ring, or hidden-tip frames (`SelfCrossed`) between anchoring islands using a two-sided Viterbi sequence solver over skeleton routes. Supports forward overlap-sliding through fused necks and uses a 3D right-hand-rule chirality invariant to keep head/tail orientation consistent across omega turns.
3. **Head/tail naming, review & smoothing (Pass 3)**: Names head vs. tail once per continuity chain so contact frames never disagree with their neighbors—using tangential crawling motion first, then five self-calibrated tip geometry/foraging features, and finally descending-margin continuity across weak bridges. Unsettled or low-margin frames are flagged for review (`needsReview`). Optional FPS-scaled Savitzky–Golay midpoint smoothing refines clean-frame traces while keeping detected tips pinned.
4. **Multi-worm merge estimation (Pass 4, opt-in)**: Enable **Estimate centerlines during merges (Pass 4)** in the tracking dialog to estimate individual worm poses during multi-worm merges once Passes 1–3 have settled every worm's oriented single-worm centerlines:
   - **Shared-blob span detection**: Groups worms strictly by `Merged` quality and shared contour (ignoring already-split boundary frames) and skips degenerate ROI-clipped false merges automatically via a self-calibrated area-ratio guard.
   - **Joint 2-worm route-pair solver**: Projects all degree-1 skeleton tips of the merged blob onto the contour, enumerates length-fitting routes per worm, scores `(A, B)` pairs jointly on tip exclusivity, union mask coverage, and distance-transform-aware overlap (penalizing sharing thin 1-worm arms while allowing overlap in thick crossing cores), and solves the merge span via Viterbi DP anchored to the settled entry/exit centerlines. Handles tip-to-tip ("extra long"), T-contact, 4-tip X-crossings, and loop-with-hole overlaps.
   - **Dual-ridge parallel separation**: Detects parallel side-by-side overlapping segments inside thick ribbons and offsets the two curves laterally along local normals using temporally consistent left/right side voting, clamped strictly inside the merged mask.
   - **ID-swap flagging & 3+ worm pileups**: Reuses the DP terminal states to score swapped exits `(A_in→B_out, B_in→A_out)` and non-destructively flags suspected tracker ID swaps for review without mutating worm IDs. For 3+ worm pileups, anchored worms receive mask-clamped bidirectional interpolation flagged for review.
   - **Clean separability**: Merge estimates preserve `Merged` quality and `Merged` topology so they never pollute clean single-worm baselines or morphology statistics.

### 4. Saving & Exports

After tracking and centerline processing, **Saving results** runs in the background while the interface remains responsive. Results and workbooks are written atomically once at the end (each output replaces its previous file only after a successful write), and **Close** becomes available after saving succeeds. Compressed JSON files retain the existing format at compression level 6 to balance file size and save time.

Key run outputs inside `yawt/<video>/PROC_<timestamp>/`:
- `worms.json` — tracks, blob contours, merge history, and full centerlines.
- `worm_summary.json` & `<basename>_ProcessingSummary.txt` — per-worm statistics (morphology means strictly exclude merged and lost frames) and processing settings.
- `<basename>_tracks.xlsx` — multi-sheet Excel workbook containing `Tracks`, `start-end coords`, `Parameters`, and `Centerlines` (strictly single-worm centerlines). When Pass 4 merge estimates are present, a fifth **`Centerlines (with Merges)`** sheet is added automatically with an explicit `Source` column (`Single` vs. `MergedEstimate`) so estimates remain cleanly separable.
- `<basename>_headtail_swaps.xlsx` — per-frame log of head/tail swaps and `REVIEW` flags.

Launch with `--debug` to use the **Reference** tab in Processing. It lets you annotate independent worm IDs, approximate positions, endpoints A/B, and centerlines on selected frames, with visibility, event, and review labels. Edits autosave beside the video as `<video filename>.reference.json`; reopening the video reloads them. See [reference annotation guide](docs/reference_annotations.md) for controls and the reference-data format.

## Build notes

YAWT uses CMake with >= Qt 6.10 and OpenCV. Basler Pylon support is not part of the current build.

### Windows

Install Qt 6 and OpenCV built for the same compiler you use with CMake. For Visual Studio 2022, OpenCV's CMake package directory is commonly:

```powershell
C:\opencv\build\x64\vc16\lib
```

Configure with explicit Qt and OpenCV package paths:

```powershell
cmake -S . -B build\windows-msvc -G Ninja `
  -DCMAKE_PREFIX_PATH=C:\Qt\6.7.0\msvc2019_64 `
  -DOpenCV_DIR=C:\opencv\build\x64\vc16\lib
cmake --build build\windows-msvc
```

The same values can be set in Qt Creator under the kit's CMake configuration:

```text
CMAKE_PREFIX_PATH=C:/Qt/6.7.0/msvc2019_64
OpenCV_DIR=C:/opencv/build/x64/vc16/lib
```

To build and package from an x64 MSVC command prompt with Qt on `PATH`:

```bat
set OpenCV_DIR=C:\opencv\build
scripts\package_windows_msvc.cmd --clean
```

The packaged app is written to `dist\windows\yawt`, with a zip archive beside it.

The packaging script copies OpenCV runtime DLLs and explicitly looks for `opencv_videoio_ffmpeg*.dll` and `openh264*.dll`. Those are needed for OpenCV MP4/H264 video I/O, including crop export. If the script prints a warning for either DLL, copy the missing DLL from your OpenCV install next to `yawt.exe`, or use an OpenCV build that includes the FFmpeg video I/O backend.
  

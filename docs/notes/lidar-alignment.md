# Aligning a reconstruction with a laser scan

A laser scan (E57, LAS, LAZ or PLY) is an input of the dataset screen, next to
photos and videos, and there may be several. The reconstruction runs as
usual; then `spirula lidar` moves it into the scans' frame with a similarity
-- rotation, translation and scale, any extrinsics -- and writes it back as
one COLMAP model whose seed points are the scans', each with a track of the
images that see it. Depth and normal maps are rendered from the scans in
place of the monocular geometry step. When the scans' own photographs are
the only images, no reconstruction runs at all (below).

Code: `data/PointCloudFile.h` (the reader), `app/LidarAlign.h` (the fit and
the scans' frames), `app/LidarDataset.h` (the dataset),
`app/cli/lidar_main.cpp` (`spirula lidar`), `app/gui/LidarStep.h` and
`app/gui/LidarSources.cpp` (the GUI).

## Point-to-plane BA

For an already aligned COLMAP model, the optional point-to-plane BA fits
sparse landmarks to a scan in the same metre frame.

```bash
spirula sfm ba sparse/0 sparse/lidar --lidar-scan scan.las
```

The BA associates visible landmarks with the nearest scan point inside
`--lidar-distance` (default 0.25 m) and uses its local PCA plane. It adds one
weighted signed distance per association to the same solve as reprojection.
`--lidar-weight` in BA multiplies the residual in pixels per metre.
Pass `--lidar-positions camera-centres.txt` to keep the input calibration and
add camera centre priors with a 5 cm standard deviation. The file has one
`image_name X Y Z` record per camera in the same metre frame.

## Timed LiDAR supervision

For scan-only training, choose **LiDAR training** on the home screen or in the
training preset menu. Select the LAS/LAZ and its existing `frame.csv` or
`frames.csv`, then start the run.

```bash
spirula train lidar --lidar-scan scan.laz --lidar-poses frames.csv
```

The original `frame_id,time_sec,x,y,z,qx,qy,qz,qw` header works as-is. The
trainer uses `time_sec,x,y,z` to interpolate the scan origin. Both files must use
the same clock and metric coordinate frame. The scan-only preset optimizes
geometry at a fixed splat count, using scan RGB for the initial colors when
available.

Timed depth supervision supports an already aligned COLMAP model, with or
without photo depth maps from `spirula lidar`.

```bash
spirula train --data . --colmap-recon-dir sparse/lidar \
    --lidar-scan scan.las --lidar-poses lidar-origins.csv
```

The trainer needs a LAS or LAZ point format with GPS time and a CSV with
`time_sec,x,y,z` for the **laser origins**, with the same clock as the scan. If the trajectory
is a camera trajectory, apply the camera-to-laser calibration before writing
the CSV. The trainer groups points by 100 ms windows, interpolates origins
and keeps every fourth input point for depth supervision. A window and
direction are sampled once per training step. New runs also draw a 3% sample
of the scan for seeding.

The training loss uses metric axial depth, the LOG residual and its measured
depth weighting. The optional geometry update runs before the photo update.
It samples the native rasterizer at the fractional projected coordinates by
bilinear interpolation and uses its backward pass and optimizer. This
interpolation and the timed windows are approximations to scan-specific rays.
During the LiDAR update, projected splats also receive an additive parameter
bias after Adam. It brings the two longer log-scales closer and shrinks the
shortest, reversing the short-axis nudge when the log-scale span exceeds 8.
It leaves spherical scales alone and applies a small downward opacity-logit
bias. The nudges use the step's learning rates independently of the residual
and Adam moments.
The model stays in metric space. In joint runs the photo batch layout selects
the fused or separate optimizer, and both updates use that layout's Adam
state and the configured quantization level. The LiDAR pass updates
geometry only. `--lidar-weight 0` leaves
normal training active.

With automatic binning, the LiDAR pass uses 8 px tiles to skip gaps between
returns. The photo pass tunes its tile size independently. An explicit
`--bin-tile-size` applies to both passes.

For 3DGS and Mip with 8 px tiles, the depth rasterizer deduplicates the
four pixel neighbors of each return. It backpropagates only through these
pixels. While pruning tracks maximum splat weights, the forward pass still
visits every pixel of each active tile and records the weights there.
Otherwise it renders only the selected pixels. Views covering more than
one eighth of the image use the general rasterizer. Set
`SS_NO_LIDAR_SPARSE=1` to compare against that path with the same tile mask.

The sparse backward pass records the screen row of each contributing
splat. A LiDAR view has one camera, so every splat has at most one row.
Geometry Adam projects that row's gradient back to world space in registers.
Other splats still receive their normal moment updates and any applicable
shape bias. Steps that clear accumulated gradients in the optimizer use
separate projection backward. Set `SS_NO_LIDAR_FUSION=1` to force that path.

`lidar_adam_test bench` times the two paths on a fixed scene of seven
million splats and 400 returns. It alternates their order and reports
the median of 11 ten-update batches per path after warmup. These times
cover only the LiDAR update. For a joint run, compare step times from
the same checkpoint with a fixed sampling seed and bin tile size.

## One-click Zhizhi reconstruction

Select **One-click Zhizhi reconstruction** on the home or New Dataset screen,
choose the capture folder and start. The same workflow is available in a
build with SfM enabled:

```powershell
spirula capture "D:/captures/scan"
spirula capture "D:/captures/scan" --partition voronoi
spirula capture --print-config
```

The capture folder contains `0/` and `1/` with paired JPG, JPEG or PNG
photos, `frames.csv`, one LAZ, and `镜头雷达关系.txt` (or `extrinsics.txt`).
The frame ID matches the stem of each pair, and the CSV header is
`frame_id,time_sec,x,y,z,qx,qy,qz,qw`. The three extrinsic rows are camera 0
to camera 1, camera 0 to LiDAR, and camera 1 to LiDAR, in
`tx ty tz qx qy qz qw` order with translations in metres. Optional
`intrinsics.txt` and `masks/` use the known-pose survey formats below.

The default CSV pose is camera 0 to world. The workflow uses the extrinsics
to derive the timed LiDAR origins. Use `"trajectory_frame": "lidar"` when the
CSV gives LiDAR to world instead. LAZ point timestamps and CSV times must use
the same clock and the scan must already be in the trajectory's metric frame.

The workflow runs the staged dual-fisheye BA with scan planes, partitions the
result, trains every part with images and timed LiDAR, and merges part
ownership into `merged.ply`. LCC uses the scan for visibility and defaults to
8 GPixels and 0.2 m voxels. Voronoi uses the reconstructed camera positions.
Each part uses the `lidar-pinhole` training preset. It splits fisheye photos
into perspective views, warps their masks with them, and defaults to SH
degree 0, a 7,000,000 splat cap, and 30,000 steps.
The merged count depends on how many splats the ownership merge retains.

One-click runs enable [progressive resolution](../progressive-resolution.md)
by default. Each part starts at a quarter of the photo width and height,
then moves to half and full size around 10% and 30% of the run. Switches
align with dataset passes, so short runs can skip stages. The splat budget
grows with the image size. LiDAR sampling continues at every stage.

For full-size photos from the start, turn off **Progressive resolution** in
the capture panel, pass `--progressive-resolution false` to `spirula capture`,
or set `"progressive_resolution": false` in the capture JSON. An explicit GUI
or CLI choice overrides the file. Standalone `spirula train lidar-pinhole`
keeps its own default of full resolution.

Save settings as `spirula-capture.json` in the capture folder or choose a JSON
file in the GUI. Use `--config FILE` in the CLI to select a different file.
Omitted keys take their defaults. A partition choice made in the GUI or
with `--partition` overrides the JSON. Voronoi uses `voronoi_parts` (0 for
automatic) and `voronoi_max_images` (the automatic core image cap). The
`gpixels` and `voxel_size` settings apply to LCC.

Set `"partition_mask": "lcc"` to use voxel masks for training each part.
The capture default is `spirula`, which projects seed points. `auto` follows
the partition method. The GUI selector or `--partition-mask` overrides the
JSON. This setting applies to per-part training masks.

### Capture masks

Set `frame_stencil` to the directory containing one nonempty SVG per lens,
with `data-camera="0"` and `data-camera="1"`. Use the stencil for the same rig
and lens layout. Set `sam3_model` to a local SAM 3 `.ggml` checkpoint to mask
transient objects with the GUI's 360-camera prompts. Both paths can be
absolute or relative to the selected JSON file. Omit a key to skip that step.

Before bundle adjustment, the workflow fits the fisheye image circle for each
lens and shrinks its radius by 2%. It intersects the fitted border mask with
the fixed SVG, SAM 3 and any existing capture masks. If a lens has no reliable
fit, the workflow logs it and uses the other masks for that lens.
It writes the result to `dataset/masks/` for feature
extraction, LCC visibility and training. The 360-camera prompts for sky,
cloud, water and wave write to `dataset/feature_masks/`, which only feature
extraction uses.

### Ubuntu container

Build the Linux `spirula` binary in a builder with the same Ubuntu release
and CPU architecture as the runtime image. Put it on `PATH` in the runtime
image and include its shared libraries, including the Vulkan loader.

```bash
bash build_develop.bash \
  -DSS_BACKEND=vulkan -DSS_BUILD_GUI=OFF -DSS_BUILD_SFM=ON -DSS_BUILD_SAM=ON
```

Put the rig's `frame_stencil/` next to the shared `spirula-capture.json`.
Mount that directory, the model directory and each capture read-only. Mount
the results directory separately with write access. Example config:

```json
{
  "frame_stencil": "frame_stencil",
  "sam3_model": "/models/sam3-q4_0.ggml"
}
```

On an NVIDIA host with the Container Toolkit, expose the GPU and the
`graphics` driver capability for Vulkan. Use `spirula sam devices` with the
same GPU settings to check device visibility. The first interactive capture
can prompt for the SAM 3 licence. For unattended runs after accepting the
terms, pass `--accept-license sam3=yes` or reuse the saved consent under
`XDG_CONFIG_HOME`.

```bash
mkdir -p output
docker run --rm -it --gpus all -e NVIDIA_DRIVER_CAPABILITIES=compute,utility,graphics \
  -e XDG_CONFIG_HOME=/output/.config \
  --mount type=bind,src="$PWD/rig",dst=/rig,readonly \
  --mount type=bind,src="$PWD/models",dst=/models,readonly \
  --mount type=bind,src="$PWD/capture",dst=/capture,readonly \
  --mount type=bind,src="$PWD/output",dst=/output \
  spirula-vulkan spirula capture /capture --config /rig/spirula-capture.json --output /output/run-001
```

Each run writes to a new directory under `spirula-capture/` in the capture
folder. The CLI can use a new directory specified with `--output DIR`.
The output contains the effective JSON settings, the BA report and COLMAP
dataset under `dataset/`, `partition.json`, part runs under `parts/`, and the
merged PLY. The GUI can open the merged model when the workflow completes.

## Reconstruct from known poses

On the New Dataset screen, open **Reconstruct from known poses**. Choose the
image root and a folder for the output. Add one pose table per camera folder,
or use full relative image names in a shared table. CSV, tab-separated, and
whitespace-separated tables can carry extra columns. Map the image name or
frame number, `qx qy qz qw`, and `x y z`; select which direction the transform
takes. Camera-to-world translation is the camera centre, in metres.

For a dual fisheye, supply a text file whose first data row is
`tx ty tz qx qy qz qw` from the first camera's axes into the second camera's.
Pairs share the same relative filename stem. The known transform is held in
the first BA stage. Later stages optimize one transform shared across all
paired frames. Either member's input pose can locate the other.

The optional **Camera intrinsics TXT** takes one row per lens. Use the image
subfolder, the COLMAP camera model, and its parameters in COLMAP order at the
original image resolution. For `OPENCV_FISHEYE`, the parameters are
`fx fy cx cy k1 k2 k3 k4`. For `THIN_PRISM_FISHEYE`, append the distortion
in the order `k1 k2 p1 p2 k3 k4 sx1 sy1` after `fx fy cx cy`. Lines starting
with `#` are comments. The two rows below use 2880 × 2880 inputs.

```text
0 OPENCV_FISHEYE 785 785 1440 1440 0 0 0 0
1 OPENCV_FISHEYE 785 785 1440 1440 0 0 0 0
```

Replace the example numbers with the device's calibration. With a TXT file,
BA holds intrinsics in the first two stages and optimizes them in the final
stage. If enabled, scan planes join that same final solve. With an empty
calibration field, SfM estimates intrinsics from the images and can refine
them from the first stage. This path uses 5 cm quadratic camera-center
priors. An optional scan pass follows it with the refined calibration held.

Both fisheye and detail photos go under the image root. Select the detail
photo subfolder to use a perspective camera model there and register those
photos against the same metric reconstruction. With **Replace covered fisheye
views**, a fisheye must share enough reconstructed points with registered
detail photos, both overall and across its populated image regions. This
filters the exported model's image list, while source photos remain on disk.

An optional LAS, LAZ, E57 or PLY scan in the same coordinate frame supplies planes
to the final BA when selected.
The output is a training dataset. `sparse/0` names its registered photos
relative to `images/`, and supplied masks for those photos go into `masks/`.
Files use hard links on the same filesystem and copies when links are unavailable.
Identical files already in the output are reused. `ba_report.json` records the
settings, registered image count and mean, maximum and median reprojection error
in source-image pixels across observations in the exported model.

## The pipeline

```
scan.e57 ──► photographs + their scan poses ─┐   (anchors.json)
scan.las ──► views rendered from where the   ├─► SfM ─► spirula lidar ─► sparse/0 in the scan frame
             scanner stood (no photographs)  │          (fit, merge,        + depths/ normals/
photos / videos ─────────────────────────────┘           seeds, tracks)
```

1. **Anchors.** An image whose pose in the scan frame is known. They come
   from the scan's own photographs (`extract_e57_anchors`), or, for a scan
   that has none, from views of the scan rendered where its scanner stood
   (`render_anchor_views`: E57 scan poses, a PLY `camera` element, or a
   `<name>.trajectory.las` beside the cloud, one position every 2 m). They
   are recorded in `<dataset>/lidar/anchors.json` (OpenCV camera-to-world in
   the frame of the file named by `scan`, plus the COLMAP camera for
   photographs). In the GUI, photographs become inputs of their own under
   `lidar/photos/`, so they are imported and masked like any other photo
   folder; rendered views are written straight into `images/scan_views/`
   after the frames step -- for a scan without photographs, unless another
   scan in its frame has them.
2. **SfM** runs over everything, except when the scans' photographs are the
   only images and the scans share a frame by their files (below): then they
   keep the scanner's poses and the step is `--scanner-poses` directly ("Use
   the scanner's camera poses as they are", on by default; untick it for a
   scanner whose camera poses are worse than a reconstruction would be). A
   reconstruction that fails is not the end of a run whose scan has
   photographs either: those keep the scanner's poses.
3. **The fit, per model** (`sparse/0`, `sparse/1`, ...): each model with an
   anchor is fitted on its own, so a capture that fragments still lands whole.
   - Rotation: the chordal mean of `R_scan R_model^T` over the anchors that
     agree with the best-supported one to 3 degrees.
   - Scale and translation: RANSAC over pairs of anchors standing further
     apart than the inlier tolerance, then least squares with the rotation
     held. Anchors that all stand in one place (one station's faces) leave the
     scale open, and it comes from the scan's depth (`scale_from_depth`): the
     median, over the model points the anchor images see, of the scan's range
     along each point's ray over the model's. ICP from a guessed 1 lands
     wherever it lands, unchecked.
   - Point-to-plane ICP of the model's points (tracks of 3+) against the scan
     thinned to 2M points: a 7-parameter Gauss-Newton step, Geman-McClure
     weights whose sigma shrinks from 3x the median distance to
     max(1.5 voxel, 1 cm, 3 MAD). Refused when it moves the anchors further
     than 5% of their spread (and 5x their own disagreement).
4. **One model** in the scan frame: the models merged with fresh ids, rendered
   views dropped, and every scan photograph the reconstruction did not place
   added at its scanner pose. An image whose own points mostly miss the
   scan's surface (under half within 5% + 20 cm, of 20 or more with scan
   depth behind them) is left out after the maps are rendered: the
   reconstruction misplaced it, and the fit cannot move part of a model.
5. **Seeds with tracks.** The scan thinned by voxels to `--points` (500k).
   For every image the scan is rendered into a 1600 px depth map through the
   image's real lens (the parser's camera, distortion included); a seed is
   *seen* by the image when it lies on that depth to 3% + 5 cm. Each seed
   keeps 12 of the images that see it, chosen by a hash so they spread and a
   rerun keeps the same ones; their pixels are appended to `images.bin` as
   observations. The model's own points survive only where the scan has
   nothing (the majority of their observations land on a pixel with no scan
   depth): sky, and what is past the scanner's range.
   A scan without colour (XGRIDS' LAS is point format 1) takes its colours
   from the photographs, through the masks.
6. **Depth and normals** from the same maps: 16-bit millimetres and
   `127.5 + 127.5 n`, ray depth when most cameras are split into faces
   (`resolve_ray_depth`'s vote), as PR 101's E57 converter wrote them. They
   are blank wherever the image's mask takes it out (to the edge of every map
   pixel a masked pixel touches), and no scan point is seen through a masked
   pixel: a passer-by in front of a wall is not given the wall's depth.

## Several scans

Scan files are in one frame when their files say so: `scans_share_frame`
holds them to it when no two put a scanner in one place and at most one has
no station of its own (a registered export like Oxford's 19 RTC360 files
places every setup apart; two mobile scans, or two unregistered setups at
their own origins, do not). `--scan-frames shared|separate` overrides it.

Files that are not are placed through their images, before the fit:

1. `group_scan_frames`: in each model, the scans whose anchors one anchor fit
   holds (a majority of each scan's) are in one frame; the rest are fitted
   again. Scans no model saw are left out, unless all the others turned out
   to be in one frame -- then nothing says they are not, and they join it.
2. The frame with the most registered anchors is the dataset's. Each model
   is fitted to that frame's anchors and clouds alone (anchors, then ICP).
3. `place_frames`: every other frame through the fitted model holding most
   of its anchors, at that model's scale -- so the move is rigid, as two
   metric scans are related. Clouds and anchors are moved into the first
   frame, and the run goes on as for one scan. `lidar_alignment.json`'s
   `scans` records where each cloud went.

`sparse/0/gauge.txt` says `oriented 1`, `metric 1`.

**Files.** The result is built in `sparse.lidar_tmp/` and only swapped in once
complete, so a run killed half way (the GUI cancels by killing the child)
leaves the dataset as it found it. Then the numbered models it started from
are moved to `sparse_unaligned/` (never deleted; a rerun reads them there),
and the result becomes `sparse/0`. A model written flat into `sparse/` (an
export's) is read where it is and never touched; `sparse/0` goes beside it,
and the parser prefers it. A model it cannot read (COLMAP text) is refused and
left alone. `sparse/0/lidar_alignment.json` holds the transforms, a signature
of the inputs (a rerun with the same ones is skipped) and a checksum of the
`images.bin` it wrote, so a new reconstruction that overwrites `sparse/0` but
leaves the marker is recognised. Models that share images (the mapper allows
20) keep each image once, in the larger model. A reconstruction that fails in
the GUI runs the step with `--scanner-poses`, so an earlier run's model is not
taken for it. Every case above was exercised on the FJD workspace
(kill, rerun, model replaced, text model, duplicated model, flat export).

## Formats

- **E57**: PR 101's reader. Scan poses are stations when there are several or
  one is not the identity (a mobile scan's single pose says nothing).
- **LAS/LAZ**, point formats 0-10. LASzip decodes LAZ in batches. The reader
  samples up to 64 spans to detect how the writer scaled colour into 16 bits.
- **PLY**, ascii or binary, streamed. A `camera` element (PCL, ETH3D) gives
  the scanner's position; NavVis writes one at the origin, which is where its
  walk began. Dropped on the dataset screen, or together with
  photos, videos or other scans, a PLY whose header is neither a splat's nor
  a mesh's is a scan; alone anywhere else it opens in the viewer. A splat's
  PLY is refused as a scan from "Add LiDAR scan..." and the path box too, with
  the reason: it is a finished reconstruction, with its colour in `f_dc_*`
  and no scanner position, so no view of it is rendered and the run would
  end in "No model could be aligned" (an LCC Studio `ply-result` export is
  one).
- **XGRIDS** (LCC Studio `developer_data/`): `raw/` (the original fisheye and
  OpenCV lenses) and `perspective/` (pinhole crops) are COLMAP datasets in the
  LAS's frame. `nCore_data/` holds the same two under `colmap/`, with the LAS
  under `lidar/`. Both are found by layout, so a renamed copy works too.
  "Add dataset..." or a drop of the export, either of the two, or a folder
  inside one takes `raw/` in place, adds the LAS, ticks "already in the
  scan's frame" (`--mode keep`) and reads its masks flipped: they are white
  where the operator is.

## Measurements (2026-10-04, RTX 5070)

| capture | anchors | anchor fit | after ICP | notes |
|---|---|---|---|---|
| FJD Trion P2 E57 (51 panoramas) + X5 `.insv` every frame (224) | 51 photos | 0.16 deg / 3.5 cm | 1.3 cm to the surface | 62 s, 1.3 GB, 275 depth maps |
| FJD LAS (no photos) + the same `.insv` | 7 of 32 views on `trajectory.las` | 0.16 deg / 1.1 cm | 0.8 cm | insv poses within 2.2 cm / 0.19 deg of the row above |
| ETH3D courtyard, DSLR + merged FARO PLY (no photos) | 32 of 32 views | 0.14 deg / 2.0 cm | vs ground truth 3.0 cm / 0.11 deg | best rigid fit of that model: 3.2 cm |
| ETH3D office, same | 12 of 32 views | 0.24 deg / 1.1 cm | vs ground truth 1.0 cm / 0.45 deg | best rigid fit of that model: 0.75 cm / 0.52 deg |
| Leica BLK360 E57 alone (30 faces) | SfM 0/30 | -- | -- | every face at its scanner pose; 76% of seeds tracked |
| Matterport lobby E57 alone (54 faces) | SfM 2/54 | 0.11 deg / 1.1 cm | -- | 52 at scanner poses; 84% tracked |
| XGRIDS export (2138 images, LAS 83M points) | -- (`keep`) | -- | -- | 9 min 22 s (17 min 50 s before the LOD below), 2.8 GB |
| Oxford Spires: 525 handheld images + 19 RTC360 E57s (108 faces, 462M points) | 26 of 108 faces | 0.59 deg / 36 cm | 12.8 cm | 82 faces left out (below); handheld images' colour correlation with a station's scan 0.58, the dataset's own reference poses 0.08 |
| Oxford Spires: the 19 E57s alone, GUI (2026-10-05) | -- (scanner's poses) | -- | -- | no SfM; 108 of 108 faces, 84% of seeds tracked, 46 s for the step |
| NavVis M6 (LaMAR HGE session): 1884 rig images + its 127M-point PLY, GUI (2026-10-05) | 6 of 16 views, all at the one `camera` | scale from depth 24.875 (best Sim3 to the truth: 24.849) | 2.7 cm | model 1 (539 images) half misplaced by the SfM: 206 of its 253 wrong images left out, none of its 280 right ones; the kept are 1.9 cm from the session's poses (median). Model 0 (1046, consistent) has no anchor and is lost |
| FJD LAS + a copy turned 35 deg and moved 8 m, as PLY, with the insv model (2026-10-05) | 4 + 3 of 32 views | 0.30 deg / 2.3 cm | 0.7 cm | the copy placed through its 3 views to 0.36 deg / 4.9 cm of the truth |

**Partitioning** the XGRIDS export into four (`spirula partition split
--parts 4`): with the export's own SfM tracks (64k points) the view graph is
159 pieces and no split is made; with the scan's points and their tracks
(527k, 1.27M covisible camera pairs) it splits into 4 parts with 32% of the
covisibility cut, in 4.5 s.

**The scanner's own poses on FJD**: the 11 X5 panoramas in the second E57,
reconstructed with the insv frames and aligned by the 51 internal-camera
anchors only, land 2.0 cm / 0.32 deg (median) from the poses FJD recorded for
them -- its camera-to-scanner calibration is sound.

**Training** (7k steps, every 8th image held out, the FJD E57 + insv dataset):
held-out PSNR 17.27 / SSIM 0.533 with the scan's seeds, normals and depth,
17.37 / 0.526 with the same images on the unaligned SfM model and its own
points -- within this capture's run-to-run noise (about 1 dB).

Pose truth for FJD: SfM of the 51 panoramas alone agrees with their E57 poses
to 0.15 deg / 2.2 cm (measured 2026-09-28), and the photo-anchored and
LAS-anchored routes agree with each other as above. Overlays of the scan's
colours on insv frames line up (AC unit, pipe, brick courses).

## What was tried

- **Centres-only Umeyama** on the anchors: 1.9 deg off the anchors' own
  rotations on the FJD walk, which is nearly a line -- the rotation about it
  is free. Pose-based (rotations first): 0.16 deg. Kept the latter.
- **The misplaced-image check's tolerance** (NavVis model 1 against the
  session's poses; FJD's two runs, all placed right): 3% + 5 cm, the seeds'
  test, drops 216 of 253 wrong images but 5 of FJD's 15 right ones (its X5
  cloud is sparse); 5% + 20 cm at half drops 206 and no right one anywhere.
  Spreading "misplaced" along covisibility found 10 more; not kept.
- **ICP convergence basin** (ETH3D courtyard, from the ground-truth Sim3
  perturbed): converges from ~5 deg / 10% scale / 10% of the scene's size,
  fails at ~10 deg. Anchors land well inside it; ICP alone from nothing does
  not.
- **Rendered views inside the SfM bend it.** With 32 renders in the
  reconstruction, the best rigid fit of the DSLR cameras to ground truth is
  3.2 cm (courtyard) and 0.52 deg (office), against 1.0 cm / 0.08 deg for the
  DSLR images alone. Using the renders only to place the model, then moving
  a photos-only model there (by shared cameras) and running ICP: 0.86 cm. Not
  done in the tool: it needs a second SfM, or the renders localized into the
  first. **Bundle-adjusting the joint model again without the renders** (`sfm
  ba`, Huber) does not help (3.04 cm / 0.42 deg): it stays in the same basin.
- **Refining an XGRIDS export with ICP** (`--mode refine`): moves it 0.38 deg,
  3 cm, scale 1.0004. Whether that is better cannot be told: the LAS has no
  colour, and intensity against the photographs correlates at 0.23 either way
  (better in 22 of 43 images). `keep` is the default for exports.
- **Oxford's 36 cm is anchor noise, not drift.** Faces of one station share
  an optical centre, yet the SfM placed them up to 0.5 m apart: they matched
  the small handheld images with 23-810 points each. A per-camera rigid ICP
  of each camera's neighbourhood against the scan (prototype) found nothing
  to correct (1 mm median). So the photographs the reconstruction did not
  place are put at their scanner poses only when the anchors agree with the
  fit to 5 cm and 0.5 deg; otherwise they are left out and the run says so.
- **Level of detail in the depth renderer**: a cell whose points are closer
  than 0.7 px is drawn from every k-th point. Maps are identical on FJD
  (median difference 0 mm, 0.15% of pixels over 5 cm).

## Not done yet

- **A model with no anchor is lost**, however good. On NavVis the views at
  the PLY's one camera registered only into the second model; the largest
  (1046 images, 99% of it held by one similarity to the truth) was dropped.
  A trajectory beside the cloud (`<name>.trajectory.ply`) gives views along
  the walk; ICP from nothing does not converge (below). The check against
  the scan also keeps 47 of NavVis's misplaced images: a chunk whose points
  land on a surface, only the wrong one.

- **Registering clouds to each other.** A scan in a frame of its own is
  placed only through its images in the reconstruction, to their accuracy
  (the row above); one whose images the reconstruction did not place is left
  out. Cloud-to-cloud ICP would refine the first and place the second:
  `place_frames` is where its placements would come from, and the frames'
  moves are applied in one place in `write_lidar_dataset`. The model's own
  ICP afterwards moves the model, not the frames placed through it.

- **Refinement from the scanner's poses as priors** (the popular request):
  `anchors.json` is already the per-image pose file it needs. It would be a
  `PriorSource` (`sfm/core/PriorSource.h`) giving each anchor a `PriorCentre`
  and `PriorRotation`, so the poses constrain BA rather than only placing the
  result; TLS cube faces, which SfM cannot reconstruct alone, are where it
  matters.
- Localizing rendered views into a photos-only model (above), and a BA with
  the scan as a constraint (model points pulled onto its surface), which would
  also correct the reconstruction's own drift rather than only its pose.
- A colourless scan cannot render useful views (intensity is not what a photo
  sees), so it needs photographs or `keep`.
- The COLMAP engine of the dataset screen does not run the step.

## LiDAR depth supervision runtime (sparse projection + joint optimizer fusion)

For `3dgs` and `mip` training, LiDAR supervision takes a dedicated sparse path
(`run_lidar_sparse_pass` in `src/engine/EngineTrainStep.cpp`) instead of full
camera projection + a separate 7M-splat Adam pass:

1. **`lidar_project_forward`** (`src/kernels/raster/LidarRaster.cu`,
   `src/backend/vulkan/shaders/lidar_project.slang`): culls behind-camera and
   low-opacity splats early, runs a conservative frustum + 32x32 8px tile
   `active_rows` bitmask test across 256-splat blocks, records 1-bit `vis_bits`,
   and compacts only active-tile splats into 8-float `LidarScreen` rows without
   reading SH/DC colors.
2. **Sparse ray rasterization & loss**: `lidar_raster_forward`,
   `lidar_loss_forward_backward`, and `lidar_raster_backward` evaluate only the
   unique bilinear-sampled pixels (grouped by 8x8 tile) with async loss readout
   (`AsyncReadout<float>`) and never touch `max_weight.value`.
3. **Compact backward & single-pass optimizer fusion**:
   `lidar_project_backward_compact` emits `hit_bits`, inclusive block prefix sums
   (`hit_block_scan`), and 11-float world gradients (`hit_grads`) for hit splats
   only. When training photos + LiDAR jointly (`TrainerSession::train_step`),
   `engine_accumulate_lidar_view` stages those compact buffers in
   `EngineState::PendingLidarGrad`, and the photo step's single optimizer pass
   (`FPBO` or `FusedGeometryOptim`) adds the LiDAR world gradients and
   shape/opacity bias in place (`SS_NO_LIDAR_SPARSE=1` and
   `SS_NO_LIDAR_FUSION=1` disable each stage independently for testing/fallback).

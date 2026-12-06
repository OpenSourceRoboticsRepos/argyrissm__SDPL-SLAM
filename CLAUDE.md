# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

SDPL-SLAM (Manetas, Mermigkas, Maragos, IROS 2024): RGB-D dynamic visual SLAM + multi-object tracking built on
VDO-SLAM. It adds LSD/LBD line segments (static background and dynamic rigid objects), matched with dense optical
flow, to the camera pose, object motion, local (sliding window) and full batch optimizations (g2o).

The system does not run any network: it consumes **precomputed** per-frame inputs:
`image_0/%06d.png` (RGB), `depth/%06d.png` (stereo/GT depth, scaled by `DepthMapFactor`), `flow/%06d.flo`
(PWC-Net optical flow), `semantic/%06d.txt` (Mask R-CNN instance mask as an integer matrix), `times.txt`,
`pose_gt.txt` (camera GT, `id R|t` row-major 4x4) and `object_pose.txt` (KITTI tracking object GT).

## Layout

- `example/sdpl_slam.cc` - only entry point: `sdpl_slam <settings.yaml> <sequence_dir>`; loads the sequence, feeds
  `System::TrackRGBD` frame by frame. Settings: `example/kitti.yaml` (ChooseData 2), `example/omd.yaml` (1).
- `src/Tracking.cc` - main pipeline (VDO-SLAM `Tracking` extended with lines). `#define USE_LINE` (line ~1120) selects
  the line-augmented optimizers. At the last frame it calls `GetMetricError` (prints `average error (Camera)`,
  `average error (Over All Objects)`, per-object errors; t in m, R in deg, relative motion error per frame) before and,
  for KITTI, after `Optimizer::FullBatchOptimizationWithLines`. Writes `Results/Metrix_error.txt` and `feat.png` in
  the CWD (the `Results/` dir must exist).
- `src/Optimizer.cc` - g2o problems (`PoseOptimizationFlow2CamWithLines`, `PoseOptimizationObjMotWithLines`,
  `PartialBatchOptimizationWithLines`, `FullBatchOptimizationWithLines`).
- `src/Frame.cc`, `src/Lineextractor.cc` - ORB/FAST + LSD line extraction (`3rdparty/line_descriptor`, custom LBD).
- `dependencies/g2o` - modified g2o (VDO-SLAM), built as shared lib into `dependencies/g2o/lib`.
- `lib/libObjSLAM.so`, `example/sdpl_slam`, `3rdparty/*/lib/*.so` are **prebuilt binaries committed upstream**
  (Ubuntu 16.04, OpenCV 3.4); they are discarded and rebuilt in Docker.
- GUI: `cv::imshow` windows in Tracking/sdpl_slam (no flag to disable) -> run under Xvfb when headless.

## Build (native)

Needs OpenCV 3.3+ with contrib (`optflow`, `line_descriptor`, `xfeatures2d`; uses `cv::SOLVEPNP_AP3P` and
`opencv/cv.h`, so not OpenCV 4), Eigen3, CSparse. `./build.sh` builds line_descriptor, g2o and SDPL-SLAM (uses
`make -j` unbounded). The main CMakeLists links `libg2o.so` (Linux) already.

## Docker

```bash
docker build --progress=plain -t osrr/argyrissm__sdpl-slam:demo .
docker/fetch_data.sh /path/to/data            # authors' preprocessed KITTI raw 0926-0013 (654 MB) -> /path/to/data/kitti_0013
docker run --rm --name osrr_sdpl -v /path/to/data:/data osrr/argyrissm__sdpl-slam:demo
```

- `Dockerfile`: ubuntu:18.04, OpenCV 3.4.16 + contrib built from source (reduced BUILD_LIST, nonfree on, no CUDA),
  then line_descriptor, g2o, SDPL-SLAM with `make -j3`.
- `docker/run_demo.sh` (CMD): runs `sdpl_slam` under `xvfb-run`, saves the log to `/tmp/sdpl_out/sdpl.log`, prints the
  `average error` lines and `[demo] RESULT: PASS|FAIL`. Env: `SEQ` (default `/data/kitti_0013`), `CONFIG`
  (default `example/kitti.yaml`), `OUT`.
- CPU only; no GPU needed.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/argyrissm__sdpl-slam:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/argyrissm__sdpl-slam:demo osrr/argyrissm__sdpl-slam:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).

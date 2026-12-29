# ROS 2 Stereo Segmentation

Two Intel RealSense streams feed one ROS 2 node. It pairs frames by
timestamp, stitches the views and runs a pretrained Mask2Former model
on the panorama. The left half shows the stitched image. The right half
shows the semantic overlay.

<p align="center">
  <img src="assets/comparison.gif" alt="Recorded road scene shown before and after semantic segmentation" width="720">
</p>

[Recorded comparison (MP4)](assets/comparison.mp4) · [Recorded demo (MP4)](assets/demo.mp4)

**Try it with Python alone.** From the repository root, run
`python3 scripts/synthetic_pairing_demo.py`. [See the five timing cases](#can-a-valid-camera-pair-get-stuck)
or [stitch two synthetic views](#try-the-offline-stitch-demo).

**What I built.** The [ROS node](src/ros2_image_processor/ros2_image_processor/image_processor_node.py)
coordinates two bounded buffers, calibration loading, image transformations
and output topics. The [stitcher](src/ros2_image_processor/ros2_image_processor/stitching_utils.py)
uses a fixed homography when one is available. Without it, showing both
inputs preserves their content but repeats the overlap. Segmentation uses
the upstream [Cityscapes checkpoint](https://huggingface.co/facebook/mask2former-swin-tiny-cityscapes-semantic).
This setup produces a panorama and labels. It does not estimate stereo depth.

[Camera order](#camera-order-and-calibration) · [Recorded counts](#historical-recorded-results) · [Full replay](#full-ros-2--mask2former-replay-requires-recording-and-model-weights)

## Can a valid camera pair get stuck?

Ten early A frames have no partner. The next A frame is at 500 ms, and B has a
frame at 502 ms. The old timer inspected only the first ten A frames on every
tick. The valid pair waited even though both images were already buffered.

The [timing check](scripts/synthetic_pairing_demo.py) uses the node’s actual
matcher with synthetic timestamps and Python 3.10+ standard libraries.

| Snapshot | Expected result in one tick |
| --- | --- |
| Ten misses before the valid pair | Pair 500 ms with 502 ms |
| Two A frames compete for the same B frame | Use two different B frames |
| Timestamps 1 ns apart near the same epoch | Retain both pairs |
| Default 100 ms tolerance | Accept exactly 100 ms and reject 100 ms plus 1 ns |

[The matcher](src/ros2_image_processor/ros2_image_processor/pairing.py) keeps
arrival order and chooses the nearest unused B frame within tolerance. Ties
go to the first B arrival. The limit counts ten selected pairs. Unmatched
frames stay available until a later match or buffer eviction. The choice is
greedy within a snapshot and can differ from a global assignment. Repeated
messages with exactly the same stamp in one slot share a dictionary key.

Add `--json` to see the integer offsets. These are synthetic timing cases.
They cannot explain a historical gap in the recorded run below.

## Try the offline stitch demo

If you only want to see the stitching algorithm run, start here. This CPU-only
example makes two overlapping synthetic images and invokes the same stitching
utility used by the ROS node. No ROS, camera, GPU, model weights or rosbag is
needed.

```bash
git clone --depth 1 https://github.com/VincentChoi33/ros2-stereo-segmentation.git
cd ros2-stereo-segmentation
python3.12 -m venv .venv
. .venv/bin/activate
python -m pip install -r requirements-test.txt
python scripts/synthetic_stitch_demo.py --timing
python scripts/replay_evidence.py --processed 1500
```

Use a new or empty output directory. The demo stops before replacing existing
files. For another run, pass `--output-dir "$(mktemp -d)"`.

![Pixel-verified synthetic stitch demo](docs/synthetic_stitch_preview.png)

The two 256-pixel input views overlap by 112 pixels. Given the known
translation homography, the calibrated result recovers the 400-pixel reference
exactly (maximum absolute pixel error = 0). With no calibration, the 512-pixel
side-by-side fallback retains the repeated overlap. The command exits with an
error if either pixel-level check fails. Inspect
`visualization_output/synthetic_demo/preview.png` and `manifest.json`, plus
the input and output PNGs. This is a deterministic geometry check, not a
calibration estimate, segmentation result, ROS runtime test or driving benchmark.

A local timing run on an Apple M5 Max with OpenCV 4.14.0 measured **0.181 ms
median and 0.185 ms p95** per synthetic stitch. The optional timer runs
101 calls on one CPU thread after 10 warm-ups with the same two 256 × 160
arrays. Disk, decoding, ROS, segmentation and output publication are excluded.
Run it again on your machine to measure your own latency.

## Camera order and calibration

![Default topic order, counterclockwise rotation and homography direction](docs/camera-order.svg)

| Entry point | First input A | Second input B |
| --- | --- | --- |
| [Node defaults](src/ros2_image_processor/ros2_image_processor/runtime_config.py) and [image_processor.launch.py](src/ros2_image_processor/launch/image_processor.launch.py) | right topic | left topic |
| [visualization.launch.py](src/ros2_image_processor/launch/visualization.launch.py) | left topic | right topic |

The two node parameters are logical input slots. Both images rotate 90°
counterclockwise by default. The matrix maps the first rotated view into the
second view's coordinate system. The public files do not document the original mounting rationale, so verify a shared landmark and the horizon before reusing this
matrix with another launch file or rig. A usable matrix must match the
image order, orientation and resolution.

**Why the seam can remain visible.** The second view overwrites the overlap.
A homography aligns geometry but does not match exposure or compensate for
nearby objects at different depths. A regression test darkens only the
second synthetic view by 25%. The alignment stays fixed while the seam
changes. The current implementation does not blend the two exposures.

## Historical recorded results

The [bag metadata](rosbag2_2025_06_16-15_16_29/metadata.yaml) contains
**1,712 left and 1,714 right messages** over 147.685 seconds. One-to-one
matching permits at most 1,712 pairs. The earlier run reported **1,500
processed pairs**, or 87.6% of that ceiling. The remaining 212 are a gap
to the upper bound. The metadata does not record why those pairs were
absent or how many were dropped. This percentage does not measure
segmentation accuracy.

The [count check](scripts/replay_evidence.py) reads the committed metadata
and takes the processed count as an explicit input. Without an elapsed
wall time it leaves throughput unset. A recording's duration and a
processing run's elapsed time are different measurements.

For a new replay, record both input counts, timestamp matches, evictions,
completed stitches, successful inferences and published outputs in the
same time window. Log the playback rate and separate model start-up from
steady-state processing. The node checks the nearest unused timestamp
with a default 100 ms tolerance. Its two 100-frame buffers can evict older
frames. Neither mechanism establishes the cause of the historical gap.

## Repository Scope

This repository is structured as a **reproducible experiment repository**:

- it includes the ROS 2 node, Docker setup, launch files, and sample calibration artifacts
- the large rosbag binary is **downloaded separately** via `download_rosbag.sh`
- the committed `rosbag2_2025_06_16-15_16_29/metadata.yaml` is kept only as a lightweight reference to the expected bag layout
- runtime paths and topic names can be overridden via ROS 2 parameters and environment variables such as `HOMOGRAPHY_MATRIX_PATH`, `VISUALIZATION_OUTPUT_DIR`, and `ROS2_WS_ROOT`

## Processing flow

```
RealSense Left  ─┐                                                          ┌─→  /processed_image
                  ├─→  Homography Stitching  ─→  Mask2Former Segmentation  ─┤
RealSense Right ─┘                                                          └─→  /segmented_image
```

1. **Subscribes** to left / right RealSense camera streams via ROS 2
2. **Stitches** both views into a panoramic image using a pre-computed homography matrix
3. **Segments** the panorama with Mask2Former
4. **Publishes** stitched and segmented outputs as ROS 2 topics and saves image outputs to disk

## Historical performance (not reproduced by the CPU demo)

These are historical estimates for the Swin-Tiny Cityscapes model. The
timing windows were not recorded. At 1,500 pairs over 3–5 minutes the
whole-run average would be 5.0–8.3 pairs/s. The reported 15–20 FPS cannot
be verified as a sustained end-to-end rate from those figures.

### GPU vs CPU

| | Stitching | Segmentation | Reported pipeline | Elapsed estimate | Share of pair ceiling |
|---|:---:|:---:|:---:|:---:|:---:|
| **RTX 3090** | 15-20 FPS | **25-30 FPS** | **15-20 FPS** | ~3-5 min | **87.6%** |
| **CPU only** | 15-20 FPS | 2-3 FPS | 2-3 FPS | ~10-15 min | Varies |

### Resource Footprint

| | CPU Usage | RAM | GPU Memory | Model Load |
|---|:---:|:---:|:---:|:---:|
| **GPU** | 20-30% | ~2 GB | ~2 GB VRAM | ~30s |
| **CPU** | 80-90% | ~4 GB | N/A | ~30s |

The CPU-only stitch timer above provides no estimate of GPU inference speed.

## Local image checks

Use a clean Python 3.12 environment to test calibration loading, stitching,
cropping, path selection and the offline demo's command-line artifact generation
with synthetic images. These checks run without ROS, camera hardware, model
weights or a recording. The CPU workflow runs the same test and demonstration
commands on pushes and pull requests and uploads the generated artifacts. Use
`python -m pip install -r requirements-test.txt -c constraints-test-ci.txt`
with Python 3.12 to match the CI dependency versions. The workflow does not
execute the ROS node or Mask2Former.

```bash
python3.12 -m venv .venv
. .venv/bin/activate
python -m pip install -r requirements-test.txt
python -m unittest discover -s tests -v
```

For standalone image processing, install `requirements.txt` in a fresh
Python 3.12 environment. It includes `requirements-vision.txt` and one
headless OpenCV wheel. The CPU test preview is generated with NumPy 2.6.0
and OpenCV 5.1.0. Older versions can draw label glyphs differently.

### CPU containers

For a new Linux x86-64 workspace, prefer the Jazzy build. Its Python 3.12
interpreter supports Pillow 13, Transformers 5.27 and PyTorch 2.16. The
Humble build keeps the original Python 3.10 environment available for
compatibility. It cannot install those releases. Use trusted data and
checkpoints, especially on older software.

```bash
docker build --platform linux/amd64 --build-arg ROS_DISTRO=jazzy -t stereo-jazzy .
docker run --rm --network none stereo-jazzy bash -c \
  'source /ros2_ws/install/setup.bash && ros2 pkg executables ros2_image_processor'
```

The CPU Dockerfile defaults to Humble. It keeps the distribution's OpenCV
binding for `cv_bridge` and uses NumPy 1.26 in a separate model environment.
The build tools retain their system Python and setuptools. Both launch
descriptions use the installed `image_processor` executable. Live ROS
operation requires a sourced workspace and appropriate camera inputs.

The separate CUDA 11.8 image still uses `requirements-model.txt`. It does
not receive the CPU image's model updates. Verify the driver and compatible
PyTorch wheels before using that path.

## Full ROS 2 / Mask2Former replay (requires recording and model weights)

**Use an isolated Docker environment.** The legacy launch scripts can stop
and remove a container named `ros2_image_processor` and change permissions
recursively under `visualization_output/`. Review them before running.
The offline example above avoids Docker and the recording.

```bash
git clone https://github.com/VincentChoi33/ros2-stereo-segmentation.git
cd ros2-stereo-segmentation

# Download rosbag data (~2.5GB)
chmod +x download_rosbag.sh && ./download_rosbag.sh

# Run (GPU)
./start_gpu.sh

# Or CPU-only
./start_cpu.sh
```

Results are written to `visualization_output/stitched/` and `visualization_output/segmented/`. Use `./create_video.sh` to assemble MP4 outputs.

## Architecture

```
src/ros2_image_processor/ros2_image_processor/
├── image_processor_node.py   # Main ROS 2 node — subscribe, stitch, segment, publish
├── stitching_utils.py        # Homography-based panorama stitching
└── seg.py                    # Mask2Former wrapper (Swin-Tiny, Cityscapes)
```

**ROS 2 Topics:**

| Direction | Topic | Description |
|---|---|---|
| Subscribe | `/realsense/left/color/image_raw_throttle` | Left camera stream |
| Subscribe | `/realsense/right/color/image_raw_throttle` | Right camera stream |
| Publish | `/processed_image` | Stitched panoramic image |
| Publish | `/segmented_image` | Segmented image with overlays |

## Key Design Decisions

| Decision | Rationale |
|---|---|
| **Mask2Former over YOLO/tracking** | Pixel-level scene understanding > bounding boxes for navigation |
| **Homography stitching + fallback** | Efficient for fixed camera geometry, graceful degradation to side-by-side |
| **Thread-safe dual buffers** | Concurrent left/right stream processing, 100-frame auto-cleanup |
| **Optional model loading** | Initialization happens at node startup only if segmentation is enabled |
| **Dockerized CPU & GPU** | Containerized ROS dependencies with separate CPU and GPU entry points |

## Troubleshooting

```bash
docker exec ros2_image_processor bash -c "source /opt/ros/humble/setup.bash && ros2 node list"
docker logs ros2_image_processor
docker exec ros2_image_processor nvidia-smi
```

## License

Apache License 2.0. See [LICENSE](LICENSE). The model and any recordings have separate usage terms.

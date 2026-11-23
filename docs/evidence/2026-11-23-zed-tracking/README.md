# ZED 2i tracking qualification, 23 November 2026

Short live tracking runs on the reserved 15 W Jetson Orin NX used one ZED 2i at HD720
30 Hz, NEURAL depth on GPU, ZED SDK 5.6.0, CUDA runtime 13.2.86 and TensorRT
10.16.2.10.
The detector was `f0603521e72e10e0aa383f800c903cc2810a8b41`. The camera was
`c1f63c21c6e325ad41afbb0d1f61e4a709ad6e80` for Lucid tracking and
`7b185e0d1b87243c014134bd4f1559b64d37c4f4` for native ONNX. All runs used
SDK GEN_3 positional processing with area memory disabled. Public odometry and
overlays were off.

## Reproduce

Build both ROS packages in isolated prefixes on the reserved host, source their
overlays, and use a localhost-only ROS domain. The five detector software tests
passed, including `zed_tracking_handoff` for full capture identity, expiry,
empty results, native pixels, class mapping and shutdown cancellation.

Compose the camera and selected Lucid detector nodes with intra-process
communication for `lucid_tracking`. Set the ordered model descriptors,
`CaptureDetections` input topics and `ObjectTracks` output topics on the camera.
Use both models with default scores and a 30 ms handoff for 14 s. Repeat for 8 s
with a 1 ms handoff to force late results and for 8 s at 30 ms with each Lucid
score threshold set to `1.0` to produce empty results. For `zed_onnx`, load only
the camera, with one model descriptor, its matching ONNX input and the track
topic. Repeat separately for each native model for 12 s. Prewarm by calling the
SDK optimizer with the same model bytes and basename, cache-key shape 512×512,
and GPU 0. The ONNX tensors themselves use a static 640×640 input. [Track
interface](../../interface-v1.md#zed-object-tracks) · [SDK optimizer](https://docs.stereolabs.com/docs/development/zed-tools/zed-diagnostics)

The external ROS observer used sensor-data QoS in domain 224. It began the
measurement window on the first received RGB-D frame. It joined tracks and Lucid
detections by the full capture reference, compared track calibration, optical
header and size to the matching RGB-D frame, and checked the returned model,
profile and engine identities and submitted counts against the detector output.
For timed-out joins it checked that the exact detection completed after the track
status and that zero boxes were submitted. Each successful native batch has an
exact SDK image timestamp join to an admitted frame and the observer checks its
published capture reference. Logs, checksums and full summaries are retained in
the private reservation under `detector/`.

## Observed results

| Workload | RGB-D frames received / Hz | Model | Track batches OK / timeout / expired | Track rows observed / predicted / unknown |
| --- | ---: | --- | ---: | ---: |
| Lucid both, default | 208 / 14.82 | Cones | 207 / 1 / 0 | 414 / 0 / 0 |
| Lucid both, default | 208 / 14.82 | COCO | 207 / 1 / 0 | 402 / 12 / 0 |
| Lucid both, 1 ms | 213 / 26.39 | Each | 0 / 212 / 0 | 0 / 0 / 0 |
| Lucid both, empty | 168 / 20.79 | Each | 166 / 1 / 0 | 0 / 0 / 0 |
| Native cone | 293 / 24.26 | Cones | 291 / 0 / 1 | 0 / 0 / 582 |
| Native COCO | 291 / 24.16 | COCO | 289 / 0 / 1 | 0 / 193 / 1,130 |

All received batches joined an original RGB-D frame within their run. The
observer saw no `sdk_result_unavailable`. All 212 forced timeouts per model had
a later matching detector completion. Each model reported 166 successful empty
joins in the empty run. In the default Lucid run both models produced two IDs and
414 rows each with valid position, velocity and 3D boxes. Cone labels were
`blue_cone` and `yellow_cone`. COCO labels were `book` and `tv`. The p50/p95
handoff was 14.78/19.22 ms. The p95 from capture to track publication was
116.25 ms for cones and 127.83 ms for COCO.

The native cone run yielded two IDs with `blue_cone` and `yellow_cone` labels and 582
rows with valid position, velocity and 3D boxes. The native COCO run yielded six
IDs and 1,323 such rows with `book`, `keyboard`, `tv` and `person` labels. Native p95
capture-to-track publication was 103.91 ms for cones and 103.82 ms for COCO. The
cone run overlapped a COCO optimization, so its timing describes that workload.
The first cold launch of each model was interrupted at approximately 220 s while
the SDK still optimized its engine. The no-camera optimizer completed cones in
397 s with other test/build activity and COCO in 149 s after cones had populated
the shared timing cache. The SDK wrote both optimized files under
`$ZED_DIR/resources`, using a filename derived from the ONNX basename, ONNX MD5
and target configuration. Both warm launches reused their optimized files after
relocating the ONNX into another directory with its original basename and bytes.

The first live fixture sent SIGINT to its launch process. ROS launch delivered
SIGTERM to the container after 5 s, and the warm cone and three Lucid containers
exited cleanly. The corrected fixture sent SIGINT to the whole owned process
group. The warm COCO container received that first shutdown signal and exited
cleanly without escalation.

Both native models publish `ObjectTracks` with the selected ONNX and profile
identity. Searching and terminating tracks carry a prediction flag. For the
other native tracks the per-frame observation state is unknown. A common
`CaptureDetections` result requires a truthful mapping of SDK preprocessing,
filtering, engine provenance and per-frame observations. These runs establish
live associations and SDK field validity with a stationary camera. The observed
delivery rates are below 30 Hz. Identical-frame parity, physical position and
velocity accuracy, native dual-model use, and long installed runs of the
tracking presets remain separate qualification work.

## Lucid detection without SDK tracking

Two 35 s runs used camera `7b185e0d1b87243c014134bd4f1559b64d37c4f4` and
the same two Lucid TensorRT engines, 720p30 GPU settings, camera placement and
observer. Set `zed_detection_mode=off` and vary `zed_depth_mode` between GPU
NEURAL and NEURAL_LIGHT. A CPU-intensive native media build ran concurrently.
One-minute host load averages at start were 2.48 and 4.29, respectively. These
measurements describe the two loaded-host runs.

| Depth mode | RGB-D frames / Hz | RGB-D receipt p95 | Cone results / total boxes / completion p95 | COCO results / total boxes / completion p95 |
| --- | ---: | ---: | ---: | ---: |
| NEURAL | 792 / 22.60 | 72.93 ms | 791 / 1,582 / 86.95 ms | 791 / 2,097 / 88.93 ms |
| NEURAL_LIGHT | 927 / 26.45 | 60.44 ms | 926 / 1,851 / 60.84 ms | 926 / 2,533 / 62.10 ms |

Every received detection result joined the full capture reference of its
original RGB-D frame. Completion age uses the detector's monotonic completion
time, and receipt age uses observer delivery. Both measure from the camera's
reported capture event.

## Artifact identities

| Artifact | SHA-256 |
| --- | --- |
| Cone ONNX | `dcf4d911dee975944a3cca895d92803c3181d8dba670759276c4d71901c8040d` |
| Cone descriptor | `75ab94e47c585c2af8d4e0e0ca8b9901ac0427ffa281f235e3b62a1e82182648` |
| Cone Lucid TensorRT engine | `5d1deb4acda379163a4b868caf19c1a77144047549f9f96c01ef20335f5de9d1` |
| Cone SDK optimized file | `0ed9dbbcc294aa3f93ada22ebcbded8d1dcc49efc69eb098af5301f9ce8248da` |
| COCO ONNX | `3bd80055fc88933446e2d6d4a7ed346caf65f35bd881fd8b2452924d521bf71d` |
| COCO descriptor | `7ee01dbf72a47b96e5277b6a530b97c655398430a8c7f523afd2f34a9867e883` |
| COCO Lucid TensorRT engine | `6517de5455f29aa197b31cde5bedbaa090ec2db002f029c2e0fd5a29d4d0bc14` |
| COCO SDK optimized file | `c6477160620e08ff813d1d36f70ef5fc94b24f39442029cc72cb6444a580725b` |

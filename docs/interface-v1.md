# Detector interface v1

`rgbd_object_detector_interfaces` depends only on standard ROS messages and
`rgbd_camera_interfaces`. The C++ processing library is independent of ROS and
camera SDKs. One `rgbd_object_detector::DetectorNode` is independently executable
or composable; camera, inference and spatial logic retain separate ownership.

Package version 0.3.0 uses `CaptureDetections` schema 2, embedding camera
CaptureReference schema 2. Explicit RGB and independent depth exposure midpoint/
duration are copied from the actual input; legacy acquisition headers and pairing
remain unchanged. Unknown exposure is zero, never substituted with receipt time.
Overlays retain this metadata and reject mismatched depth exposure on combined
results. Rebuild camera interfaces, detector, overlays and recorder together.
The [migration guide](capture-detections-migration.md) records the earlier
breaking ROS type/topic and embedded-field changes from 0.1.0.

Optional presentation publishes an exact-source image and atomic `OverlayFrame`;
see [overlays](overlays.md) for association, bounds, status and measurement fields.
The separate `CombinedOverlayNode` joins two original results with their common
frame and publishes `CombinedOverlayFrame` and `CombinedOverlayStatus` without
changing detector inference or the single-model result contract.

## Input and association

The `frames` subscription accepts the camera's atomic `Frame` bundle with
best-effort keep-last 1. It requires rectified BGR8 and aligned little-endian
16UC1 optical-Z depth, matching virtual intrinsics and explicit depth units.
Image storage may be padded; dimensions are bounded to 1920x1080. Calibration,
headers, sizes, encodings, timing and pairing metadata are checked before use.

This physical-host implementation requires the same Linux monotonic boot clock.
It rejects remote/unknown clock domains, future/stale captures, duplicate or
regressed sequences, and unsupported geometry. It binds to the first valid
source ID; changing the selected device requires restarting the detector.
Configuration is startup-only. The detector never reconfigures or opens a camera.

One worker owns the inference backend. It retains a const shared pointer to the
complete bundle through preprocessing, inference and spatial estimation. One
pending bundle is replaced by newer input. A generation change clears pending
work and invalidates an in-flight old-generation result before publication.
Monotonic acquisition ordering rejects late old-generation arrivals. Calibration
may change only with a new generation. Output age is checked again after inference.
No queue grows with runtime; middleware/executor queues are additional depth 1.

## Model and spatial semantics

Validated selectable model profiles are defined by `models/cones.json` and
`models/yolov8n-coco80.json`; see [model profiles](model-profiles.md). Engine building
is an explicit offline step, not an automatic node-start operation. Runtime checks
engine SHA-256, originating model SHA-256, TensorRT/CUDA runtime, architecture,
GPU identity/compute capability, and every I/O tensor's shape/type/layout/location.
The backend interface can be replaced without changing acquisition or geometry.

Cone preprocessing retains the original bilinear stretch to 640x640. The COCO
profile uses centred letterboxing with padding 114. Both convert BGR to RGB and
scale to [0,1] NCHW float32. Decoding reverses the declared transform into source
pixel coordinates. Boxes are continuous edge coordinates clipped to [0,width] and
[0,height]; width/height are edge differences. Pixel centres are integer coordinates.
NMS is class-aware, ordered by descending score with deterministic index tie-breaks.
Candidate/output limits and truncation are explicit; no partial result looks complete.

Spatial estimation uses the central configurable fraction of each clipped box,
rejects the declared invalid code and depths outside configured bounds, and takes
median Z. It projects that Z along the clipped box-centre ray using the matched
rectified K matrix. `central_roi_median_z_box_center` is a region-based surface
estimate, not the physical cone centre. Background, occlusion and box error can
bias it. Minimum sample count and valid fraction are configurable. Depth MAD,
sample count and valid fraction are descriptive quality measures, not uncertainty
or accuracy bounds. Confidence remains the model's class score.

## Output

`~/capture_detections` is an atomic `CaptureDetections`, one model's results for
one exact capture: original capture/depth/calibration identity,
model/profile/engine/backend identity, preprocessing scale and offsets, stage timing and a
standard `vision_msgs/Detection2DArray` plus one `Spatial` entry per detection.
Thresholds, region/depth settings and the output age limit travel with each result.
The spatial entry's `detection_index` is scoped to this result. Standard detection
IDs remain empty because this component does not track objects. The standard
hypothesis pose/covariance is unavailable (NaN); use the explicit spatial field.

Positions are metres in the unchanged RGB optical frame (x right, y down, z
forward). Acquisition stamps are preserved. Invalid spatial results retain their
2D detection, carry a reason and NaN XYZ, and must not be interpreted as origin.
No orientation, extent, covariance, persistent identity or robot-frame transform
is inferred. A successfully processed empty result replaces prior detections.

`~/status` emits every 200 ms with a 1 s expiry in the declared local clock. It
separates backend readiness, input progress and successful processing, and reports
received/rejected/replaced/stale/superseded/processed counts and queue occupancy.
When no recent successful acquisition remains, readiness becomes unavailable.
Backend errors are terminal for that node instance and release its GPU resources;
the node remains observable in error until explicitly restarted/unloaded.

Latency stages are host monotonic intervals: preprocessing, GPU submission through
completed D2H copy, and decoding/spatial estimation. Total processing excludes
queue wait; source age at completion includes it. These are observed intervals,
not hard deadlines. CUDA synchronization cannot be forcibly preempted by this node.

## Parameters

All are read-only after construction. `model_profile` defaults to the installed
`models/cones.json`. `engine_path` is required; its manifest is the same path plus
`.json`. Detection defaults come from the selected validated profile; both current
profiles declare `score_threshold=0.5`, `iou_threshold=0.5`,
`pre_nms_limit=1000` (1..8400), `max_detections=20` (1..100),
`roi_fraction=0.5`, `min_depth_m=0.1`, `max_depth_m=5.0`,
`min_valid_pixels=5`, `min_valid_fraction=0.05`, `max_frame_age_ms=500`
(10..2000). `use_sim_time=true` is unsupported for this physical-host adapter.
No test-delay or synthetic-detection parameter exists in the production node.

The initial spatial contract accepts a finite declared depth scale from
1e-9 through 1 metre per raw unit. Additional formats, distortion models,
unaligned depth and cross-host timing need explicit extensions and evidence.

## ZED object tracks

The camera can load the detector-owned ROS bridge from `librgbd_detector_zed_bridge.so`
when selecting ZED tracking. Use detector and camera interfaces 0.4.0 or later,
and build both implementations against the same ROS message headers. The ZED
SDK 5.6.0 session belongs to the camera. The default `off` mode leaves Lucid
TensorRT detections and overlays active according to their ordinary selection.

With `lucid_tracking`, configure one or two model profiles and their ordered
`CaptureDetections` topics and track topics on the camera. Deploy the camera and
detectors as composed components with intra-process communication. Each detector
publishes its usual exact-capture result. The bridge arms before frame publication
and matches the complete capture reference, frame header, calibration, source
dimensions and the configured model and profile digests. The capture owner waits
at most the configured handoff deadline (30 ms by default) before the next grab.
A successful empty detection is submitted as an empty box list. Missing or late
input produces `external_boxes_timeout` without an SDK submission. The SDK takes
clockwise native integer pixel corners. The bridge expands continuous Lucid
corners to integer endpoints within the image and counts boxes that collapse on
the right or bottom edge. The SDK tracking result must carry the original SDK
grab timestamp. `handoff_wait_ns` measures the host wait after frame publication.

With `zed_onnx`, configure one Lucid model profile, its exact ONNX artifact and
one track topic on the camera. The bridge checks the ONNX digest and the SDK runs
the custom YOLO-like model with the profile's score threshold. The SDK can return
asynchronously. The owner retains at most eight admitted frame references for up
to 250 ms and joins new results by exact SDK image timestamp. Native ONNX output
uses `ObjectTracks`. Adapting native output to `CaptureDetections` requires
qualification of SDK preprocessing, filtering, engine identity and per-frame
observation semantics.
Qualify the cone and COCO models separately before selecting both.

`ObjectTracks` carries one model's SDK tracking result or a handoff/result
failure. Use the embedded capture time and left optical header. The SDK image
time is the SDK's corresponding `IMAGE` event. The SDK 3D centroid, bounding box
corners and velocity use left optical axes, metres and metres per second, with
independent validity flags. IDs are scoped by source, capture generation, tracker
generation and model. `SEARCHING` and `TERMINATE` are predictions. An SDK track
with a UUID from a submitted box on that capture is observed. Other tracks have
unknown observation status, including SDK-native tracks. An empty `ok` batch
means that SDK retrieval succeeded and returned zero tracks.

Object tracking starts GEN_3 visual-inertial positional processing with area
memory disabled when no SDK position module is active. `positional_processing`
identifies private processing or reuse of the active SDK positional module.
Public odometry remains controlled by its estimator selection.

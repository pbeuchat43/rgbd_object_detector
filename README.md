# rgbd_object_detector

Optional [exact-capture overlays](docs/overlays.md) provide a standard ROS image
for video transport and an atomic image/result interface for capture-aware consumers.
The separate combined presentation node joins two models' results on the same
original capture; see its [verification record](docs/evidence/2026-10-28-combined-overlay/README.md).

Composable C++ RGB-D object detection for the research robot platform. Select a
validated model profile independently of the camera, then derive spatial
estimates from the exact RGB-D bundle used for inference. Acquisition remains in
the separately installed `rgbd_camera` provider.

The detector supports standalone execution and ROS 2 composition. One worker owns
inference and retains its input bundle; one replaceable pending bundle bounds
backlog. Inference and spatial estimation are separate reusable library functions
behind one ROS component. They do not require separate ROS nodes or image copies.

See [the interface](docs/interface-v1.md), [milestone acceptance](docs/milestone.md),
and [build and verification](docs/verification.md). The
[observed milestone results](docs/evidence/2026-10-24-oak-tensorrt/README.md) separate
software checks from live cone observations and record their limits. The initial
0.1.0 was a development milestone, not a stable platform or accuracy claim.
Version 0.2.0 renames the capture result interface and topics; see the
[coordinated migration](docs/capture-detections-migration.md) before rebuilding consumers.
Version 0.3.0 carries camera schema 2 exposure midpoint/duration through detections
and overlays; rebuild the camera interfaces and recorder together.
Version 0.4.0 adds [optional ZED SDK tracking](docs/interface-v1.md#zed-object-tracks)
with the ZED camera provider. The ordinary TensorRT detection and overlay messages
keep their existing schemas.

The [model profile guide](docs/model-profiles.md) covers the existing
[cone model](models/cones.json) and pinned [YOLOv8n COCO model](models/yolov8n-coco80.json).
Profiles pin preprocessing, tensor contracts, classes and artifact identity.
Model weights and target-specific engines are not distributed here.
See [NOTICE.md](NOTICE.md) for provenance and licensing qualifications.

Canonical repository: https://github.com/pbeuchat43/rgbd_object_detector.
New code is MIT, copyright 2026 Paul N. Beuchat.

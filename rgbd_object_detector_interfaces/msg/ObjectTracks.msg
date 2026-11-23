# One ZED SDK tracker result or explicit handoff failure, for one capture and model.
uint16 schema_version 1
std_msgs/Header header
rgbd_camera_interfaces/CaptureReference capture
string calibration_id
uint32 source_width
uint32 source_height
string tracker_generation
string tracker_backend
string positional_processing
string model_id
string model_sha256
string model_profile_sha256
string source_mode
# Supplied only when Lucid boxes contributed to this result.
string external_engine_sha256
string external_inference_backend
# SDK image clock, distinct from capture.acquisition_ns. Zero means unavailable.
int64 sdk_image_ns
# Host monotonic elapsed time after frame publication up to closing the Lucid handoff window.
int64 handoff_wait_ns
int64 published_ns
# State: ok, external_boxes_timeout, sdk_result_unavailable, or sdk_result_expired.
string state
string detail
bool sdk_tracking_ready
uint32 submitted_boxes
uint32 omitted_boxes
bool source_boxes_truncated
bool tracks_truncated
rgbd_object_detector_interfaces/ObjectTrack[<=256] tracks

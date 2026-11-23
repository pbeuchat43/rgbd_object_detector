uint8 STATE_OFF=0
uint8 STATE_TRACKING=1
uint8 STATE_SEARCHING=2
uint8 STATE_TERMINATED=3
uint8 OBSERVATION_UNKNOWN=0
uint8 OBSERVATION_OBSERVED=1
uint8 OBSERVATION_PREDICTED=2

# Nonnegative IDs are scoped by source, capture generation, tracker generation and model.
# -1 means the SDK has no usable identity for this object.
int32 id
uint8 state
uint8 observation
int32 raw_label
string class_id
float32 confidence
# Native integer pixel corners in rectified left, ordered xmin/ymin/xmax/ymax.
bool box_2d_valid
int32[4] box_2d_xyxy
# The SDK expresses these values in the left optical frame named in the batch.
# Missing 3D fields have validity false and NaN coordinates.
bool position_valid
geometry_msgs/Point position_m
bool velocity_valid
geometry_msgs/Vector3 velocity_m_s
bool box_3d_valid
geometry_msgs/Point[8] box_3d_corners_m

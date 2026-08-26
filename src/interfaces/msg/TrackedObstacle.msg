# Sensor-source bit mask.
uint8 SOURCE_NONE=0
uint8 SOURCE_CAMERA=1
uint8 SOURCE_RADAR=2
uint8 SOURCE_SONAR=4
uint8 SOURCE_LIDAR=8

# Environment medium.
uint8 MEDIUM_UNKNOWN=0
uint8 MEDIUM_SURFACE=1
uint8 MEDIUM_UNDERWATER=2

uint32 track_id
string class_name
float32 classification_confidence
float32 existence_probability

geometry_msgs/PoseWithCovariance pose
geometry_msgs/TwistWithCovariance velocity
geometry_msgs/Vector3 size

float32 range_m
float32 bearing_rad
uint8 source_mask
uint8 medium

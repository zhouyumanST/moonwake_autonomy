# Preserve the source image stamp/frame_id, including on error.
std_msgs/Header header
string status
string detail
# frame or watchdog (watchdog messages are not new image frames).
string event
uint64 frame_index
uint32 image_width
uint32 image_height
string calibration_version
float64 processing_ms
float64 age_ms
moonwake_buoy_detector/BuoyCandidate[] candidates

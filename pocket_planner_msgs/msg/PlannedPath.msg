# One atomic geometric-planning result. No time parameterization.
std_msgs/Header header
uint32 schema_version
bool success
string status
string method
float64 planning_time
float64 length
float64 sample_spacing_actual
PathSample[] samples
PathEvent[] events
PathPiece[] pieces
# Full response, including environment, diagnostics and ros_sequence.
string response_json

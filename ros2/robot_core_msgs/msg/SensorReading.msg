# One sensor on the MCU (SENSOR_DATA).
std_msgs/Header header
uint8 index
string name                 # name taken from the bridge's sensor_names parameter (empty if not set)
float32[] values

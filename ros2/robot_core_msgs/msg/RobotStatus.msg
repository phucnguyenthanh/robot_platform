# State of the robot_core MCU and the link (published periodically by the robot_core_bridge node).
uint8 STATE_DISABLED=0
uint8 STATE_ENABLED=1
uint8 STATE_FAULT=2
uint8 STATE_UNKNOWN=255

uint16 FAULT_ESTOP_HW=1
uint16 FAULT_ESTOP_SW=2
uint16 FAULT_CMD_TIMEOUT=4
uint16 FAULT_DRIVER=8

std_msgs/Header header
bool connected
string robot_name
string profile
uint8 state
uint16 faults
string fault_names          # e.g. "ESTOP_HW,CMD_TIMEOUT"
uint32 mcu_rx_ok            # frames received OK by the MCU
uint32 mcu_rx_bad           # corrupt frames received by the MCU
uint64 host_frames_bad      # corrupt frames received by the host
uint64 host_timeouts        # commands that got no reply
uint64 host_async_errors    # fire-and-forget commands rejected by the MCU
uint64 reconnects
float64 rtt_ms              # most recent round-trip time
float64 telemetry_age_ms    # age of the latest JOINT_STATE (-1 if none yet)

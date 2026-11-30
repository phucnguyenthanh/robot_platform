// Joint calibration file (direction and offset of each joint), kept on the host instead of being
// compiled into the MCU firmware. rc_host sends it to the MCU on every (re)connect (SET_JOINT_CALIB);
// the firmware values remain the defaults when no file is used.
//
// Format: a small YAML subset, written by `rc_ctl calib save` and editable by hand.
//
//   robot: hexapod                 # optional: refuse to apply the file to a different MCU
//   joints:
//     L1_coxa:  {direction: 1, offset: 0.0}
//     R1_tibia:                    # block style works too
//       direction: -1
//       offset: -1.5707963
//
// Only the joints listed are changed. direction is +1 or -1; offset is in actuator units
// (rad or m): actuator_value = direction * joint_value + offset.
#pragma once

#include <string>
#include <vector>

#include "rc_host/protocol.hpp"
#include "rc_host/types.hpp"

namespace rc_host
{

/// Parse calibration text. On error returns false and sets err to "<source>:<line>: <reason>".
bool parse_calibration(const std::string & text, Calibration & out, std::string * err,
                       const std::string & source = "calibration");
/// Read and parse a calibration file.
bool load_calibration(const std::string & path, Calibration & out, std::string * err);
/// Serialise to the file format (one flow-style line per joint).
std::string format_calibration(const Calibration & c);
/// Write a calibration file. false (and err) if the file cannot be written.
bool save_calibration(const std::string & path, const Calibration & c, std::string * err);

/// Map joint names to MCU indices. Fails if the robot name or any joint name does not match the MCU.
bool calibration_entries(const Calibration & c, const RobotInfo & info, std::vector<proto::CalibEntry> & out,
                         std::string * err);
/// Build a Calibration from a JOINT_CALIB reply (every joint of the MCU).
Calibration calibration_from_mcu(const RobotInfo & info, const proto::JointCalibMsg & msg);

}  // namespace rc_host

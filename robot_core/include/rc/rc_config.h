/**
 * @file rc_config.h
 * @brief Compile-time limits. Override with -D in the build system if needed,
 *        e.g. -DRC_MAX_JOINTS=24 to save RAM on a small MCU.
 */
#ifndef RC_CONFIG_H
#define RC_CONFIG_H

/** Maximum number of joints per robot (hexapod 18, arm 6, rover 2-4...). */
#ifndef RC_MAX_JOINTS
#define RC_MAX_JOINTS 32
#endif

/** Maximum number of sensors. */
#ifndef RC_MAX_SENSORS
#define RC_MAX_SENSORS 8
#endif

/** Maximum number of values a sensor returns per read (IMU: 6, battery: 1, ...). */
#ifndef RC_MAX_SENSOR_VALUES
#define RC_MAX_SENSOR_VALUES 8
#endif

/** Host <-> MCU protocol version. Bump whenever the message format changes. */
#define RC_PROTOCOL_VERSION 1

/**
 * Maximum payload size (excluding CRC/COBS).
 * Largest JOINT_STATE = 2 (header) + 4 + 1 + RC_MAX_JOINTS * 8.
 */
#ifndef RC_MAX_PAYLOAD
#define RC_MAX_PAYLOAD (8 + RC_MAX_JOINTS * 8)
#endif

/** Maximum size of an encoded frame: payload + CRC(2) + COBS overhead + 0x00. */
#define RC_MAX_FRAME (RC_MAX_PAYLOAD + 2 + (RC_MAX_PAYLOAD + 2) / 254 + 2)

/** Number of bytes read from the HAL per call in rc_core_poll_comm(). */
#ifndef RC_COMM_CHUNK
#define RC_COMM_CHUNK 64
#endif

#endif /* RC_CONFIG_H */

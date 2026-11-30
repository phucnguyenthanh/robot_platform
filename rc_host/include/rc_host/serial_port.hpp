// Serial port on Linux (termios). Works for USB CDC (/dev/ttyACM*),
// USB-UART (/dev/ttyUSB*), the Pi's GPIO UART (/dev/ttyAMA0) and pty (virtual MCU).
#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <string>

namespace rc_host
{

class SerialPort
{
public:
  SerialPort() = default;
  ~SerialPort();
  SerialPort(const SerialPort &) = delete;
  SerialPort & operator=(const SerialPort &) = delete;

  /// Open the port in raw 8N1 mode, no flow control, exclusive lock (TIOCEXCL).
  /// baud: 9600..4000000 (standard termios values). Returns false and writes the reason to err.
  bool open(const std::string & path, int baud, std::string * err = nullptr);
  void close();
  bool is_open() const { return fd_ >= 0; }

  /// Read up to len bytes, waiting at most timeout_ms.
  /// > 0: number of bytes; 0: timed out; -1: port lost (cable unplugged, virtual MCU closed) or error.
  long read(uint8_t * buf, size_t len, int timeout_ms);

  /// Write all len bytes within timeout_ms. false on error or timeout.
  bool write_all(const uint8_t * data, size_t len, int timeout_ms);

  /// Discard stale data in the driver's input/output buffers.
  void flush();

  int fd() const { return fd_.load(); }

private:
  std::atomic<int> fd_{-1};  // atomic: accessed by both the reader and the supervisor thread
};

}  // namespace rc_host

#include "rc_host/serial_port.hpp"

#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cstring>

namespace rc_host
{
namespace
{

speed_t to_speed(int baud)
{
  switch (baud) {
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 500000: return B500000;
    case 576000: return B576000;
    case 921600: return B921600;
    case 1000000: return B1000000;
    case 1500000: return B1500000;
    case 2000000: return B2000000;
    case 3000000: return B3000000;
    case 4000000: return B4000000;
    default: return 0;
  }
}

void set_err(std::string * err, const std::string & msg)
{
  if (err) {
    *err = msg;
  }
}

}  // namespace

SerialPort::~SerialPort() { close(); }

bool SerialPort::open(const std::string & path, int baud, std::string * err)
{
  close();
  speed_t speed = to_speed(baud);
  if (speed == 0) {
    set_err(err, "unsupported baud rate: " + std::to_string(baud));
    return false;
  }
  int fd = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (fd < 0) {
    set_err(err, "cannot open " + path + ": " + std::strerror(errno));
    return false;
  }
  // Exclusive lock: other processes cannot open the port concurrently. Ignored if unsupported.
  (void)::ioctl(fd, TIOCEXCL);
  termios tio{};
  if (::tcgetattr(fd, &tio) != 0) {
    set_err(err, path + " is not a tty device: " + std::strerror(errno));
    ::close(fd);
    return false;
  }
  ::cfmakeraw(&tio);
  tio.c_cflag |= CLOCAL | CREAD;
  tio.c_cflag &= ~(CSTOPB | PARENB | CRTSCTS);
  tio.c_cflag = (tio.c_cflag & ~CSIZE) | CS8;
  tio.c_iflag &= ~(IXON | IXOFF | IXANY);
  tio.c_cc[VMIN] = 0;
  tio.c_cc[VTIME] = 0;
  ::cfsetispeed(&tio, speed);
  ::cfsetospeed(&tio, speed);
  if (::tcsetattr(fd, TCSANOW, &tio) != 0) {
    set_err(err, "cannot configure " + path + ": " + std::strerror(errno));
    ::close(fd);
    return false;
  }
  fd_ = fd;
  flush();
  return true;
}

void SerialPort::close()
{
  int fd = fd_.exchange(-1);
  if (fd >= 0) {
    // Release the exclusive lock: the flag lives on the tty, not the fd, so it survives close()
    // while anyone else still has the device open (e.g. the virtual MCU holding its pty slave),
    // and every later open by a non-root user would then fail with EBUSY.
    (void)::ioctl(fd, TIOCNXCL);
    ::close(fd);
  }
}

void SerialPort::flush()
{
  int fd = fd_.load();
  if (fd >= 0) {
    ::tcflush(fd, TCIOFLUSH);
  }
}

long SerialPort::read(uint8_t * buf, size_t len, int timeout_ms)
{
  int fd = fd_.load();
  if (fd < 0) {
    return -1;
  }
  pollfd p{fd, POLLIN, 0};
  int r = ::poll(&p, 1, timeout_ms);
  if (r == 0) {
    return 0;
  }
  if (r < 0) {
    return (errno == EINTR) ? 0 : -1;
  }
  if (p.revents & (POLLERR | POLLNVAL)) {
    return -1;
  }
  ssize_t n = ::read(fd, buf, len);
  if (n > 0) {
    return n;
  }
  if (n < 0 && (errno == EAGAIN || errno == EINTR)) {
    return 0;
  }
  // poll reports data/HUP but read returns 0 or EIO: the device has disappeared
  return -1;
}

bool SerialPort::write_all(const uint8_t * data, size_t len, int timeout_ms)
{
  int fd = fd_.load();
  if (fd < 0) {
    return false;
  }
  auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
  size_t done = 0;
  while (done < len) {
    ssize_t n = ::write(fd, data + done, len - done);
    if (n > 0) {
      done += static_cast<size_t>(n);
      continue;
    }
    if (n < 0 && errno != EAGAIN && errno != EINTR) {
      return false;
    }
    auto left = std::chrono::duration_cast<std::chrono::milliseconds>(
                  deadline - std::chrono::steady_clock::now()).count();
    if (left <= 0) {
      return false;
    }
    pollfd p{fd, POLLOUT, 0};
    if (::poll(&p, 1, static_cast<int>(left)) <= 0 || (p.revents & (POLLERR | POLLHUP | POLLNVAL))) {
      return false;
    }
  }
  return true;
}

}  // namespace rc_host

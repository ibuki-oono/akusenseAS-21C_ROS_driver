// AKU-SENSE AS-21C LiDAR driver publishing sensor_msgs/LaserScan.
#include <arpa/inet.h>
#include <fcntl.h>
#include <netdb.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

namespace
{
using Clock = std::chrono::steady_clock;
using std::chrono::seconds;
using std::chrono::milliseconds;

constexpr std::array<uint8_t, 40> kStartCommand = {
  0xA5, 0x96, 0xEC, 0xF5, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x6C, 0x07, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x28, 0x00, 0x00, 0x00, 0xE1, 0x91, 0xEC, 0xF4};
constexpr std::array<uint8_t, 40> kKeepAliveCommand = {
  0xA5, 0x96, 0xEC, 0xF5, 0x00, 0x00, 0x00, 0x01, 0x01, 0x00, 0x00, 0x00, 0x0A, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x28, 0x00, 0x00, 0x00, 0x87, 0x96, 0xEC, 0xF4};

constexpr size_t kHeaderLength = 40;    // bytes 32:36 hold the total frame length
constexpr size_t kScanMetaLength = 24;  // scan payload: bytes 20:24 hold the point count
constexpr size_t kMaxFrameLength = 65536;
constexpr double kFullAngle = 2.61666;  // the sensor covers -150 to +150 deg
constexpr uint16_t kNoEcho = 2001;      // raw distance (cm) when nothing is detected
constexpr float kShadowMinJump = 0.03f;  // m; smaller range steps are treated as noise

constexpr auto kKeepAlivePeriod = seconds(1);
constexpr auto kReceiveTimeout = seconds(3);  // scans normally arrive every 0.17 s
constexpr auto kRetryWait = seconds(1);
constexpr int kPollMs = 100;                  // how quickly a stop request is noticed

uint32_t read_u32(const uint8_t * data)
{
  uint32_t value;
  std::memcpy(&value, data, sizeof(value));  // the sensor is little-endian, like the host
  return value;
}

class Socket
{
public:
  explicit Socket(int fd)
  : fd_(fd) {}
  ~Socket() {if (fd_ >= 0) {close(fd_);}}
  Socket(const Socket &) = delete;
  Socket & operator=(const Socket &) = delete;
  int fd() const {return fd_;}

private:
  int fd_;
};
}  // namespace

class LidarDriverNode : public rclcpp::Node
{
public:
  LidarDriverNode()
  : Node("lidar_node")
  {
    ip_ = declare_parameter<std::string>("lidar_ip", "192.168.1.0");
    port_ = declare_parameter<int>("lidar_port", 2112);
    limit_min_ = declare_parameter<double>("angle_min_limit", -kFullAngle);
    limit_max_ = declare_parameter<double>("angle_max_limit", kFullAngle);
    shadow_filter_ = declare_parameter<bool>("shadow_filter", true);
    const double min_angle_deg = declare_parameter<double>("shadow_min_angle_deg", 10.0);
    shadow_tan_ = static_cast<float>(std::tan(min_angle_deg * M_PI / 180.0));
    RCLCPP_INFO(
      get_logger(), "Target: %s:%d, Output Range: %f to %f",
      ip_.c_str(), port_, limit_min_, limit_max_);

    publisher_ = create_publisher<sensor_msgs::msg::LaserScan>("scan", 10);
    scan_.header.frame_id = "laser_frame";
    scan_.range_min = 0.05f;
    scan_.range_max = 30.0f;

    // The socket is owned by this thread only, so no locking is needed.
    thread_ = std::thread(&LidarDriverNode::run, this);
  }

  ~LidarDriverNode() override
  {
    stopping_ = true;
    thread_.join();
  }

private:
  bool running() const {return !stopping_ && rclcpp::ok();}

  // Connect and receive until stopped, reconnecting on any error.
  void run()
  {
    std::string last_error;
    while (running()) {
      try {
        Socket socket(connect_to_sensor());
        send_command(socket.fd(), kStartCommand);
        RCLCPP_INFO(get_logger(), "LiDAR connected.");
        last_error.clear();
        receive(socket.fd());
      } catch (const std::exception & error) {
        // Log each new failure once instead of on every retry.
        if (running() && last_error != error.what()) {
          last_error = error.what();
          RCLCPP_WARN(get_logger(), "Connection lost: %s. Retrying.", error.what());
        }
      }
      const auto retry_at = Clock::now() + kRetryWait;
      while (running() && Clock::now() < retry_at) {
        std::this_thread::sleep_for(milliseconds(kPollMs));
      }
    }
  }

  int connect_to_sensor()
  {
    addrinfo hints{};
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_STREAM;
    addrinfo * found = nullptr;
    const int status = getaddrinfo(ip_.c_str(), std::to_string(port_).c_str(), &hints, &found);
    if (status != 0) {
      throw std::runtime_error(gai_strerror(status));
    }
    std::unique_ptr<addrinfo, decltype(&freeaddrinfo)> address(found, freeaddrinfo);

    const int fd = ::socket(address->ai_family, address->ai_socktype, address->ai_protocol);
    if (fd < 0) {
      throw std::runtime_error(std::strerror(errno));
    }
    // Non-blocking, so that connecting has a timeout and can be interrupted.
    fcntl(fd, F_SETFL, fcntl(fd, F_GETFL) | O_NONBLOCK);
    int error = 0;
    if (connect(fd, address->ai_addr, address->ai_addrlen) != 0) {
      error = errno;
    }
    if (error == EINPROGRESS) {
      const auto deadline = Clock::now() + kReceiveTimeout;
      pollfd event{fd, POLLOUT, 0};
      error = ETIMEDOUT;
      while (running() && Clock::now() < deadline) {
        if (poll(&event, 1, kPollMs) > 0) {
          socklen_t length = sizeof(error);
          getsockopt(fd, SOL_SOCKET, SO_ERROR, &error, &length);
          break;
        }
      }
    }
    if (error != 0) {
      close(fd);
      throw std::runtime_error(std::strerror(error));
    }
    return fd;
  }

  static void send_command(int fd, const std::array<uint8_t, 40> & command)
  {
    // 40 bytes always fit in the send buffer unless the link is dead.
    if (send(fd, command.data(), command.size(), MSG_NOSIGNAL) !=
      static_cast<ssize_t>(command.size()))
    {
      throw std::runtime_error("failed to send a command");
    }
  }

  // Split the TCP stream into frames and send the keep-alive.
  void receive(int fd)
  {
    size_t filled = 0;
    auto last_data = Clock::now();
    auto next_keep_alive = last_data + kKeepAlivePeriod;
    pollfd event{fd, POLLIN, 0};

    while (running()) {
      if (poll(&event, 1, kPollMs) > 0) {
        const ssize_t size = recv(fd, buffer_.data() + filled, buffer_.size() - filled, 0);
        if (size == 0) {
          throw std::runtime_error("closed by the sensor");
        }
        if (size < 0) {
          if (errno != EAGAIN && errno != EINTR) {
            throw std::runtime_error(std::strerror(errno));
          }
        } else {
          filled += static_cast<size_t>(size);
          last_data = Clock::now();
        }
      }

      size_t start = 0;
      while (filled - start >= kHeaderLength) {
        const uint8_t * frame = buffer_.data() + start;
        const size_t length = read_u32(frame + 32);
        if (std::memcmp(frame, kStartCommand.data(), 4) != 0 ||
          length < kHeaderLength || length > kMaxFrameLength)
        {
          throw std::runtime_error("invalid frame header");
        }
        if (filled - start < length) {
          break;
        }
        if (frame[12] == 0x85 && frame[13] == 0x03) {
          publish_scan(frame + kHeaderLength, length - kHeaderLength);
        }
        start += length;
      }
      if (start > 0) {
        // Move the incomplete frame to the front of the buffer.
        std::memmove(buffer_.data(), buffer_.data() + start, filled - start);
        filled -= start;
      }

      const auto now = Clock::now();
      if (now - last_data >= kReceiveTimeout) {
        throw std::runtime_error("no data from the sensor");
      }
      if (now >= next_keep_alive) {
        send_command(fd, kKeepAliveCommand);
        next_keep_alive = now + kKeepAlivePeriod;
      }
    }
  }

  // Compute the angle limits; only needed when the point count changes.
  void set_geometry(size_t num_points)
  {
    const double increment = 2 * kFullAngle / static_cast<double>(num_points - 1);
    const auto index = [&](double angle) {
        const double clamped = std::min(kFullAngle, std::max(-kFullAngle, angle));
        const auto i = static_cast<long>((clamped + kFullAngle) / increment);
        return static_cast<size_t>(std::clamp<long>(i, 0, static_cast<long>(num_points) - 1));
      };
    first_ = index(limit_min_);
    const size_t last = index(limit_max_);
    count_ = last >= first_ ? last - first_ + 1 : 0;
    scan_.angle_min = static_cast<float>(-kFullAngle + first_ * increment);
    scan_.angle_max = static_cast<float>(-kFullAngle + last * increment);
    scan_.angle_increment = static_cast<float>(increment);
    sin_ = static_cast<float>(std::sin(increment));
    cos_ = static_cast<float>(std::cos(increment));
    scan_.ranges.resize(count_);
    shadow_.resize(count_);
    num_points_ = num_points;
  }

  // Set mixed-pixel points trailing from object edges to NaN: the range jumps
  // towards both neighbours, nearly along the laser beam.
  void remove_shadow_points()
  {
    auto & ranges = scan_.ranges;
    std::fill(shadow_.begin(), shadow_.end(), 0);
    bool previous_step = false;
    for (size_t i = 0; i + 1 < ranges.size(); ++i) {
      const float near = ranges[i];
      const float far = ranges[i + 1];
      bool step = true;  // a missing neighbour counts as a jump
      if (!std::isnan(near) && !std::isnan(far)) {
        step = std::fabs(far - near) > kShadowMinJump &&
          std::min(near, far) * sin_ < std::fabs(near - far * cos_) * shadow_tan_;
      }
      shadow_[i] = i > 0 && previous_step && step;
      previous_step = step;
    }
    for (size_t i = 0; i < ranges.size(); ++i) {
      if (shadow_[i]) {
        ranges[i] = std::numeric_limits<float>::quiet_NaN();
      }
    }
  }

  void publish_scan(const uint8_t * payload, size_t length)
  {
    if (length < kScanMetaLength) {
      return;
    }
    const size_t num_points = read_u32(payload + 20);
    if (num_points < 2 || num_points > (length - kScanMetaLength) / 2) {
      return;
    }
    if (num_points != num_points_) {
      set_geometry(num_points);
    }

    const uint8_t * data = payload + kScanMetaLength + 2 * first_;
    for (size_t i = 0; i < count_; ++i) {
      uint16_t distance;
      std::memcpy(&distance, data + 2 * i, sizeof(distance));
      scan_.ranges[i] = distance >= kNoEcho ?
        std::numeric_limits<float>::quiet_NaN() : static_cast<float>(distance / 100.0);
    }
    if (shadow_filter_) {
      remove_shadow_points();
    }
    scan_.header.stamp = now();
    if (running()) {
      publisher_->publish(scan_);
    }
  }

  std::string ip_;
  int port_;
  double limit_min_;
  double limit_max_;
  bool shadow_filter_;
  float shadow_tan_;

  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr publisher_;
  sensor_msgs::msg::LaserScan scan_;
  std::vector<uint8_t> buffer_ = std::vector<uint8_t>(kMaxFrameLength);
  std::vector<uint8_t> shadow_;
  size_t num_points_ = 0;
  size_t first_ = 0;
  size_t count_ = 0;
  float sin_ = 0.0f;
  float cos_ = 1.0f;

  std::atomic<bool> stopping_{false};
  std::thread thread_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LidarDriverNode>());
  rclcpp::shutdown();
  return 0;
}

//
// Created by yenkn on 2020/9/27.
//
#include <ros/ros.h>
#include <std_msgs/Float64.h>
#include <sandbox_msgs/ChassisCommand.h>
#include <hal/tiny_serial.h>
#include <TinyProtocol.h>
#include <algorithm>
#include <thread>
#include <atomic>
#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <iomanip>
#include <sstream>
#include <limits.h>
#include <poll.h>
#include <std_msgs/String.h>

ros::Publisher velocity_publisher_, diagnostics_, fault_publisher_;
std::atomic<int> serial_error{0}, rx_result{0};
std::atomic<unsigned long> feedback_count{0}, rx_bytes{0}, rx_errors{0};
std::atomic<int> feedback_cm_s{0};
// TX counters belong to the single ROS callback thread.
int tx_bytes = 0, tx_calls = 0, tx_zero = 0;
bool stop_frame = false;

void SerialFault(int code, const char* operation) {
  int expected = 0;
  if (!serial_error.compare_exchange_strong(expected, code)) return;
  std_msgs::String fault;
  fault.data = std::string(operation) + " errno=" + std::to_string(code) +
               " " + std::strerror(code);
  ROS_ERROR("[chassis] %s; motion inhibited until restart", fault.data.c_str());
  fault_publisher_.publish(fault);
}
double chassis_max_steer_angle_ = 0.50;

#define MSG_TYPE_TWIST 0xe1
#define MSG_TYPE_PID 0xe2
#define MSG_TYPE_VELOCITY 0xe3

struct TwistMessage {
  int16_t velocity;
  int16_t angle;
};

struct PIDMessage {
  float kp;
  float ki;
};

struct VelocityMessage {
  int16_t velocity;
};

typedef unsigned char byte;

void handle_message(byte type, byte *data, int len) {
  if(type == MSG_TYPE_VELOCITY) {
    if(len != sizeof(VelocityMessage)) return;
    VelocityMessage vel;
    std::memcpy(&vel, data, sizeof(vel));
    feedback_cm_s = vel.velocity;
    ++feedback_count;
    std_msgs::Float64 msg;
    msg.data = vel.velocity / 100.0;
    velocity_publisher_.publish(msg);
  }
}

int16_t generate_message(byte target, byte type, const byte *data, int16_t len, byte *out) {
  int16_t pos = 0, dpos = 0;

  out[pos++] = target;
  out[pos++] = type;

  while(dpos < len) {
    out[pos++] = data[dpos++];
  }

  return pos;
}

tiny_serial_handle_t port_handle;
Tiny::ProtoLight proto, receiver;  // independent HDLC state per direction

void cmd_vel_cb(const sandbox_msgs::ChassisCommandConstPtr &msg) {
  // A read fault may leave TX usable. Still allow explicit stop frames on
  // this same descriptor, never a motion command or a reconnect.
  stop_frame = msg->throttle == 0.0 && msg->steering == 0.0;
  if (serial_error.load() && !stop_frame) return;
  const double received = ros::Time::now().toSec();
  // Match the chassis conversion used by the verified fork_planner runtime.
  // Planner and PP limits remain stricter than this final physical boundary.
  const double steering_rad = std::max(
      -chassis_max_steer_angle_,
      std::min(chassis_max_steer_angle_, -msg->steering));
  double steering = steering_rad / M_PI * 180.0;
  double throttle = std::max(std::min(msg->throttle * 100, 26.0), -26.0);
  TwistMessage twist = {
      int16_t (throttle),
      int16_t (steering),
  };

  static byte buf[100] = { 0 };  // HDLC may retain the pointer until end() on errors.
  int16_t size = generate_message((unsigned char)msg->target, MSG_TYPE_TWIST, (byte *)&twist, sizeof(TwistMessage), buf);
  tx_bytes = tx_calls = tx_zero = 0;
  // The buffer overload returns payload length or a negative Tiny error.
  // Serial callbacks see escaped HDLC bytes. Neither is an MCU ACK.
  const int result = proto.write(reinterpret_cast<char *>(buf), size);
  if (result != size || tx_bytes < size)
    SerialFault(EIO, "TinyProtocol TX incomplete");
  std::ostringstream row;
  row << std::setprecision(17) << received << ',' << msg->target << ','
      << msg->throttle << ',' << msg->steering << ',' << twist.velocity << ','
      << twist.angle << ',' << size << ',' << result << ',' << tx_bytes << ','
      << tx_calls << ',' << tx_zero << ',' << serial_error.load() << ','
      << rx_bytes.load() << ',' << rx_result.load() << ',' << rx_errors.load()
      << ',' << feedback_count.load() << ',' << feedback_cm_s.load() << ','
      << ros::Time::now().toSec();
  std_msgs::String report;
  report.data = row.str();
  diagnostics_.publish(report);
  ROS_INFO_THROTTLE(1, "[chassis] target=%d encoded=(%d,%d) proto=%d/%d "
                    "serial_bytes=%d feedback_count=%lu", msg->target,
                    twist.velocity, twist.angle, result, size, tx_bytes,
                    feedback_count.load());
}

int serial_send_fd(void *p, const void *buf, int len) {
  if (serial_error.load() && !stop_frame) return -1;
  ++tx_calls;
  errno = 0;
  const int n = tiny_serial_send(port_handle, buf, len);
  const int code = errno;
  if (n < 0) SerialFault(code ? code : EIO, "write");
  else if (n == 0) ++tx_zero;
  else tx_bytes += n;
  return n;
}

int serial_receive_fd(void *p, void *buf, int len) {
  if (serial_error.load()) return -1;
  errno = 0;
  const int n = tiny_serial_read(port_handle, buf, len);
  const int code = errno;
  if (n > 0) rx_bytes += n;
  if (n < 0) SerialFault(code ? code : EIO, "read");
  if (n == 0) {
    // The Linux HAL can report both idle timeout and hangup as zero.
    pollfd fd{port_handle, POLLIN, 0};
    if (poll(&fd, 1, 0) > 0 && (fd.revents & (POLLERR | POLLHUP | POLLNVAL)))
      SerialFault(ENODEV, "serial poll error/hangup");
  }
  return n;
}

int main(int argc, char **argv) {
  ros::init(argc, argv, "chassis_node");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");
  std::string serial_port = "/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0";
  pnh.param<std::string>("serial_port", serial_port, serial_port);
  pnh.param("chassis_max_steer_angle", chassis_max_steer_angle_,
            chassis_max_steer_angle_);
  chassis_max_steer_angle_ = std::max(0.0, chassis_max_steer_angle_);
  char path[PATH_MAX];
  const char* resolved = realpath(serial_port.c_str(), path);
  ROS_INFO("[chassis] requested=%s resolved=%s baud=57600 max_steer=%.3f",
           serial_port.c_str(), resolved ? resolved : "(unresolved)",
           chassis_max_steer_angle_);
  errno = 0;
  port_handle = tiny_serial_open(serial_port.c_str(), 57600);
  if (port_handle == TINY_SERIAL_INVALID) {
    const int code = errno;
    ROS_FATAL("[chassis] open/configure %s failed errno=%d %s",
              serial_port.c_str(), code, std::strerror(code));
    return 1;
  }
  const std::string fd_path = "/proc/self/fd/" + std::to_string(port_handle);
  ROS_INFO("[chassis] opened fd=%d device=%s baud=57600", port_handle,
           realpath(fd_path.c_str(), path) ? path : serial_port.c_str());
  if (!proto.enableCheckSum() || !receiver.enableCheckSum()) {
    ROS_FATAL("[chassis] TinyProtocol checksum unavailable");
    tiny_serial_close(port_handle);
    return 1;
  }
  velocity_publisher_ = nh.advertise<std_msgs::Float64>("/velocity", 1);
  diagnostics_ = nh.advertise<std_msgs::String>("/chassis/diagnostics", 50);
  fault_publisher_ = nh.advertise<std_msgs::String>("/chassis/fault", 1, true);
  proto.begin(serial_send_fd, serial_receive_fd);
  receiver.begin(serial_send_fd, serial_receive_fd);
  std::atomic<bool> terminate{false};
  std::thread rx_thread;
  int exit_code = 0;
  try {
    rx_thread = std::thread([&terminate]() {
      Tiny::Packet<12> packet;
      while (!terminate.load() && !serial_error.load()) {
        const int len = receiver.read(packet);
        rx_result = len;
        if (len > 1) {
          auto* data = reinterpret_cast<byte*>(packet.data());
          handle_message(data[0], data + 1, len - 1);
        } else if (len < 0 && len != TINY_ERR_TIMEOUT) {
          ++rx_errors;
          ROS_WARN_THROTTLE(2, "[chassis] TinyProtocol RX result=%d", len);
        }
      }
    });
    auto commands = nh.subscribe("/chassis", 1, cmd_vel_cb);
    ros::spin();
  } catch (const std::exception& e) {
    ROS_FATAL("[chassis] %s", e.what());
    exit_code = 1;
  }
  terminate = true;
  if (rx_thread.joinable()) rx_thread.join();
  receiver.end();
  proto.end();
  tiny_serial_close(port_handle);
  return exit_code;
}

#include <array>
#include <cmath>
#include <cstddef>
#include <mutex>
#include <stdexcept>
#include <string>

#include <geometry_msgs/Point.h>
#include <geometry_msgs/PoseStamped.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/ExtendedState.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/State.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>

namespace {

constexpr double kSetpointHz = 20.0;
constexpr double kTakeoffHeight = 2.0;
constexpr double kSideLength = 1.0;
constexpr double kDefaultTakeoffSeconds = 10.0;
constexpr double kDefaultLegSeconds = 5.0;
constexpr double kOdomMaxAge = 0.5;
constexpr double kStateMaxAge = 3.0;
constexpr double kMaxSetpointGap = 0.25;

struct Waypoint {
  const char* name;
  double forward;
  double right;
};

const std::array<Waypoint, 5> kRoute{{
    {"takeoff", 0.0, 0.0},
    {"forward", kSideLength, 0.0},
    {"right", kSideLength, kSideLength},
    {"back", 0.0, kSideLength},
    {"left", 0.0, 0.0},
}};

geometry_msgs::Point targetPoint(const geometry_msgs::Point& origin, double yaw,
                                 const Waypoint& waypoint) {
  // The body frame is forward-left-up, so right is along negative body Y.
  geometry_msgs::Point point;
  point.x = origin.x + waypoint.forward * std::cos(yaw) + waypoint.right * std::sin(yaw);
  point.y = origin.y + waypoint.forward * std::sin(yaw) - waypoint.right * std::cos(yaw);
  point.z = origin.z + kTakeoffHeight;
  return point;
}

template <typename Check>
bool pollUntil(Check check, double timeout) {
  const ros::Time deadline = ros::Time::now() + ros::Duration(timeout);
  ros::Rate rate(kSetpointHz);
  while (ros::ok() && ros::Time::now() < deadline) {
    if (check()) {
      return true;
    }
    rate.sleep();
  }
  return false;
}

template <typename Check>
void waitFor(Check check, double timeout, const std::string& failure) {
  if (!pollUntil(check, timeout)) {
    throw std::runtime_error(failure);
  }
}

bool isRecent(const ros::Time& now, const ros::Time& received, double max_age) {
  const double age = (now - received).toSec();
  return age >= 0.0 && age <= max_age;
}

const char* odometryIssue(const nav_msgs::Odometry& message) {
  if (message.header.frame_id.empty()) {
    return "empty frame_id";
  }
  const auto& p = message.pose.pose.position;
  if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
    return "non-finite position";
  }
  const auto& q = message.pose.pose.orientation;
  const double norm = std::hypot(std::hypot(q.x, q.y), std::hypot(q.z, q.w));
  return norm >= 0.5 && norm <= 1.5 ? nullptr : "invalid orientation quaternion";
}

struct FlightState {
  mavros_msgs::State::ConstPtr fcu;
  nav_msgs::Odometry::ConstPtr odom;
  ros::Time stream_start;
  bool on_ground = false;
  bool control_lost = false;

  bool readyToArm() const { return fcu && !fcu->armed && on_ground && odom; }
};

class SquareMission {
 public:
  explicit SquareMission(ros::NodeHandle& node) : node_(node) {
    setpoints_ = node_.advertise<geometry_msgs::PoseStamped>("mavros/setpoint_position/local", 1);
    state_sub_ = node_.subscribe("mavros/state", 1, &SquareMission::onState, this);
    extended_sub_ = node_.subscribe("mavros/extended_state", 1, &SquareMission::onExtendedState, this);
    odom_sub_ = node_.subscribe("mavros/local_position/odom", 1, &SquareMission::onOdometry, this);
    mode_client_ = node_.serviceClient<mavros_msgs::SetMode>("mavros/set_mode");
    arm_client_ = node_.serviceClient<mavros_msgs::CommandBool>("mavros/cmd/arming");
  }

  int run() {
    ros::Timer timer;
    try {
      ros::NodeHandle private_node("~");
      double takeoff_seconds, leg_seconds;
      private_node.param("takeoff_seconds", takeoff_seconds, kDefaultTakeoffSeconds);
      private_node.param("leg_seconds", leg_seconds, kDefaultLegSeconds);
      if (!std::isfinite(takeoff_seconds) || takeoff_seconds <= 0.0 ||
          !std::isfinite(leg_seconds) || leg_seconds <= 0.0) {
        throw std::runtime_error("takeoff_seconds and leg_seconds must be finite and positive");
      }
      ROS_INFO("Waiting for PX4, fresh odometry and a disarmed vehicle on the ground");
      if (!mode_client_.waitForExistence(ros::Duration(15.0)) ||
          !arm_client_.waitForExistence(ros::Duration(15.0))) {
        throw std::runtime_error("MAVROS mode or arming service unavailable");
      }
      nav_msgs::Odometry::ConstPtr initial_odom;
      const bool ready = pollUntil([&] {
        const FlightState state = snapshot();
        if (!state.readyToArm()) {
          return false;
        }
        initial_odom = state.odom;
        return true;
      }, 15.0);
      if (!ready) {
        if (!ros::ok()) {
          return 1;
        }
        throw std::runtime_error("Preflight timed out. " + preflightStatus());
      }

      const auto& origin = initial_odom->pose.pose.position;
      const auto& q = initial_odom->pose.pose.orientation;
      const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                                    q.w * q.w + q.x * q.x - q.y * q.y - q.z * q.z);
      {
        std::lock_guard<std::mutex> lock(mutex_);
        setpoint_.header.frame_id = initial_odom->header.frame_id;
        setpoint_.pose.position = origin;
        setpoint_.pose.orientation.z = std::sin(yaw / 2.0);
        setpoint_.pose.orientation.w = std::cos(yaw / 2.0);
        publishing_ = true;
      }
      // The timer runs on the ROS spinner while the main thread calls services.
      timer = node_.createTimer(ros::Duration(1.0 / kSetpointHz), &SquareMission::publishSetpoint, this);
      startOffboard();
      for (std::size_t index = 0; index < kRoute.size(); ++index) {
        const Waypoint& waypoint = kRoute[index];
        const double hold_seconds = index == 0 ? takeoff_seconds : leg_seconds;
        holdSetpoint(waypoint.name, targetPoint(origin, yaw, waypoint), hold_seconds);
      }
      land();
      ROS_INFO("Square complete: landed and disarmed");
      return 0;
    } catch (const std::exception& error) {
      ROS_ERROR("Square mission stopped: %s", error.what());
      const FlightState state = snapshot();
      if (ros::ok() && arm_requested_ && !land_requested_ && !state.control_lost &&
          state.fcu && state.fcu->armed && state.fcu->mode == "OFFBOARD") {
        if (state.odom) {
          setTarget(state.odom->pose.pose.position);
        } else {
          timer.stop();
        }
        try {
          land();
        } catch (const std::exception& landing_error) {
          ROS_ERROR("Abort landing was not confirmed: %s", landing_error.what());
        }
      }
      timer.stop();
      return 1;
    }
  }

 private:
  void onState(const mavros_msgs::State::ConstPtr& message) {
    std::lock_guard<std::mutex> lock(mutex_);
    fcu_ = message;
    state_time_ = ros::Time::now();
    if (arm_requested_ && (!message->connected || message->mode != "OFFBOARD")) {
      control_lost_ = true;
    }
  }

  void onExtendedState(const mavros_msgs::ExtendedState::ConstPtr& message) {
    std::lock_guard<std::mutex> lock(mutex_);
    extended_state_ = message;
    landed_time_ = ros::Time::now();
  }

  void onOdometry(const nav_msgs::Odometry::ConstPtr& message) {
    const char* issue = odometryIssue(*message);
    std::lock_guard<std::mutex> lock(mutex_);
    odom_ = message;
    odom_issue_ = issue;
    odom_time_ = ros::Time::now();
  }

  std::string preflightStatus() {
    std::lock_guard<std::mutex> lock(mutex_);
    const ros::Time now = ros::Time::now();

    std::string fcu_status = "no messages";
    if (fcu_) {
      fcu_status = "stale message";
      if (isRecent(now, state_time_, kStateMaxAge)) {
        fcu_status = std::string("connected=") + (fcu_->connected ? "true" : "false") +
                     ", armed=" + (fcu_->armed ? "true" : "false");
      }
    }

    std::string ground_status = "no messages";
    if (extended_state_) {
      ground_status = "stale message";
      if (isRecent(now, landed_time_, kStateMaxAge)) {
        ground_status = "landed_state=" + std::to_string(extended_state_->landed_state);
      }
    }

    std::string odom_status = "no messages";
    if (odom_) {
      odom_status = "stale message";
      if (isRecent(now, odom_time_, kOdomMaxAge)) {
        odom_status = odom_issue_ ? odom_issue_ : "fresh, valid pose";
      }
    }

    return "mavros/state: " + fcu_status + " | mavros/extended_state: " + ground_status +
           " | mavros/local_position/odom: " + odom_status;
  }

  FlightState snapshot() {
    std::lock_guard<std::mutex> lock(mutex_);
    return snapshotLocked(ros::Time::now());
  }

  FlightState snapshotLocked(const ros::Time& now) const {
    FlightState state;
    if (fcu_ && fcu_->connected && isRecent(now, state_time_, kStateMaxAge)) {
      state.fcu = fcu_;
    }
    if (odom_ && !odom_issue_ && isRecent(now, odom_time_, kOdomMaxAge) &&
        (setpoint_.header.frame_id.empty() || odom_->header.frame_id == setpoint_.header.frame_id)) {
      state.odom = odom_;
    }
    if (!last_setpoint_.isZero() && isRecent(now, last_setpoint_, kMaxSetpointGap)) {
      state.stream_start = stream_start_;
    }
    state.on_ground = extended_state_ && isRecent(now, landed_time_, kStateMaxAge) &&
                      extended_state_->landed_state == mavros_msgs::ExtendedState::LANDED_STATE_ON_GROUND;
    state.control_lost = control_lost_;
    return state;
  }

  void publishSetpoint(const ros::TimerEvent&) {
    std::lock_guard<std::mutex> lock(mutex_);
    const ros::Time now = ros::Time::now();
    const FlightState state = snapshotLocked(now);
    if (!publishing_ || !state.fcu || !state.odom || state.control_lost ||
        (state.fcu->armed && !arm_requested_) || setpoints_.getNumSubscribers() == 0) {
      last_setpoint_ = ros::Time();
      return;
    }

    setpoint_.header.stamp = now;
    setpoints_.publish(setpoint_);
    if (state.stream_start.isZero()) {
      stream_start_ = now;
    }
    last_setpoint_ = now;
  }

  void setTarget(const geometry_msgs::Point& point) {
    std::lock_guard<std::mutex> lock(mutex_);
    setpoint_.pose.position = point;
  }

  static const mavros_msgs::State& requireConnected(const FlightState& state) {
    if (!state.fcu) {
      throw std::runtime_error("MAVROS disconnected or FCU state expired");
    }
    return *state.fcu;
  }

  static const mavros_msgs::State& requireOffboard(const FlightState& state) {
    const auto& fcu = requireConnected(state);
    if (state.control_lost || fcu.mode != "OFFBOARD") {
      throw std::runtime_error("FCU left OFFBOARD (current mode: " + fcu.mode + ")");
    }
    return fcu;
  }

  void requestMode(const std::string& mode) {
    mavros_msgs::SetMode request;
    request.request.custom_mode = mode;
    if (!mode_client_.call(request) || !request.response.mode_sent) {
      throw std::runtime_error("MAVROS did not send the " + mode + " request");
    }
  }

  void startOffboard() {
    waitFor([&] {
      const FlightState state = snapshot();
      if (!state.readyToArm()) {
        throw std::runtime_error("Preflight state or local odometry changed");
      }
      return !state.stream_start.isZero() && (ros::Time::now() - state.stream_start).toSec() >= 2.0;
    }, 5.0, "Could not stream setpoints continuously for 2 s");

    const auto offboardReady = [&] {
      const FlightState state = snapshot();
      if (!state.readyToArm()) {
        throw std::runtime_error("Mode change requires a disarmed vehicle on the ground and valid odometry");
      }
      return state.fcu->mode == "OFFBOARD";
    };
    if (!offboardReady()) {
      requestMode("OFFBOARD");
    }
    waitFor(offboardReady, 5.0, "PX4 did not confirm OFFBOARD");
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const FlightState state = snapshotLocked(ros::Time::now());
      requireOffboard(state);
      if (!state.readyToArm()) {
        throw std::runtime_error("Preflight state changed before arming");
      }
      arm_requested_ = true;
    }

    mavros_msgs::CommandBool request;
    request.request.value = true;
    if (!arm_client_.call(request) || !request.response.success) {
      throw std::runtime_error("PX4 arming failed or was not acknowledged");
    }
    waitFor([&] { return requireOffboard(snapshot()).armed; }, 5.0, "PX4 did not confirm arming");
  }

  void holdSetpoint(const char* name, const geometry_msgs::Point& point, double hold_seconds) {
    setTarget(point);
    ROS_INFO("%s setpoint (ENU m): %.2f %.2f %.2f | hold for %.2f s",
             name, point.x, point.y, point.z, hold_seconds);
    const ros::Time start = ros::Time::now();
    ros::Rate rate(kSetpointHz);
    while (ros::ok()) {
      const FlightState state = snapshot();
      if (!requireOffboard(state).armed) {
        throw std::runtime_error("FCU disarmed during flight");
      }
      if (!state.odom) {
        throw std::runtime_error("Local odometry unavailable or frame changed during flight");
      }
      if ((ros::Time::now() - start).toSec() >= hold_seconds) {
        return;
      }
      rate.sleep();
    }
    throw std::runtime_error(std::string("Interrupted while holding setpoint ") + name);
  }

  void land() {
    if (!requireOffboard(snapshot()).armed) {
      throw std::runtime_error("FCU disarmed before landing request");
    }
    land_requested_ = true;
    ROS_INFO("Requesting AUTO.LAND");
    requestMode("AUTO.LAND");
    waitFor([&] {
      const FlightState state = snapshot();
      const auto& fcu = requireConnected(state);
      if (fcu.mode != "OFFBOARD" && fcu.mode != "AUTO.LAND") {
        throw std::runtime_error("Mode changed during landing request: " + fcu.mode);
      }
      return fcu.mode == "AUTO.LAND";
    }, 5.0, "PX4 did not confirm AUTO.LAND");
    {
      std::lock_guard<std::mutex> lock(mutex_);
      publishing_ = false;
    }
    waitFor([&] {
      const FlightState state = snapshot();
      const auto& fcu = requireConnected(state);
      if (fcu.armed && fcu.mode != "AUTO.LAND") {
        throw std::runtime_error("FCU left AUTO.LAND while still armed");
      }
      return !fcu.armed && state.on_ground;
    }, 45.0, "Landing or auto-disarm was not confirmed");
  }

  ros::NodeHandle& node_;
  ros::Publisher setpoints_;
  ros::Subscriber state_sub_, extended_sub_, odom_sub_;
  ros::ServiceClient mode_client_, arm_client_;

  std::mutex mutex_;
  mavros_msgs::State::ConstPtr fcu_;
  mavros_msgs::ExtendedState::ConstPtr extended_state_;
  nav_msgs::Odometry::ConstPtr odom_;
  const char* odom_issue_ = nullptr;
  ros::Time state_time_, odom_time_, landed_time_, stream_start_, last_setpoint_;
  geometry_msgs::PoseStamped setpoint_;
  bool publishing_ = false;
  bool arm_requested_ = false;
  bool control_lost_ = false;
  bool land_requested_ = false;
};

}  // namespace

int main(int argc, char** argv) {
  ros::init(argc, argv, "agv_offboard_square");
  ros::NodeHandle node;
  SquareMission mission(node);
  ros::AsyncSpinner spinner(1);
  spinner.start();
  return mission.run();
}


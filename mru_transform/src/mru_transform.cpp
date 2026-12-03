#include "mru_transform/mru_transform.hpp"
#include "mru_transform/twist_rotation_utils.hpp"

#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <std_srvs/srv/trigger.hpp> // Include the Trigger service header

#include <tf2/LinearMath/Matrix3x3.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/LinearMath/Vector3.hpp>
#include <tf2/utils.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <algorithm>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <vector>

namespace mru_transform{

namespace
{

// Whether ListenerT has Rolling's NodeInterfaces constructor, told by the
// nested RequiredInterfaces type that only Rolling's tf2_ros declares.
template<class ListenerT, class = void>
struct TakesNodeInterfaces : std::false_type {};

template<class ListenerT>
struct TakesNodeInterfaces<ListenerT, std::void_t<typename ListenerT::RequiredInterfaces>>
  : std::true_type {};

// Builds a TransformListener that subscribes from `node` itself, on both
// Jazzy and Rolling (#51; rolker/unh_marine_autonomy#415 cause 14).
//
// Rolling's tf2_ros takes the node as NodeInterfaces, built from a node
// reference; Jazzy's takes a pointer-like node. Passing the shared_ptr does
// not compile on Rolling. Passing node.get() DOES compile there, and is
// wrong: the pointer converts to the bool spin_thread of the simplified
// constructor, so the listener creates a node of its own with its own spin
// thread instead of using this one. ListenerT is a template parameter so
// both branches below are dependent and the one not taken is never resolved.
//
// spin_thread is forwarded, not defaulted: tf2_ros defaults it to true, which
// adds a callback group and executor thread and marks the buffer as using a
// dedicated thread (changing canTransform/lookupTransform timeout behaviour).
// test_map_origin's TransformListenerSubscribesFromTheNodeItself checks both.
template<class ListenerT = tf2_ros::TransformListener>
std::shared_ptr<ListenerT> makeTransformListener(
  tf2::BufferCore & buffer, const rclcpp::Node::SharedPtr & node, bool spin_thread)
{
  if constexpr (TakesNodeInterfaces<ListenerT>::value) {
    return std::make_shared<ListenerT>(buffer, *node, spin_thread);
  } else {
    return std::make_shared<ListenerT>(buffer, node, spin_thread);
  }
}

}  // namespace

MRUTransform::MRUTransform(rclcpp::Node::SharedPtr node)
: sensors_(*node, true),
  node_(node)
{
  // Map origin and flat-plane bound, validated before the odometry publisher,
  // the transform broadcaster and this node's services are created, so a bad
  // configuration fails startup before the node does anything. (sensors_ is
  // constructed first and already created its subscriptions and publishers.)
  // The parameters are dynamically typed so a YAML integer (`latitude: 43`) is
  // accepted like a double; any other type is refused. The origin parameters
  // have no default, so "unset" cannot be confused with any value.
  {
    auto read_number = [this](const std::string & name, const rclcpp::ParameterValue & initial)
      -> std::optional<double> {
        rcl_interfaces::msg::ParameterDescriptor descriptor;
        descriptor.dynamic_typing = true;
        node_->declare_parameter(name, initial, descriptor);
        rclcpp::Parameter parameter;
        if (!node_->get_parameter(name, parameter)) {
          return std::nullopt;
        }
        switch (parameter.get_type()) {
          case rclcpp::ParameterType::PARAMETER_NOT_SET:
            return std::nullopt;
          case rclcpp::ParameterType::PARAMETER_INTEGER:
            return static_cast<double>(parameter.as_int());
          case rclcpp::ParameterType::PARAMETER_DOUBLE:
            return parameter.as_double();
          default:
            throw std::invalid_argument(
              name + " must be a number (integer or double), got type " +
              parameter.get_type_name());
        }
      };
    configured_origin_ = validateMapOrigin(
      read_number("map_origin_latitude", rclcpp::ParameterValue()),
      read_number("map_origin_longitude", rclcpp::ParameterValue()));

    max_height_error_ = validateMaxHeightError(
      read_number("map_maximum_height_error", rclcpp::ParameterValue(max_height_error_))
      .value_or(max_height_error_));

    // How long a velocity may wait for the pose nearest its stamp (#55).
    const double requested_wait =
      read_number("odom_max_wait", rclcpp::ParameterValue(0.3)).value_or(0.3);
    const double odom_max_wait = validateOdomMaxWait(requested_wait);
    if (odom_max_wait != requested_wait) {
      RCLCPP_WARN(node_->get_logger(),
        "odom_max_wait %g s is above the %.0f s limit; using %.0f s", requested_wait,
        kMaxOdomMaxWait, odom_max_wait);
    }
    // At most 60 s, so 2 x odom_max_wait_ (the history's age) cannot overflow.
    odom_max_wait_ = static_cast<odom_matching::Nanoseconds>(std::llround(odom_max_wait * 1e9));

    // These are read once. Refuse a runtime set rather than let it succeed
    // and do nothing.
    set_parameters_handle_ = node_->add_on_set_parameters_callback(
      [](const std::vector<rclcpp::Parameter> & parameters) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        for (const auto & parameter : parameters) {
          const auto & name = parameter.get_name();
          if (name == "map_origin_latitude" || name == "map_origin_longitude" ||
            name == "map_maximum_height_error" || name == "odom_max_wait")
          {
            result.successful = false;
            result.reason = name + " is read once at startup; restart the node to change it";
            break;
          }
        }
        return result;
      });
  }

  node_->declare_parameter("map_frame", map_frame_);
  node_->get_parameter("map_frame", map_frame_);

  node_->declare_parameter("base_frame", base_frame_);
  node_->get_parameter("base_frame", base_frame_);
  node_->declare_parameter("odom_frame", odom_frame_);
  node_->get_parameter("odom_frame", odom_frame_);

  node_->declare_parameter("odom_topic", odom_topic_);
  node_->get_parameter("odom_topic", odom_topic_);

  // A pose stream whose newest sample was received longer ago than this is
  // not waited for. NavigationSensors (sensors_, built first) declares it.
  sensor_timeout_ = rclcpp::Duration::from_seconds(
    node_->get_parameter("sensor_timeout").as_double()).nanoseconds();


  // A node reference builds on both distros (Rolling takes NodeInterfaces,
  // Jazzy's get_node_*_interface accept a reference), as in chart_datum_node.
  broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(*node_);

  odom_pub_ = node_->create_publisher<nav_msgs::msg::Odometry>(odom_topic_, 50);

  // listener used to determine sensor to baselink transforms
  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(node_->get_clock());
  tf_listener_ = makeTransformListener(*tf_buffer_, node_, false);


  // Initialize the reset map frame service
  reset_map_frame_service_ = node_->create_service<std_srvs::srv::Trigger>(
      "reset_map_frame",
      std::bind(&MRUTransform::resetMapFrameService, this, std::placeholders::_1, std::placeholders::_2));

  sensors_.registerPositionCallback(std::bind(&MRUTransform::updatePosition, this, std::placeholders::_1));
  sensors_.registerOrientationCallback(std::bind(&MRUTransform::updateOrientation, this, std::placeholders::_1));
  sensors_.registerVelocityCallback(std::bind(&MRUTransform::updateVelocity, this, std::placeholders::_1));
}

void MRUTransform::updatePosition(PositionSensor::ValueType position)
{
  if(std::isnan(position.position.altitude))
    position.position.altitude = 0.0;

  std::shared_ptr<MapFrame> map_frame;
  {
    std::lock_guard<std::mutex> lock(state_mu_);
    if(!mapFrame_)
    {
      geographic_msgs::msg::GeoPoint map_origin;
      if(configured_origin_)
      {
        map_origin = *configured_origin_;
        RCLCPP_INFO(node_->get_logger(),
          "Anchoring map frame '%s' at the configured origin lat %.8f lon %.8f (altitude 0)",
          map_frame_.c_str(), map_origin.latitude, map_origin.longitude);
      }
      else
      {
        map_origin = position.position;
        map_origin.altitude = 0.0;
        RCLCPP_INFO(node_->get_logger(),
          "Anchoring map frame '%s' at the first position fix lat %.8f lon %.8f (altitude 0)",
          map_frame_.c_str(), map_origin.latitude, map_origin.longitude);
      }
      mapFrame_ = std::shared_ptr<MapFrame>(new MapFrame(node_, map_origin, map_frame_, odom_frame_));
      map_origin_ = map_origin;
    }
    map_frame = mapFrame_;
  }
  auto transforms = map_frame->getTransforms(position.header.stamp);
  auto position_map = map_frame->toLocal(position.position);

  // The map is a flat tangent plane (#48): its height error grows as d^2/2R.
  // Warn, never refuse -- the fix is still the best position we have.
  if(shouldWarnFarFromOrigin(position_map.x, position_map.y,
                             FarFromOriginWarning::Clock::now()))
  {
    const double distance = std::hypot(position_map.x, position_map.y);
    RCLCPP_WARN(node_->get_logger(),
      "Position is %.0f m from the '%s' frame origin: estimated height error %.2f m exceeds "
      "map_maximum_height_error %.2f m. Set map_origin_latitude/map_origin_longitude near the "
      "work area; a restart or reset_map_frame shifts the map frame under its consumers, so "
      "only between missions.",
      distance, map_frame_.c_str(), flatPlaneHeightError(distance), max_height_error_);
  }

  // account for sensor offset from base_link
  tf2::Vector3 sensor_offset(0.0, 0.0, 0.0);

  if(position.header.frame_id != base_frame_ && position.header.frame_id != "")
  {
    // assuming static sensor to base_link transform, so any time is ok
    if(tf_buffer_->canTransform(base_frame_, position.header.frame_id, tf2::TimePointZero))
    {
      auto transform_stamped = tf_buffer_->lookupTransform(base_frame_, position.header.frame_id, tf2::TimePointZero);
      tf2::fromMsg(transform_stamped.transform.translation, sensor_offset);

      // to properly orient the sensor offset, we need to rotate it according to the base_link orientation relative to the map frame
      if(tf_buffer_->canTransform(map_frame_, base_frame_, tf2::TimePointZero))
      {
        auto base_link_in_map = tf_buffer_->lookupTransform(map_frame_, base_frame_, tf2::TimePointZero);
        tf2::Quaternion base_link_orientation;
        tf2::fromMsg(base_link_in_map.transform.rotation, base_link_orientation);

        sensor_offset = tf2::quatRotate(base_link_orientation, sensor_offset);
      }
    }
  }

  geometry_msgs::msg::TransformStamped map_to_north_up_base_link;
  map_to_north_up_base_link.header.stamp = position.header.stamp;
  map_to_north_up_base_link.header.frame_id = map_frame_;
  map_to_north_up_base_link.child_frame_id = base_frame_+"_north_up";
  map_to_north_up_base_link.transform.translation.x = position_map.x-sensor_offset.x();
  map_to_north_up_base_link.transform.translation.y = position_map.y-sensor_offset.y();
  map_to_north_up_base_link.transform.translation.z = position_map.z-sensor_offset.z();
  transforms.push_back(map_to_north_up_base_link);
  broadcaster_->sendTransform(transforms);

  // Add to the stamp-matched history (#55) and publish any velocity this
  // sample completes.
  {
    std::lock_guard<std::mutex> lock(state_mu_);
    position_history_.add(
      PositionSample{rclcpp::Time(position.header.stamp).nanoseconds(), position_map},
      nowNs(), 2 * odom_max_wait_, oldestPendingStamp());
  }
  publishReady();
}

void MRUTransform::updateOrientation(const OrientationSensor::ValueType &orientation)
{
  // Sanitize an all-zero (uninitialized) orientation quaternion to identity
  // once, up front, so the same value flows to both the TF broadcast and the
  // stored latest_orientation_ used in the published odom.  An all-zero quat
  // is invalid (not unit length) and would confuse downstream consumers of
  // odom.pose.pose.orientation.
  geometry_msgs::msg::Quaternion orientation_q = orientation.orientation;
  if (orientation_q.x == 0.0 && orientation_q.y == 0.0 &&
      orientation_q.z == 0.0 && orientation_q.w == 0.0) {
    orientation_q.w = 1.0;
  }

  tf2::Quaternion orientation_quat;
  tf2::fromMsg(orientation_q, orientation_quat);

  double roll,pitch,yaw;
  tf2::getEulerYPR(orientation_quat, yaw, pitch, roll);

  geometry_msgs::msg::TransformStamped north_up_base_link_to_level_base_link;
  north_up_base_link_to_level_base_link.header.stamp = orientation.header.stamp;
  north_up_base_link_to_level_base_link.header.frame_id = base_frame_+"_north_up";
  north_up_base_link_to_level_base_link.child_frame_id = base_frame_+"_level";
  tf2::Quaternion heading_quat;
  heading_quat.setRPY(0.0,0.0,yaw);
  north_up_base_link_to_level_base_link.transform.rotation = tf2::toMsg(heading_quat);

  std::vector<geometry_msgs::msg::TransformStamped> transforms;
  transforms.push_back(north_up_base_link_to_level_base_link);

  geometry_msgs::msg::TransformStamped north_up_base_link_to_base_link;
  north_up_base_link_to_base_link.header.stamp = orientation.header.stamp;
  north_up_base_link_to_base_link.header.frame_id = base_frame_+"_north_up";
  north_up_base_link_to_base_link.child_frame_id = base_frame_;
  north_up_base_link_to_base_link.transform.rotation = orientation_q;
  transforms.push_back(north_up_base_link_to_base_link);
  broadcaster_->sendTransform(transforms);

  // Compute angular velocity + covariance in base_frame_ locally, then
  // add the sample to the history under state_mu_.  Keeps this callback free of the
  // shared Odometry mutation the pre-refactor code had.
  //
  // REP-105: angular velocity must be expressed in child_frame_id (body).
  // IMU-sourced gyro is in orientation.header.frame_id (typically the IMU's
  // physical frame).  Rotate into body frame using the static sensor-to-base
  // transform.  No-op when frame_id already matches base_frame_.
  //
  // Failure-handling note: unlike updateVelocity (which drops the sample on
  // TF lookup failure), this function still needs to run to broadcast the
  // pose TFs above.  So on TF failure we publish zero angular velocity +
  // zero angular covariance.  That is the honest representation when we
  // cannot express the gyro in body frame: "no angular info available"
  // rather than "angular info in an unknown frame".  The WARN_THROTTLE
  // tells the operator to set up the missing static TF.
  geometry_msgs::msg::Vector3 angular_body;
  std::array<double, 9> angular_cov_body{};

  // Empty frame_id is a publisher bug (not a signal that the data is already
  // in base_frame_).  Treat it like a TF failure — align with updateVelocity
  // which drops samples with empty/unresolvable frame_id.  Publishes zero
  // angular rather than copying sensor-frame values through as body-frame.
  const bool same_frame = orientation.header.frame_id == base_frame_;
  const bool empty_frame = orientation.header.frame_id.empty();

  bool have_angular = false;
  if (empty_frame) {
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
      "orientation: empty header.frame_id; cannot express angular velocity "
      "in '%s' (publishing zero angular — fix the IMU publisher's frame_id)",
      base_frame_.c_str());
    // angular_body + angular_cov_body stay zero-initialized.
    have_angular = true;  // state still "received" — zeros are the honest answer.
  } else if (!same_frame) {
    try {
      auto tf = tf_buffer_->lookupTransform(
        base_frame_, orientation.header.frame_id, tf2::TimePointZero);
      tf2::Quaternion q;
      tf2::fromMsg(tf.transform.rotation, q);
      tf2::Matrix3x3 R(q);

      tf2::Vector3 w_in(orientation.angular_velocity.x,
                        orientation.angular_velocity.y,
                        orientation.angular_velocity.z);
      tf2::Vector3 w_out = R * w_in;
      angular_body.x = w_out.x();
      angular_body.y = w_out.y();
      angular_body.z = w_out.z();

      // Rotate angular-covariance sub-block.  (Only the 3x3 angular-diagonal
      // sub-block is rotated — see twist_rotation_utils.hpp for the helper's
      // scope.)  We use a 36-array scratch because the helper operates on
      // 6x6 twist covariance layouts; copy the rotated 3x3 back out.
      std::array<double, 36> cov_in_6x6{};
      std::array<double, 36> cov_out_6x6{};
      for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
          cov_in_6x6[(i + 3) * 6 + (j + 3)] =
            orientation.angular_velocity_covariance[i * 3 + j];
        }
      }
      rotate_covariance_block_3x3(cov_in_6x6, R, 3, cov_out_6x6);
      for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
          angular_cov_body[i * 3 + j] =
            cov_out_6x6[(i + 3) * 6 + (j + 3)];
        }
      }
      have_angular = true;
    } catch (const tf2::TransformException &e) {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
        "orientation: TF '%s' -> '%s' lookup failed: %s (publishing zero angular — set up a static TF to eliminate this warning)",
        orientation.header.frame_id.c_str(), base_frame_.c_str(), e.what());
      // angular_body + angular_cov_body stay zero-initialized.
      have_angular = true;  // state still "received" — zeros are the honest answer.
    }
  } else {
    // Same-frame path (frame_id explicitly == base_frame_) — copy directly.
    angular_body = orientation.angular_velocity;
    for (int i = 0; i < 9; ++i) {
      angular_cov_body[i] = orientation.angular_velocity_covariance[i];
    }
    have_angular = true;
  }

  (void)have_angular;  // every branch above leaves an honest angular value

  {
    std::lock_guard<std::mutex> lock(state_mu_);
    orientation_history_.add(
      OrientationSample{rclcpp::Time(orientation.header.stamp).nanoseconds(), orientation_q,
        angular_body, angular_cov_body},
      nowNs(), 2 * odom_max_wait_, oldestPendingStamp());
  }
  publishReady();
}

void MRUTransform::updateVelocity(const VelocitySensor::ValueType &velocity)
{
  // REP-105: odom.twist must be expressed in child_frame_id (body).  Incoming
  // velocity is in velocity.header.frame_id — typically a world frame (map,
  // posmv_frame, mru_frame).  Rotate linear velocity + covariance into body
  // before publishing.
  //
  // Prefer the transform sampled at velocity.header.stamp so the rotated
  // twist stays temporally consistent with the published odom stamp,
  // particularly when frame_id is a dynamic frame relative to base_frame_
  // (e.g., map — see nodes/nav_sat_fix_to_velocity.cpp, which publishes
  // velocity in map_frame_).  Both lookups are non-blocking: if the buffer
  // does not yet hold a transform at the message stamp we fall back to the
  // latest available (TimePointZero) rather than wait — a previous
  // timeout-based lookup deadlocked the velocity callback in the field when
  // the buffer fell behind.  If even TimePointZero fails (frame_id empty /
  // not in TF tree), we WARN_THROTTLE and drop the sample.
  geometry_msgs::msg::TransformStamped tf;
  try {
    tf = tf_buffer_->lookupTransform(
      base_frame_, velocity.header.frame_id,
      rclcpp::Time(velocity.header.stamp));
  } catch (const tf2::TransformException &stamped_lookup_error) {
    try {
      tf = tf_buffer_->lookupTransform(
        base_frame_, velocity.header.frame_id, tf2::TimePointZero);
      RCLCPP_DEBUG_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
        "velocity: TF '%s' -> '%s' lookup at stamp failed (%s); using latest available transform",
        velocity.header.frame_id.c_str(), base_frame_.c_str(),
        stamped_lookup_error.what());
    } catch (const tf2::TransformException &e) {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
        "velocity: TF '%s' -> '%s' lookup failed: %s (dropping sample)",
        velocity.header.frame_id.c_str(), base_frame_.c_str(), e.what());
      return;
    }
  }

  tf2::Quaternion q;
  tf2::fromMsg(tf.transform.rotation, q);
  tf2::Matrix3x3 R(q);

  // Rotate linear velocity into base_frame_.
  tf2::Vector3 v_in(velocity.twist.twist.linear.x,
                    velocity.twist.twist.linear.y,
                    velocity.twist.twist.linear.z);
  tf2::Vector3 v_out = R * v_in;
  geometry_msgs::msg::Vector3 linear_body;
  linear_body.x = v_out.x();
  linear_body.y = v_out.y();
  linear_body.z = v_out.z();

  // Build the twist half of the Odometry here; publishReady() adds the
  // position, orientation and angular velocity nearest this stamp (#55).
  nav_msgs::msg::Odometry odom;
  odom.header.frame_id = odom_frame_;
  odom.header.stamp = velocity.header.stamp;
  odom.child_frame_id = base_frame_;
  // Identity quaternion as the fallback pose orientation in case no
  // orientation sample has been received yet.  The default-constructed
  // quaternion is all-zero and invalid (non-unit); consumers that normalize
  // or rotate by this field can misbehave.  Overwritten in completeOdometry
  // when there is an orientation sample.
  odom.pose.pose.orientation.w = 1.0;
  odom.twist.twist.linear = linear_body;

  // Rotate linear-covariance sub-block (upper-left 3x3).  Cross-covariance
  // blocks between linear and angular are not touched — see the scope note
  // in twist_rotation_utils.hpp.
  rotate_covariance_block_3x3(velocity.twist.covariance, R, 0,
                              odom.twist.covariance);

  {
    std::lock_guard<std::mutex> lock(state_mu_);
    PendingOdometry pending{
      rclcpp::Time(velocity.header.stamp).nanoseconds(), nowNs(), std::move(odom)};
    auto it = std::upper_bound(pending_odometry_.begin(), pending_odometry_.end(), pending.stamp,
      [](odom_matching::Nanoseconds stamp, const PendingOdometry & p) {return stamp < p.stamp;});
    pending_odometry_.insert(it, std::move(pending));
  }
  publishReady();
}

std::optional<odom_matching::Nanoseconds> MRUTransform::oldestPendingStamp() const
{
  if (pending_odometry_.empty()) {
    return std::nullopt;
  }
  return pending_odometry_.front().stamp;  // sorted by stamp
}

odom_matching::Nanoseconds MRUTransform::nowNs() const
{
  return node_->get_clock()->now().nanoseconds();
}

double MRUTransform::validateOdomMaxWait(double seconds)
{
  // At least 1 ns once rounded, or every velocity would be forced out at once.
  if (!std::isfinite(seconds) || seconds * 1e9 < 0.5) {
    throw std::invalid_argument(
      "odom_max_wait must be finite and at least 1 ns, got " + std::to_string(seconds));
  }
  return std::min(seconds, kMaxOdomMaxWait);
}

void MRUTransform::completeOdometry(PendingOdometry & pending) const
{
  auto & odom = pending.odom;
  if (const auto * p = odom_matching::nearest(position_history_.samples, pending.stamp)) {
    odom.pose.pose.position = p->position_map;
  }
  if (const auto * o = odom_matching::nearest(orientation_history_.samples, pending.stamp)) {
    odom.pose.pose.orientation = o->orientation;
    odom.twist.twist.angular = o->angular_body;
    for (int i = 0; i < 3; ++i) {
      for (int j = 0; j < 3; ++j) {
        odom.twist.covariance[(i + 3) * 6 + (j + 3)] = o->angular_cov_body[i * 3 + j];
      }
    }
  }
}

void MRUTransform::publishReady()
{
  using odom_matching::Nanoseconds;
  using odom_matching::throttleDue;
  constexpr Nanoseconds kLogInterval = 5000000000;  // 5 s

  // Held for the whole run: batches from two callbacks cannot interleave.
  std::lock_guard<std::mutex> publish_lock(publish_mu_);
  std::vector<nav_msgs::msg::Odometry> batch;
  {
    std::lock_guard<std::mutex> lock(state_mu_);
    const Nanoseconds now = nowNs();
    // Under use_sim_time the node clock reads 0 until the first /clock: no
    // wait can expire and nothing can go stale, so do not wait at all.
    const bool clock_unset = now == 0;

    // Everything up to the last expired velocity goes out now, in stamp
    // order, as do the oldest past the queue bound.
    std::size_t force = pending_odometry_.size() > kMaxPendingOdometry ?
      pending_odometry_.size() - kMaxPendingOdometry : 0;
    for (std::size_t i = 0; i < pending_odometry_.size(); ++i) {
      // A receipt in the future (the clock stepped back) counts as expired.
      const Nanoseconds age = now - pending_odometry_[i].receipt;
      if (age < 0 || age > odom_max_wait_) {
        force = std::max(force, i + 1);
      }
    }

    std::size_t done = 0;
    for (; done < pending_odometry_.size(); ++done) {
      auto & pending = pending_odometry_[done];
      const Nanoseconds stamp = pending.stamp;

      // A velocity older than one already out is not held: the nearest
      // samples we have, at once, after the newer one. A defence only:
      // NavigationSensors (selectNavigationSource) passes on a sample only
      // when its stamp is newer than the last one it passed, also across a
      // failover (a source whose clock lags delivers nothing until it
      // catches up), so through the node's own subscriptions this does not
      // happen. It can when update* is called directly.
      const bool late = last_published_stamp_ && stamp < *last_published_stamp_;

      struct StreamState {bool ready; bool slow; bool stale; bool warming; bool has_after;};
      auto assess = [&](const auto & history) {
          StreamState st{};
          st.has_after = odom_matching::hasAtOrAfter(history.samples, stamp);
          st.slow = history.slow(odom_max_wait_);
          st.stale = history.stale(now, sensor_timeout_);
          st.warming = history.warmingUp();
          st.ready = clock_unset || late || !history.delivered() || st.slow || st.stale || st.has_after;
          return st;
        };
      const StreamState streams[2] = {assess(position_history_), assess(orientation_history_)};
      const char * names[2] = {"position", "orientation"};
      const bool ready = streams[0].ready && streams[1].ready;
      if (!ready && done >= force) {
        break;  // waits; keep stamp order behind it
      }

      for (int k = 0; k < 2; ++k) {
        const auto & st = streams[k];
        const auto & last_receipt = k == 0 ?
          position_history_.last_receipt : orientation_history_.last_receipt;
        const auto * nearest_stamp = [&]() -> const Nanoseconds * {
            if (k == 0) {
              const auto * p = odom_matching::nearest(position_history_.samples, stamp);
              return p ? &p->stamp : nullptr;
            }
            const auto * o = odom_matching::nearest(orientation_history_.samples, stamp);
            return o ? &o->stamp : nullptr;
          }();
        if (!nearest_stamp || st.has_after || late || clock_unset) {
          continue;
        }
        const double offset = static_cast<double>(*nearest_stamp - stamp) * 1e-9;
        if (st.stale) {
          if (throttleDue(stale_warned_[k], now, kLogInterval)) {
            RCLCPP_WARN(node_->get_logger(),
              "odom: %s stream is stale (newest sample received %.2f s ago, sensor_timeout %.2f s); "
              "not waiting for it, publishing with its newest sample (%.3f s from the stamp)",
              names[k], static_cast<double>(now - *last_receipt) * 1e-9,
              static_cast<double>(sensor_timeout_) * 1e-9, offset);
          }
        } else if (st.slow) {
          if (throttleDue(slow_logged_[k], now, kLogInterval)) {
            RCLCPP_DEBUG(node_->get_logger(),
              "odom: %s stream is slower than odom_max_wait %.2f s; not waiting for it "
              "(nearest sample %.3f s from the stamp)",
              names[k], static_cast<double>(odom_max_wait_) * 1e-9, offset);
          }
        } else if (!st.ready) {
          // Forced out by the wait or the queue bound. While the stream's
          // period is still being learned (its first samples) this is
          // expected for a slow stream, so DEBUG; after that, WARN.
          // Separate throttles, so a startup DEBUG cannot delay a real WARN.
          if (st.warming) {
            if (throttleDue(warmup_logged_[k], now, kLogInterval)) {
              RCLCPP_DEBUG(node_->get_logger(),
                "odom: no %s sample at or after the velocity stamp within odom_max_wait %.2f s "
                "while its rate is still being learned; nearest sample %.3f s from the stamp",
                names[k], static_cast<double>(odom_max_wait_) * 1e-9, offset);
            }
          } else if (throttleDue(forced_warned_[k], now, kLogInterval)) {
            RCLCPP_WARN(node_->get_logger(),
              "odom: no %s sample at or after the velocity stamp within odom_max_wait %.2f s "
              "(or %zu velocities waiting); publishing with the nearest, %.3f s from the stamp",
              names[k], static_cast<double>(odom_max_wait_) * 1e-9, kMaxPendingOdometry, offset);
          }
        }
      }
      if (late && throttleDue(late_logged_, now, kLogInterval)) {
        RCLCPP_DEBUG(node_->get_logger(),
          "odom: velocity stamp %.3f s older than one already published; publishing it at once",
          static_cast<double>(*last_published_stamp_ - stamp) * 1e-9);
      }

      completeOdometry(pending);
      batch.push_back(std::move(pending.odom));
      if (!last_published_stamp_ || stamp > *last_published_stamp_) {
        last_published_stamp_ = stamp;
      }
    }
    pending_odometry_.erase(pending_odometry_.begin(),
      pending_odometry_.begin() + static_cast<std::ptrdiff_t>(done));
  }

  // Outside state_mu_, still under publish_mu_.
  for (const auto & odom : batch) {
    odom_pub_->publish(odom);
  }
}

void MRUTransform::resetMapFrameService(const std_srvs::srv::Trigger::Request::SharedPtr request,
                                        std_srvs::srv::Trigger::Response::SharedPtr response)
{
  std::lock_guard<std::mutex> lock(state_mu_);
  response->success = true;
  if(!mapFrame_)
  {
    // Nothing has anchored the map yet, so there is nothing to re-anchor and a
    // configured origin has not been consumed: keep it.
    if(configured_origin_)
    {
      response->message = "Map frame is not anchored yet; nothing was reset. The configured map "
        "origin (map_origin_latitude/map_origin_longitude) is kept and the first position fix "
        "will use it.";
    }
    else
    {
      response->message = "Map frame is not anchored yet; nothing was reset. It will be anchored "
        "at the first position fix.";
    }
    return;
  }
  const bool had_configured_origin = configured_origin_.has_value();
  mapFrame_.reset();
  map_origin_.reset();
  configured_origin_.reset();
  response->message = "Map frame has been reset; it will be re-anchored at the next position fix.";
  if(had_configured_origin)
  {
    response->message += " The configured map origin (map_origin_latitude/map_origin_longitude) "
      "no longer applies until the node restarts.";
  }
}

bool MRUTransform::shouldWarnFarFromOrigin(
  double x, double y, FarFromOriginWarning::Clock::time_point now)
{
  const bool exceeded = exceedsFlatPlaneBound(x, y, max_height_error_);
  std::lock_guard<std::mutex> lock(state_mu_);
  return far_warning_.shouldWarn(exceeded, now);
}

std::optional<geographic_msgs::msg::GeoPoint> MRUTransform::mapOrigin() const
{
  std::lock_guard<std::mutex> lock(state_mu_);
  return map_origin_;
}

} // namespace mru_transform

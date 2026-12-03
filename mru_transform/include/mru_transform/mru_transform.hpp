#ifndef MRU_TRANSFORM_MRU_TRANSFORM_H
#define MRU_TRANSFORM_MRU_TRANSFORM_H

#include <array>
#include <deque>
#include <mutex>
#include <optional>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/quaternion.hpp"
#include "geometry_msgs/msg/vector3.hpp"
#include "std_msgs/msg/string.hpp"
#include "mru_transform/navigation_sensors.hpp"
#include "mru_transform/map_frame.hpp"
#include "mru_transform/map_origin.hpp"
#include "mru_transform/odom_matching.hpp"
#include "geographic_msgs/msg/geo_point.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/transform_listener.h"
#include "std_srvs/srv/trigger.hpp" // Include the Trigger service header

namespace mru_transform
{

class MRUTransform
{
public:
  MRUTransform(rclcpp::Node::SharedPtr node_ptr);
  void updatePosition(PositionSensor::ValueType position);
  void updateOrientation(const OrientationSensor::ValueType &orientation);
  void updateVelocity(const VelocitySensor::ValueType &velocity);

  /// The active map anchor (WGS84, altitude 0), or nullopt until a position
  /// fix has anchored the map. Primarily a test seam.
  std::optional<geographic_msgs::msg::GeoPoint> mapOrigin() const;

  /// The effective map_maximum_height_error (m). Test seam.
  double maxHeightError() const {return max_height_error_;}

  /// Whether the far-from-origin WARN is due for a fix at (x, y) in the map
  /// frame at time `now`: the flat-plane bound is exceeded and the last WARN
  /// was at least FarFromOriginWarning::kInterval ago. Records the WARN when
  /// it returns true. updatePosition calls this; it is public so tests can
  /// drive the decision with injected times.
  bool shouldWarnFarFromOrigin(double x, double y, FarFromOriginWarning::Clock::time_point now);

  /// Largest odom_max_wait (s); a larger value is clamped to it.
  static constexpr double kMaxOdomMaxWait = 60.0;

  /// Validate odom_max_wait (seconds): finite and at least 1 ns, else
  /// invalid_argument; above kMaxOdomMaxWait it is clamped to it.
  static double validateOdomMaxWait(double seconds);

private:
  void resetMapFrameService(const std_srvs::srv::Trigger::Request::SharedPtr request,
                            std_srvs::srv::Trigger::Response::SharedPtr response);

  NavigationSensors sensors_;

  std::string base_frame_ = "base_link";
  std::string map_frame_ = "map";
  std::string odom_frame_ = "odom";
  std::string odom_topic_ = "odom";

  // Anchor state, guarded by state_mu_. configured_origin_ is the origin from
  // the map_origin_latitude/longitude parameters; it is kept until
  // reset_map_frame drops it (anchoring a fix does not consume it), so it only
  // applies while mapFrame_ is unset. map_origin_ is the anchor mapFrame_ was
  // built at.
  //
  // Threading: this class assumes a single-threaded executor. The node runs
  // under rclcpp::spin in nodes/mru_transform_node.cpp, which serializes all
  // callbacks, so reset_map_frame cannot interleave with a position update
  // (updatePosition takes a copy of mapFrame_ under state_mu_ and then uses it
  // unlocked). Under a multithreaded executor a reset and a position update
  // would have to become one transaction.
  std::shared_ptr<MapFrame> mapFrame_;
  std::optional<geographic_msgs::msg::GeoPoint> configured_origin_;
  std::optional<geographic_msgs::msg::GeoPoint> map_origin_;
  double max_height_error_{0.5};
  FarFromOriginWarning far_warning_;  // guarded by state_mu_
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr set_parameters_handle_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> broadcaster_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;

  // /odom stamp matching (#55). Each pose callback adds its sample to a
  // stamp-sorted history; each velocity becomes a pending, partly built
  // Odometry. publishReady() completes a pending velocity with the position
  // and orientation samples nearest its stamp once each stream either has a
  // sample at or after that stamp, or cannot answer in time (never delivered,
  // slow, stale), or the velocity has waited odom_max_wait_. Nothing is
  // dropped: one /odom per accepted velocity. See README "Odometry".
  //
  // Lock order: publish_mu_ before state_mu_, never the other way.
  // publish_mu_ is held for the whole of publishReady() so two callbacks under
  // a MultiThreadedExecutor cannot interleave their batches; the batch is
  // built under state_mu_ and published after releasing it.
  struct PositionSample
  {
    odom_matching::Nanoseconds stamp;
    geometry_msgs::msg::Point position_map;
  };
  struct OrientationSample
  {
    odom_matching::Nanoseconds stamp;
    geometry_msgs::msg::Quaternion orientation;
    geometry_msgs::msg::Vector3 angular_body;
    std::array<double, 9> angular_cov_body{};  // row-major 3x3
  };
  struct PendingOdometry
  {
    odom_matching::Nanoseconds stamp;
    odom_matching::Nanoseconds receipt;  // node clock
    nav_msgs::msg::Odometry odom;        // twist filled, pose not yet
  };

  /// Maximum velocities held at once; past it the oldest goes out at once.
  static constexpr std::size_t kMaxPendingOdometry = 32;

  void publishReady();
  /// Fill odom's pose and angular twist from the samples nearest its stamp.
  void completeOdometry(PendingOdometry & pending) const;  // state_mu_ held
  odom_matching::Nanoseconds nowNs() const;
  /// Stamp of the oldest waiting velocity, if any (state_mu_ held).
  std::optional<odom_matching::Nanoseconds> oldestPendingStamp() const;

  mutable std::mutex state_mu_;
  std::mutex publish_mu_;
  odom_matching::StreamHistory<PositionSample> position_history_;
  odom_matching::StreamHistory<OrientationSample> orientation_history_;
  std::deque<PendingOdometry> pending_odometry_;  // sorted by stamp
  std::optional<odom_matching::Nanoseconds> last_published_stamp_;
  odom_matching::Nanoseconds odom_max_wait_{300000000};   // odom_max_wait (s)
  odom_matching::Nanoseconds sensor_timeout_{1000000000};  // sensor_timeout (s)
  // Per-instance log throttles (node clock), index 0 position, 1 orientation.
  std::array<std::optional<odom_matching::Nanoseconds>, 2> stale_warned_;
  std::array<std::optional<odom_matching::Nanoseconds>, 2> forced_warned_;
  std::array<std::optional<odom_matching::Nanoseconds>, 2> warmup_logged_;
  std::array<std::optional<odom_matching::Nanoseconds>, 2> slow_logged_;
  std::optional<odom_matching::Nanoseconds> late_logged_;

  rclcpp::Node::SharedPtr node_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_map_frame_service_;

  std::shared_ptr<tf2_ros::TransformListener> tf_listener_{nullptr};
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
};

} // namespace mru_transform

#endif

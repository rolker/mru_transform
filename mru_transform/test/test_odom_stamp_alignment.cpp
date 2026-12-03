// mru_transform#55: /odom must carry the pose nearest its (velocity) stamp,
// not whatever pose arrived last. One /odom per velocity, none dropped; a
// velocity is held (up to odom_max_wait of node clock) only for a pose stream
// that can still answer, and never for one that is missing, slow or stale.
//
// The node runs on sim time whose value the test sets directly
// (rcl_set_ros_time_override, the call rclcpp's TimeSource makes for /clock),
// so receipt times and waits are exact and nothing sleeps. The node uses
// intra-process communication, so a published /odom is already in the test
// subscription's buffer when publish() returns: after each call the test
// drains it and tags every message with the sim time at which it went out.

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <unistd.h>

#include <gtest/gtest.h>
#include <rcl/time.h>
#include <rclcpp/rclcpp.hpp>
#include <rcutils/logging.h>
#include <nav_msgs/msg/odometry.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/utils.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "mru_transform/mru_transform.hpp"

using namespace std::chrono_literals;

namespace
{
constexpr double kOriginLat = 43.0;
constexpr double kOriginLon = -70.0;
constexpr double kLatStep = 1e-4;      // degrees of latitude per position index
constexpr double kMetresPerStep = 11.1;  // about 1e-4 degree of latitude at 43 N
constexpr double kMaxWait = 0.3;       // odom_max_wait default

std::mutex g_log_mu;
std::vector<std::string> g_warnings;
rcutils_logging_output_handler_t g_previous_handler = nullptr;

void capture_handler(
  const rcutils_log_location_t * location, int severity, const char * name,
  rcutils_time_point_value_t timestamp, const char * format, va_list * args)
{
  if (severity >= RCUTILS_LOG_SEVERITY_WARN) {
    va_list copy;
    va_copy(copy, *args);
    char buffer[1024];
    vsnprintf(buffer, sizeof(buffer), format, copy);
    va_end(copy);
    std::lock_guard<std::mutex> lock(g_log_mu);
    g_warnings.push_back(buffer);
  }
  if (g_previous_handler) {
    g_previous_handler(location, severity, name, timestamp, format, args);
  }
}

size_t warnings_containing(const std::string & text)
{
  std::lock_guard<std::mutex> lock(g_log_mu);
  return static_cast<size_t>(std::count_if(g_warnings.begin(), g_warnings.end(),
    [&](const std::string & w) {return w.find(text) != std::string::npos;}));
}

size_t odom_warnings()
{
  return warnings_containing("odom:");
}

// One received /odom, decoded back to the indices of the samples it carries.
// -1 means the default (no sample of that stream used).
struct Seen
{
  double stamp;
  int pos;
  int ori;
  double clock;  // sim time at which it was published
};

// Nearest by stamp, ties to the earlier; `stamps` are (stamp, index).
int nearest(const std::vector<std::pair<double, int>> & stamps, double t)
{
  int best = -1;
  double best_d = std::numeric_limits<double>::infinity();
  double best_s = 0.0;
  for (const auto & [s, k] : stamps) {
    const double d = std::abs(s - t);
    if (d < best_d - 1e-9 || (std::abs(d - best_d) <= 1e-9 && s < best_s)) {
      best = k;
      best_d = d;
      best_s = s;
    }
  }
  return best;
}
}  // namespace

class OdomStampTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    g_previous_handler = rcutils_logging_get_output_handler();
    rcutils_logging_set_output_handler(capture_handler);
    std::lock_guard<std::mutex> lock(g_log_mu);
    g_warnings.clear();
  }

  void TearDown() override
  {
    executor_.reset();
    mru_.reset();
    sub_.reset();
    node_.reset();
    rcutils_logging_set_output_handler(g_previous_handler);
    rclcpp::shutdown();
  }

  void make(std::vector<rclcpp::Parameter> overrides = {})
  {
    const auto * info = ::testing::UnitTest::GetInstance()->current_test_info();
    overrides.emplace_back("use_sim_time", true);
    overrides.emplace_back("map_origin_latitude", kOriginLat);
    overrides.emplace_back("map_origin_longitude", kOriginLon);
    rclcpp::NodeOptions options;
    options.parameter_overrides(overrides);
    options.use_intra_process_comms(true);
    node_ = std::make_shared<rclcpp::Node>(
      "mru_transform",
      std::string("odom_stamp_test_") + info->name() + "_" + std::to_string(getpid()),
      options);
    at(1.0);
    mru_ = std::make_unique<mru_transform::MRUTransform>(node_);
    sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
      "odom", rclcpp::QoS(1000),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {on_odom(*msg);});
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(node_);
  }

  // Sets the node's sim time to t seconds.
  void at(double t)
  {
    now_ = t;
    auto clock = node_->get_clock();
    std::lock_guard<std::mutex> lock(clock->get_clock_mutex());
    ASSERT_EQ(RCL_RET_OK, rcl_set_ros_time_override(
      clock->get_clock_handle(), static_cast<rcl_time_point_value_t>(std::llround(t * 1e9))));
  }

  static builtin_interfaces::msg::Time stamp(double t)
  {
    return rclcpp::Time(static_cast<int64_t>(std::llround(t * 1e9)), RCL_ROS_TIME);
  }

  void P(double t, int k)
  {
    geographic_msgs::msg::GeoPointStamped p;
    p.header.stamp = stamp(t);
    p.header.frame_id = "base_link";
    p.position.latitude = kOriginLat + k * kLatStep;
    p.position.longitude = kOriginLon;
    p.position.altitude = 0.0;
    mru_->updatePosition(p);
    drain();
  }

  void O(double t, int k)
  {
    sensor_msgs::msg::Imu o;
    o.header.stamp = stamp(t);
    o.header.frame_id = "base_link";
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, k * yaw_step_);
    o.orientation = tf2::toMsg(q);
    mru_->updateOrientation(o);
    drain();
  }

  void V(double t)
  {
    geometry_msgs::msg::TwistWithCovarianceStamped v;
    v.header.stamp = stamp(t);
    v.header.frame_id = "base_link";
    v.twist.twist.linear.x = 1.0;
    mru_->updateVelocity(v);
    drain();
  }

  void drain()
  {
    size_t idle = 0;
    while (idle < 3) {
      const size_t before = seen_.size();
      executor_->spin_some(10ms);
      idle = seen_.size() == before ? idle + 1 : 0;
    }
  }

  void on_odom(const nav_msgs::msg::Odometry & msg)
  {
    Seen s;
    s.stamp = rclcpp::Time(msg.header.stamp).seconds();
    const auto & p = msg.pose.pose.position;
    s.pos = (p.x == 0.0 && p.y == 0.0 && p.z == 0.0) ?
      -1 : static_cast<int>(std::lround(std::hypot(p.x, p.y) / kMetresPerStep));
    const auto & q = msg.pose.pose.orientation;
    s.ori = (q.x == 0.0 && q.y == 0.0 && q.z == 0.0 && q.w == 1.0) ?
      -1 : static_cast<int>(std::lround(tf2::getYaw(q) / yaw_step_));
    s.clock = now_;
    seen_.push_back(s);
  }

  void expect_stamp_order()
  {
    for (size_t i = 1; i < seen_.size(); ++i) {
      EXPECT_LE(seen_[i - 1].stamp, seen_[i].stamp) << "out of order at " << i;
    }
  }

  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<mru_transform::MRUTransform> mru_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::vector<Seen> seen_;
  double now_{0.0};
  double yaw_step_{0.05};
};

// The defect: whichever of the three callbacks runs first, /odom at stamp s
// carries the pose stamped s. Cycle 0 primes the pose streams (no velocity).
TEST_F(OdomStampTest, AllSixArrivalOrdersCarryThePoseOfTheirStamp)
{
  std::array<char, 3> order{'P', 'O', 'V'};
  std::sort(order.begin(), order.end());
  do {
    const std::string name(order.begin(), order.end());
    SCOPED_TRACE(name);
    make();
    seen_.clear();
    const int cycles = 6;
    for (int k = 0; k <= cycles; ++k) {
      const double s = 100.0 + 0.2 * k;
      at(s + 0.01);
      for (char c : order) {
        if (c == 'P') {P(s, k);}
        if (c == 'O') {O(s, k);}
        if (c == 'V' && k > 0) {V(s);}
      }
    }
    ASSERT_EQ(seen_.size(), static_cast<size_t>(cycles));
    for (int k = 1; k <= cycles; ++k) {
      const auto & m = seen_[k - 1];
      EXPECT_NEAR(m.stamp, 100.0 + 0.2 * k, 1e-6);
      EXPECT_EQ(m.pos, k) << "cycle " << k;
      EXPECT_EQ(m.ori, k) << "cycle " << k;
      EXPECT_NEAR(m.clock, 100.0 + 0.2 * k + 0.01, 1e-9) << "held past its own cycle";
    }
    EXPECT_EQ(odom_warnings(), 0u);
    executor_.reset();
    mru_.reset();
    sub_.reset();
    node_.reset();
  } while (std::next_permutation(order.begin(), order.end()));
}

// Position at twice the velocity rate, orientation at the velocity rate;
// velocity is processed before the pose of its own stamp.
TEST_F(OdomStampTest, DifferentRatesUseTheNearestSampleOfEachStream)
{
  make();
  at(100.01);
  P(100.0, 0);
  O(100.0, 0);
  for (int k = 1; k <= 8; ++k) {
    const double s = 100.0 + 0.2 * k;
    at(s - 0.1 + 0.01);
    P(s - 0.1, 2 * k - 1);
    at(s + 0.01);
    V(s);
    P(s, 2 * k);
    O(s, k);
  }
  ASSERT_EQ(seen_.size(), 8u);
  for (int k = 1; k <= 8; ++k) {
    EXPECT_EQ(seen_[k - 1].pos, 2 * k);
    EXPECT_EQ(seen_[k - 1].ori, k);
  }
  EXPECT_EQ(odom_warnings(), 0u);
}

// bizzyboat on the FCU: 10 Hz attitude, out of phase with position and
// velocity by about half a period, with jitter. The held message goes out
// within one orientation period of clock time, with the nearest attitude.
TEST_F(OdomStampTest, OutOfPhaseOrientationIsMatchedNearestWithinOnePeriod)
{
  make();
  struct Event {double clock; char kind; double stamp; int k;};
  std::vector<Event> events;
  std::vector<std::pair<double, int>> ori_stamps;
  const double jitter[] = {0.008, -0.006, 0.003, -0.009, 0.0, 0.005};
  for (int k = 0; k <= 30; ++k) {
    const double s = 100.0 + 0.1 * k;
    events.push_back({s + 0.004, 'P', s, k});
    if (k > 0) {events.push_back({s + 0.003, 'V', s, k});}
    const double os = s + 0.05 + jitter[k % 6];
    // Index k + 1: index 0 would be yaw 0, the identity default.
    events.push_back({os + 0.004, 'O', os, k + 1});
    ori_stamps.emplace_back(os, k + 1);
  }
  std::stable_sort(events.begin(), events.end(),
    [](const Event & a, const Event & b) {return a.clock < b.clock;});
  for (const auto & e : events) {
    at(e.clock);
    if (e.kind == 'P') {P(e.stamp, e.k);}
    if (e.kind == 'O') {O(e.stamp, e.k);}
    if (e.kind == 'V') {V(e.stamp);}
  }
  // The last velocity may still wait for an attitude after it; all others out.
  ASSERT_GE(seen_.size(), 29u);
  for (size_t i = 0; i < seen_.size(); ++i) {
    const auto & m = seen_[i];
    const int k = static_cast<int>(std::lround((m.stamp - 100.0) / 0.1));
    EXPECT_EQ(m.pos, k);
    EXPECT_EQ(m.ori, nearest(ori_stamps, m.stamp)) << "velocity " << k;
    EXPECT_LE(m.clock - (m.stamp + 0.003), 0.1 + 0.02) << "velocity " << k;
  }
  expect_stamp_order();
  EXPECT_EQ(odom_warnings(), 0u);
}

// The pose streams' clock runs ahead of or behind the velocity's. One /odom
// per velocity either way, in order, and none is held much past odom_max_wait
// (it is released by the first callback after the wait; here they come every
// 0.2 s).
TEST_F(OdomStampTest, ClockOffsetKeepsTheRateAndBoundsTheHold)
{
  for (double offset : {0.1, -0.1, 0.5, -0.5}) {
    SCOPED_TRACE("pose stamp offset " + std::to_string(offset));
    make();
    seen_.clear();
    std::vector<std::pair<double, int>> pos_stamps;
    const int cycles = 15;
    for (int k = 0; k <= cycles; ++k) {
      const double t = 100.0 + 0.2 * k;
      at(t + 0.01);
      if (k > 0) {V(t);}
      P(t + offset, k);
      O(t + offset, k);
      pos_stamps.emplace_back(t + offset, k);
    }
    // Velocities still waiting for a pose that has not come yet are released
    // by a later callback; push the clock past the wait and give one.
    at(100.0 + 0.2 * cycles + 1.0);
    P(100.0 + 0.2 * cycles + offset, cycles);
    ASSERT_EQ(seen_.size(), static_cast<size_t>(cycles));
    expect_stamp_order();
    for (const auto & m : seen_) {
      if (m.clock < 100.0 + 0.2 * cycles + 0.5) {
        EXPECT_LE(m.clock - (m.stamp + 0.01), kMaxWait + 0.2 + 1e-6) << m.stamp;
      }
      if (std::abs(offset) < kMaxWait) {
        EXPECT_EQ(m.pos, nearest(pos_stamps, m.stamp)) << m.stamp;
      }
    }
    executor_.reset();
    mru_.reset();
    sub_.reset();
    node_.reset();
  }
}

// A 1 Hz heading (NMEA on molab or lr30): once its period is seen, no velocity
// waits for it, and it is never a WARN, not even while the period is learned.
TEST_F(OdomStampTest, SlowOrientationIsNotWaitedForAndNeverWarns)
{
  make();
  size_t expected = 0;
  for (int k = 0; k <= 40; ++k) {
    const double t = 100.0 + 0.2 * k;
    at(t + 0.01);
    if (k % 5 == 0) {O(t, k / 5);}
    P(t, k);
    if (k > 0) {
      const size_t before = seen_.size();
      V(t);
      ++expected;
      if (k > 10) {  // three heading samples, two gaps, seen by now
        EXPECT_EQ(seen_.size(), before + 1) << "velocity " << k << " was held";
        EXPECT_EQ(seen_.back().ori, k / 5);
      }
    }
  }
  EXPECT_GE(seen_.size(), expected - 1);
  EXPECT_EQ(odom_warnings(), 0u);
}

// A stream that has never delivered is not waited for: today's defaults.
TEST_F(OdomStampTest, NeverDeliveredOrientationPublishesAtOnceWithIdentity)
{
  make();
  for (int k = 1; k <= 5; ++k) {
    const double t = 100.0 + 0.2 * k;
    at(t + 0.01);
    P(t, k);
    const size_t before = seen_.size();
    V(t);
    ASSERT_EQ(seen_.size(), before + 1);
    EXPECT_EQ(seen_.back().pos, k);
    EXPECT_EQ(seen_.back().ori, -1);
  }
}

// A stream that stops: until sensor_timeout its velocities wait (up to the
// wait); after it the stream counts as absent and nothing waits, with a WARN.
TEST_F(OdomStampTest, StoppedStreamHoldsUntilSensorTimeoutThenGoesStale)
{
  make();
  for (int k = 0; k <= 5; ++k) {
    const double t = 100.0 + 0.2 * k;
    at(t + 0.01);
    P(t, k);
    O(t, k);
    if (k > 0) {V(t);}
  }
  ASSERT_EQ(seen_.size(), 5u);
  // Orientation stops after k = 5 (received at 101.01).
  for (int k = 6; k <= 20; ++k) {
    const double t = 100.0 + 0.2 * k;
    at(t + 0.01);
    P(t, k);
    const size_t before = seen_.size();
    V(t);
    if (t + 0.01 > 101.01 + 1.0) {
      EXPECT_EQ(seen_.size(), before + 1) << "velocity " << k << " held for a stale stream";
      EXPECT_EQ(seen_.back().ori, 5);
    }
  }
  ASSERT_EQ(seen_.size(), 20u);
  expect_stamp_order();
  for (const auto & m : seen_) {
    EXPECT_LE(m.clock - (m.stamp + 0.01), kMaxWait + 0.2 + 1e-6) << m.stamp;
  }
  EXPECT_GE(warnings_containing("stale"), 1u);
}

// More than 32 velocities waiting: the oldest goes out, none is dropped.
TEST_F(OdomStampTest, QueueOverflowPublishesTheOldestInsteadOfDropping)
{
  make();
  at(100.0);
  P(110.0, 1);
  O(99.8, 1);
  O(99.9, 2);
  O(100.0, 3);
  for (int i = 0; i < 40; ++i) {
    V(100.01 + 0.01 * i);
  }
  EXPECT_EQ(seen_.size(), 8u);
  at(100.0 + kMaxWait + 0.01);
  P(110.1, 2);
  ASSERT_EQ(seen_.size(), 40u);
  expect_stamp_order();
}

// An older sample is in range, a nearer one is still in flight: the wait is
// for the nearer one.
TEST_F(OdomStampTest, NearerSampleArrivingLaterWins)
{
  make();
  at(100.0);
  P(100.0, 1);
  P(100.1, 2);
  P(100.2, 3);
  O(99.9, 1);
  O(100.0, 2);
  at(100.1);
  V(100.09);
  EXPECT_EQ(seen_.size(), 0u);
  O(100.1, 3);
  ASSERT_EQ(seen_.size(), 1u);
  EXPECT_EQ(seen_.back().ori, 3);
  EXPECT_EQ(seen_.back().pos, 2);
  // And the older one stays the answer when it is nearer.
  V(100.14);
  EXPECT_EQ(seen_.size(), 1u);
  O(100.2, 4);
  ASSERT_EQ(seen_.size(), 2u);
  EXPECT_EQ(seen_.back().ori, 3);
}

// 200 Hz attitude (SBG imu/data): the history keeps the samples around a
// velocity stamp that is half a second old, which a count cap would not.
TEST_F(OdomStampTest, HighRateHistoryIsCappedByAgeNotCount)
{
  yaw_step_ = 0.02;
  make();
  at(100.0);
  P(100.0, 1);
  P(100.6, 2);
  for (int j = 0; j <= 110; ++j) {
    O(100.0 + 0.005 * j, j);
  }
  at(100.56);
  V(100.0031);
  ASSERT_EQ(seen_.size(), 1u);
  EXPECT_EQ(seen_.back().ori, 1);
  EXPECT_EQ(seen_.back().pos, 1);
}

// Two velocities completed by one callback go out in stamp order, also when
// they arrived the other way round.
TEST_F(OdomStampTest, CompletionsOnOneCallbackPublishInStampOrder)
{
  make();
  at(100.0);
  P(100.0, 1);
  P(100.3, 2);
  O(100.0, 1);
  O(100.1, 2);
  at(100.25);
  V(100.2);
  V(100.15);
  EXPECT_EQ(seen_.size(), 0u);
  O(100.2, 3);
  ASSERT_EQ(seen_.size(), 2u);
  EXPECT_NEAR(seen_[0].stamp, 100.15, 1e-6);
  EXPECT_NEAR(seen_[1].stamp, 100.2, 1e-6);
  EXPECT_EQ(seen_[0].ori, 2);  // 100.1 and 100.2 tie at 0.05: the earlier
  EXPECT_EQ(seen_[1].ori, 3);
}

// A velocity older than one already published goes out at once with the
// nearest samples; it is not reordered behind what is already out. A defence:
// through the node's own subscriptions NavigationSensors never passes such a
// velocity on (VelocityOlderThanTheLastIsNotPassedOnThroughTheTopics), so only
// a direct update* call reaches it.
TEST_F(OdomStampTest, VelocityOlderThanPublishedGoesOutAtOnce)
{
  make();
  at(100.0);
  P(100.0, 1);
  O(100.0, 1);
  P(100.2, 2);
  O(100.2, 2);
  at(100.21);
  V(100.2);
  ASSERT_EQ(seen_.size(), 1u);
  V(100.1);
  ASSERT_EQ(seen_.size(), 2u);
  EXPECT_NEAR(seen_[1].stamp, 100.1, 1e-6);
  EXPECT_EQ(seen_[1].ori, 1);  // tie at 0.1: the earlier
}

// Under use_sim_time the node clock reads 0 until the first /clock. Nothing
// can expire or go stale then, so nothing waits: published at once, no WARN.
// Samples received at 0 do not make a stream look stale once the clock runs.
TEST_F(OdomStampTest, ClockNotYetSetDoesNotWait)
{
  make();
  at(0.0);
  P(100.0, 1);
  O(100.0, 1);
  V(100.2);
  ASSERT_EQ(seen_.size(), 1u) << "held while the node clock read 0";
  EXPECT_EQ(seen_.back().pos, 1);
  EXPECT_EQ(seen_.back().ori, 1);
  V(100.3);
  ASSERT_EQ(seen_.size(), 2u);

  // The clock starts: waiting resumes, and the streams are not stale.
  at(100.41);
  V(100.4);
  EXPECT_EQ(seen_.size(), 2u);
  P(100.4, 2);
  O(100.4, 2);
  ASSERT_EQ(seen_.size(), 3u);
  EXPECT_EQ(seen_.back().pos, 2);
  EXPECT_EQ(seen_.back().ori, 2);
  EXPECT_EQ(odom_warnings(), 0u);
}

// Through the sensor topics (NavigationSensors in front of update*): a
// velocity processed before its pose still gets the pose of its stamp, and a
// velocity stamped older than the last one is not passed on at all
// (selectNavigationSource adopts only newer stamps), so /odom never goes back.
TEST_F(OdomStampTest, VelocityOlderThanTheLastIsNotPassedOnThroughTheTopics)
{
  make({
    rclcpp::Parameter("sensor_names", std::vector<std::string>{"nav"}),
    rclcpp::Parameter("sensors.nav.topics.position", "nav/position"),
    rclcpp::Parameter("sensors.nav.topics.orientation", "nav/orientation"),
    rclcpp::Parameter("sensors.nav.topics.velocity", "nav/velocity")});
  auto pos_pub = node_->create_publisher<geographic_msgs::msg::GeoPointStamped>("nav/position", 10);
  auto ori_pub = node_->create_publisher<sensor_msgs::msg::Imu>("nav/orientation", 10);
  auto vel_pub =
    node_->create_publisher<geometry_msgs::msg::TwistWithCovarianceStamped>("nav/velocity", 10);
  // The sensors subscribe from a 1 s wall timer once the topics are seen.
  const auto deadline = std::chrono::steady_clock::now() + 20s;
  while ((pos_pub->get_subscription_count() == 0 || ori_pub->get_subscription_count() == 0 ||
    vel_pub->get_subscription_count() == 0) && std::chrono::steady_clock::now() < deadline)
  {
    executor_->spin_some(50ms);
  }
  ASSERT_GT(pos_pub->get_subscription_count(), 0u);
  ASSERT_GT(ori_pub->get_subscription_count(), 0u);
  ASSERT_GT(vel_pub->get_subscription_count(), 0u);

  auto position = [&](double t, int k) {
      geographic_msgs::msg::GeoPointStamped p;
      p.header.stamp = stamp(t);
      p.header.frame_id = "base_link";
      p.position.latitude = kOriginLat + k * kLatStep;
      p.position.longitude = kOriginLon;
      pos_pub->publish(p);
      drain();
    };
  auto orientation = [&](double t, int k) {
      sensor_msgs::msg::Imu o;
      o.header.stamp = stamp(t);
      o.header.frame_id = "base_link";
      tf2::Quaternion q;
      q.setRPY(0.0, 0.0, k * yaw_step_);
      o.orientation = tf2::toMsg(q);
      ori_pub->publish(o);
      drain();
    };
  auto velocity = [&](double t) {
      geometry_msgs::msg::TwistWithCovarianceStamped v;
      v.header.stamp = stamp(t);
      v.header.frame_id = "base_link";
      vel_pub->publish(v);
      drain();
    };

  at(100.01);
  position(100.0, 1);
  orientation(100.0, 1);
  at(100.21);
  velocity(100.2);
  EXPECT_EQ(seen_.size(), 0u);
  position(100.2, 2);
  orientation(100.2, 2);
  ASSERT_EQ(seen_.size(), 1u);
  EXPECT_EQ(seen_.back().pos, 2);
  EXPECT_EQ(seen_.back().ori, 2);

  velocity(100.1);  // older than the last velocity: dropped upstream
  EXPECT_EQ(seen_.size(), 1u);
  EXPECT_EQ(odom_warnings(), 0u);
}

TEST_F(OdomStampTest, OdomMaxWaitIsValidatedAndReadOnce)
{
  // 1e-10 s is positive but rounds to 0 ns: refused like 0.
  for (double bad : {0.0, -0.1, 1e-10, std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::infinity()})
  {
    EXPECT_THROW(make({rclcpp::Parameter("odom_max_wait", bad)}), std::invalid_argument) << bad;
    mru_.reset();
    node_.reset();
  }
  make({rclcpp::Parameter("odom_max_wait", 1.0)});
  EXPECT_FALSE(node_->set_parameter(rclcpp::Parameter("odom_max_wait", 0.5)).successful);
  EXPECT_DOUBLE_EQ(node_->get_parameter("odom_max_wait").as_double(), 1.0);
}

// A huge odom_max_wait would overflow the nanosecond arithmetic (the history
// keeps 2 x the wait): it is clamped to 60 s with a WARN that says so.
TEST_F(OdomStampTest, OdomMaxWaitAboveTheCapIsClampedWithAWarn)
{
  for (double huge : {61.0, 5e9, 1e300}) {
    {
      std::lock_guard<std::mutex> lock(g_log_mu);
      g_warnings.clear();
    }
    // sensor_timeout above the wait, so the hold ends by the wait, not staleness.
    EXPECT_NO_THROW(make({rclcpp::Parameter("odom_max_wait", huge),
        rclcpp::Parameter("sensor_timeout", 1000.0)})) << huge;
    EXPECT_EQ(warnings_containing("odom_max_wait"), 1u) << huge;
    EXPECT_EQ(warnings_containing("60"), 1u) << huge;
    // It behaves as a 60 s wait: a velocity is held, not forced out at once.
    at(100.0);
    P(100.0, 1);
    O(100.0, 1);
    V(100.2);
    EXPECT_EQ(seen_.size(), 0u) << huge;
    at(130.0);
    P(130.0, 2);
    EXPECT_EQ(seen_.size(), 0u) << huge;
    at(160.5);
    P(160.5, 3);
    EXPECT_EQ(seen_.size(), 1u) << huge;
    seen_.clear();
    executor_.reset();
    mru_.reset();
    sub_.reset();
    node_.reset();
  }
}

// The node clock steps back to a nonzero time (a system clock step at boot,
// or /clock restarting) while a velocity waits: a receipt in the future
// counts as expired, and a stream received "in the future" as stale, so
// nothing waits for the clock to catch up.
TEST_F(OdomStampTest, ClockSteppingBackDoesNotHoldTheQueue)
{
  make();
  at(100.0);
  P(100.0, 1);
  P(100.4, 2);
  O(99.9, 1);
  O(100.0, 2);
  at(100.21);
  V(100.2);
  EXPECT_EQ(seen_.size(), 0u);
  at(50.0);
  P(100.5, 3);  // any callback after the step
  ASSERT_EQ(seen_.size(), 1u) << "held across a backward clock step";
  EXPECT_NEAR(seen_.back().stamp, 100.2, 1e-6);
  P(100.7, 4);
  V(100.6);
  EXPECT_EQ(seen_.size(), 2u) << "orientation received in the future was waited for";
}

// A pose stream jumps forward in stamp by more than the history's age
// (2 x odom_max_wait) while a velocity waits on the other stream, as on a
// failover to a source whose clock leads: the sample that matches the
// waiting velocity is not pruned before it publishes.
TEST_F(OdomStampTest, ForwardStampJumpKeepsTheSampleAWaitingVelocityNeeds)
{
  make();
  at(100.0);
  P(99.9, 1);
  P(100.0, 2);
  for (int j = 0; j <= 2; ++j) {
    O(100.0 + 0.1 * j, j + 1);  // 100.0, 100.1, 100.2
  }
  at(100.21);
  V(100.2);  // waits for position at or after 100.2
  EXPECT_EQ(seen_.size(), 0u);
  at(100.22);
  for (int j = 0; j <= 3; ++j) {
    O(101.0 + 0.1 * j, 10 + j);  // jump of 0.8 s
  }
  EXPECT_EQ(seen_.size(), 0u);
  P(100.2, 3);
  ASSERT_EQ(seen_.size(), 1u);
  EXPECT_EQ(seen_.back().ori, 3) << "the orientation stamped 100.2 was pruned";
  EXPECT_EQ(seen_.back().pos, 3);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}

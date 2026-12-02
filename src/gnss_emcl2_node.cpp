/*
 *  Copyright (c) 2008, Willow Garage, Inc.
 *  All rights reserved.
 *
 *  This library is free software; you can redistribute it and/or
 *  modify it under the terms of the GNU Lesser General Public
 *  License as published by the Free Software Foundation; either
 *  version 2.1 of the License, or (at your option) any later version.
 *
 *  This library is distributed in the hope that it will be useful,
 *  but WITHOUT ANY WARRANTY; without even the implied warranty of
 *  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 *  Lesser General Public License for more details.
 *
 *  You should have received a copy of the GNU Lesser General Public
 *  License along with this library; if not, write to the Free Software
 *  Foundation, Inc., 59 Temple Place, Suite 330, Boston, MA  02111-1307  USA
 *
 */

/* Author: Brian Gerkey */

#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <optional>
#include <random>
#include <vector>

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include "geometry_msgs/msg/pose_array.hpp"
#include "nav2_amcl/amcl_node.hpp"
#include "nav2_util/geometry_utils.hpp"
#include "nav2_util/string_utils.hpp"

namespace
{
using namespace std::chrono_literals;
using Pose = geometry_msgs::msg::PoseWithCovarianceStamped;
using Clock = std::chrono::steady_clock;
using nav2_util::CallbackReturn;
constexpr double kPi = 3.14159265358979323846;

Eigen::Rotation2Dd rotation(double yaw)
{
  return Eigen::Rotation2Dd(yaw);
}

class GnssEmcl2 : public nav2_amcl::AmclNode
{
public:
  GnssEmcl2()
  {
    rcl_interfaces::msg::ParameterDescriptor fixed;
    fixed.read_only = true;
    enabled_ = declare_parameter("use_gnss", true, fixed);
    antenna_frame_ = declare_parameter<std::string>("gnss_antenna_frame", "gnss_antenna_link", fixed);
    max_age_ = declare_parameter("gnss_max_age", 1.0, fixed);
    min_interval_ = declare_parameter("gnss_min_interval", 0.5, fixed);
    reliability_prior_ = declare_parameter("gnss_reliability_prior", 0.8, fixed);
    reliability_time_ = declare_parameter("gnss_reliability_time_constant", 3.0, fixed);
    odom_sigma_ = declare_parameter("gnss_odom_displacement_sigma", 0.25, fixed);
    degraded_sigma_ = declare_parameter("gnss_degraded_displacement_sigma", 3.0, fixed);
    sigma_floor_ = declare_parameter("gnss_sigma_floor", 0.25, fixed);
    lidar_scale_ = declare_parameter("gnss_lidar_scale", 200.0, fixed);
    max_injection_ = declare_parameter("gnss_max_injection_probability", 0.01, fixed);
  }

protected:
  CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override
  {
    const double positive[] = {max_age_, min_interval_, reliability_time_, odom_sigma_,
      degraded_sigma_, sigma_floor_, lidar_scale_};
    if (std::any_of(std::begin(positive), std::end(positive), [](double value) {
      return !std::isfinite(value) || value <= 0.0;
    }) || !(reliability_prior_ > 0.0 && reliability_prior_ < 1.0) ||
      !std::isfinite(max_injection_) || max_injection_ < 0.0 || max_injection_ > 1.0 ||
      (enabled_ && antenna_frame_.empty()))
    {
      RCLCPP_ERROR(get_logger(), "Invalid GNSS parameters");
      return CallbackReturn::FAILURE;
    }
    const auto result = AmclNode::on_configure(state);
    if (result != CallbackReturn::SUCCESS) {
      return result;
    }
    connectScan();
    legacy_cloud_ = create_publisher<geometry_msgs::msg::PoseArray>(
      "particlecloud", rclcpp::QoS(2));
    if (enabled_) {
      gnss_sub_ = create_subscription<Pose>(
        "gnss/map_pose", rclcpp::SensorDataQoS(),
        [this](Pose::ConstSharedPtr msg) {receiveGnss(*msg);});
    }
    return result;
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override
  {
    legacy_cloud_->on_activate();
    const auto result = AmclNode::on_activate(state);
    // Nav2 may rebuild the scan filter on parameter changes. Reinstall our callback.
    if (result == CallbackReturn::SUCCESS) {
      dyn_params_handler_.reset();
      dyn_params_handler_ = add_on_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter> & parameters) {
          std::lock_guard<std::recursive_mutex> lock(mutex_);
          auto result = dynamicParametersCallback(parameters);
          if (result.successful) {
            connectScan();
          }
          return result;
        });
    }
    return result;
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override
  {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    const auto result = AmclNode::on_deactivate(state);
    legacy_cloud_->on_deactivate();
    clearGnss();
    return result;
  }

  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override
  {
    gnss_sub_.reset();
    clearGnss();
    const auto result = AmclNode::on_cleanup(state);
    legacy_cloud_.reset();
    return result;
  }

private:
  struct Fix
  {
    rclcpp::Time stamp;
    Clock::time_point received;
    Eigen::Vector2d map_xy;
    Eigen::Matrix2d covariance;
  };

  struct TrackedFix
  {
    Fix fix;
    Eigen::Vector2d odom_xy;
    double reliability;
  };

  struct Injection
  {
    GnssEmcl2 & node;
    Eigen::Vector2d center;
    Eigen::Matrix2d spread;
    Eigen::Vector2d antenna_in_scan_base;
    double base_recovery_share;
    std::discrete_distribution<int> posterior;
  };

  void connectScan()
  {
    laser_scan_connection_.disconnect();
    laser_scan_connection_ = laser_scan_filter_->registerCallback(
      [this](sensor_msgs::msg::LaserScan::ConstSharedPtr scan) {laserReceived(scan);});
  }

  void clearGnss()
  {
    fixes_.clear();
    previous_.reset();
    last_received_.reset();
    last_used_.reset();
    last_scan_.reset();
  }

  void receiveGnss(const Pose & msg)
  {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    const auto current = now();
    const rclcpp::Time stamp(msg.header.stamp, current.get_clock_type());
    if (!active_ || !first_map_received_ || msg.header.frame_id != global_frame_id_ ||
      stamp.nanoseconds() <= 0 || stamp > current || (current - stamp).seconds() > max_age_ ||
      (last_received_ && stamp <= *last_received_))
    {
      return;
    }

    const Eigen::Vector2d position(msg.pose.pose.position.x, msg.pose.pose.position.y);
    const auto & c = msg.pose.covariance;
    Eigen::Matrix2d covariance;
    covariance << c[0], c[1], c[6], c[7];
    if (!position.allFinite() || !covariance.allFinite() ||
      !covariance.isApprox(covariance.transpose(), 1e-9))
    {
      return;
    }
    // Reject malformed covariance before adding the uncertainty floor.
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> eigen(covariance, Eigen::EigenvaluesOnly);
    if (eigen.info() != Eigen::Success || eigen.eigenvalues().minCoeff() < -1e-9) {
      return;
    }
    last_received_ = stamp;
    covariance.diagonal().array() += sigma_floor_ * sigma_floor_;
    if (fixes_.size() == 128) {
      fixes_.pop_front();
    }
    fixes_.push_back({stamp, Clock::now(), position, covariance});
  }

  std::optional<TrackedFix> trackGnss(const rclcpp::Time & scan_stamp)
  {
    std::optional<TrackedFix> selected;
    while (!fixes_.empty() && fixes_.front().stamp <= scan_stamp) {
      const Fix & fix = fixes_.front();
      const auto steady_age = std::chrono::duration<double>(Clock::now() - fix.received).count();
      if ((scan_stamp - fix.stamp).seconds() > max_age_ || steady_age > max_age_) {
        fixes_.pop_front();
        continue;
      }

      Eigen::Vector2d odom_xy;
      try {
        const auto tf = tf_buffer_->lookupTransform(odom_frame_id_, antenna_frame_, fix.stamp);
        odom_xy = {tf.transform.translation.x, tf.transform.translation.y};
      } catch (const tf2::TransformException &) {
        break;  // A delayed odometry TF may still arrive before the fix expires.
      }
      if (!odom_xy.allFinite()) {
        fixes_.pop_front();
        continue;
      }

      const double reliability = previous_ ? updateReliability(*previous_, fix, odom_xy) :
        reliability_prior_;
      previous_ = TrackedFix{fix, odom_xy, reliability};
      if (!last_used_ || (fix.stamp - *last_used_).seconds() >= min_interval_) {
        selected = previous_;
      }
      fixes_.pop_front();
    }
    return selected;
  }

  double updateReliability(
    const TrackedFix & previous, const Fix & fix, const Eigen::Vector2d & odom_xy) const
  {
    const double dt = (fix.stamp - previous.fix.stamp).seconds();
    // Two-state continuous-time prediction, with the startup probability as its equilibrium.
    const double decay = std::exp(-dt / reliability_time_);
    const double prior = reliability_prior_ + decay * (previous.reliability - reliability_prior_);
    // Displacement lengths are invariant to the yaw between map and odom.
    const double residual = (fix.map_xy - previous.fix.map_xy).norm() -
      (odom_xy - previous.odom_xy).norm();
    // Half the trace is the variance of the isotropic approximation to the XY covariance.
    const double nominal_var = 0.5 * fix.covariance.trace() +
      0.5 * previous.fix.covariance.trace() + odom_sigma_ * odom_sigma_ * dt;
    const double degraded_var = nominal_var + degraded_sigma_ * degraded_sigma_;
    const double normalized = residual / std::sqrt(nominal_var);
    const double log_ratio = 0.5 * (std::log(degraded_var / nominal_var) -
      normalized * normalized * (1.0 - nominal_var / degraded_var));
    // Overlapping displacement pairs and rapid fixes provide correlated evidence.
    const double evidence = std::min(dt / min_interval_, 1.0);
    const double log_odds = std::log(prior) - std::log1p(-prior) + evidence * log_ratio;
    const double odds = std::exp(-std::abs(log_odds));
    return log_odds >= 0.0 ? 1.0 / (1.0 + odds) : odds / (1.0 + odds);
  }

  void laserReceived(sensor_msgs::msg::LaserScan::ConstSharedPtr laser_scan);

  void publishLegacyCloud(const pf_sample_set_t & set, const builtin_interfaces::msg::Time & stamp)
  {
    if (!initial_pose_is_known_ || legacy_cloud_->get_subscription_count() == 0) {
      return;
    }
    geometry_msgs::msg::PoseArray cloud;
    cloud.header.frame_id = global_frame_id_;
    cloud.header.stamp = stamp;
    cloud.poses.resize(set.sample_count);
    for (int i = 0; i < set.sample_count; ++i) {
      const auto & sample = set.samples[i].pose;
      cloud.poses[i].position.x = sample.v[0];
      cloud.poses[i].position.y = sample.v[1];
      cloud.poses[i].orientation = nav2_util::geometry_utils::orientationAroundZAxis(sample.v[2]);
    }
    legacy_cloud_->publish(cloud);
  }

  static pf_vector_t drawPose(void * data)
  {
    auto & injection = *static_cast<Injection *>(data);
    auto & node = injection.node;
    if (std::generate_canonical<double, 53>(node.random_) < injection.base_recovery_share) {
      return uniformPoseGenerator(node.map_);
    }
    std::normal_distribution<double> normal;
    std::uniform_real_distribution<double> heading(-kPi, kPi);
    for (int attempt = 0; attempt < 8; ++attempt) {
      const double yaw = heading(node.random_);
      const Eigen::Vector2d noise(normal(node.random_), normal(node.random_));
      const Eigen::Vector2d base = injection.center + injection.spread * noise -
        rotation(yaw) * injection.antenna_in_scan_base;
      const double i = MAP_GXWX(node.map_, base.x());
      const double j = MAP_GYWY(node.map_, base.y());
      if (MAP_VALID(node.map_, i, j) &&
        node.map_->cells[MAP_INDEX(node.map_, static_cast<int>(i), static_cast<int>(j))].occ_state == -1)
      {
        return pf_vector_t{{base.x(), base.y(), yaw}};
      }
    }
    const auto & set = node.pf_->sets[node.pf_->current_set];
    return set.samples[injection.posterior(node.random_)].pose;
  }

  void resampleWithGnss(const std::optional<TrackedFix> & fix)
  {
    if (!fix || !applyGnss(*fix)) {
      pf_update_resample(pf_, map_);
      return;
    }
    last_used_ = fix->fix.stamp;
  }

  bool applyGnss(const TrackedFix & tracked)
  {
    // Express the antenna position at the fix time in the base frame at the scan time.
    const auto & scan = pf_odom_pose_.v;
    const Eigen::Vector2d antenna_in_scan_base = rotation(-scan[2]) *
      (tracked.odom_xy - Eigen::Vector2d(scan[0], scan[1]));
    Eigen::LLT<Eigen::Matrix2d> covariance(tracked.fix.covariance);
    if (covariance.info() != Eigen::Success || !antenna_in_scan_base.allFinite()) {
      return false;
    }
    const Eigen::Matrix2d spread = covariance.matrixL();
    const double density_scale = tracked.reliability / (2.0 * kPi * spread.determinant());
    auto & set = pf_->sets[pf_->current_set];
    std::vector<double> weights;
    weights.reserve(set.sample_count);
    double sum = 0.0;
    double overlap = 0.0;
    for (int i = 0; i < set.sample_count; ++i) {
      const auto & sample = set.samples[i];
      const auto & pose = sample.pose.v;
      const Eigen::Vector2d residual = Eigen::Vector2d(pose[0], pose[1]) +
        rotation(pose[2]) * antenna_in_scan_base - tracked.fix.map_xy;
      const double distance = covariance.matrixL().solve(residual).squaredNorm();
      const double agreement = std::exp(-0.5 * distance);
      overlap += sample.weight * agreement;
      weights.push_back(lidar_scale_ * sample.weight + density_scale * agreement);
      sum += weights.back();
    }
    if (!std::isfinite(sum) || sum <= 0.0) {
      return false;
    }
    for (int i = 0; i < set.sample_count; ++i) {
      set.samples[i].weight = weights[i] / sum;
    }

    // Use Nav2's KLD sampler. Keep its native uniform recovery probability and
    // use GNSS only for a fraction of the remaining draws.
    const double reference_area = sigma_floor_ * sigma_floor_;
    const double information = reference_area / (reference_area + spread.determinant());
    const double gnss_probability = max_injection_ * tracked.reliability * information *
      std::clamp(1.0 - overlap, 0.0, 1.0);
    RCLCPP_DEBUG(
      get_logger(), "Applied GNSS fix, reliability %.6g, density scale %.6g, injection %.6g",
      tracked.reliability, density_scale, gnss_probability);
    if (gnss_probability == 0.0) {
      pf_update_resample(pf_, map_);
      return true;
    }
    const double slow = pf_->w_slow;
    const double fast = pf_->w_fast;
    const double native_probability = slow > 0.0 ? std::clamp(1.0 - fast / slow, 0.0, 1.0) : 0.0;
    const double total_probability = native_probability + (1.0 - native_probability) *
      gnss_probability;
    Injection injection{*this, tracked.fix.map_xy, spread, antenna_in_scan_base,
      native_probability / total_probability, std::discrete_distribution<int>(
        weights.begin(), weights.end())};
    const auto original_draw = pf_->random_pose_fn;
    pf_->random_pose_fn = &GnssEmcl2::drawPose;
    pf_->w_slow = 1.0;
    pf_->w_fast = 1.0 - total_probability;
    pf_update_resample(pf_, &injection);
    pf_->random_pose_fn = original_draw;
    if (native_probability == 0.0) {
      pf_->w_slow = slow;
      pf_->w_fast = fast;
    }
    return true;
  }

  bool enabled_;
  std::string antenna_frame_;
  double max_age_, min_interval_, reliability_prior_, reliability_time_;
  double odom_sigma_, degraded_sigma_, sigma_floor_, lidar_scale_, max_injection_;
  std::deque<Fix> fixes_;
  std::optional<TrackedFix> previous_;
  std::optional<rclcpp::Time> last_received_, last_used_, last_scan_;
  rclcpp::Subscription<Pose>::SharedPtr gnss_sub_;
  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::PoseArray>::SharedPtr legacy_cloud_;
  std::mt19937 random_{std::random_device{}()};
};

// Scan processing follows Nav2 Humble's AmclNode::laserReceived.
void GnssEmcl2::laserReceived(sensor_msgs::msg::LaserScan::ConstSharedPtr laser_scan)
{
  std::lock_guard<std::recursive_mutex> cfl(mutex_);

  // Since the sensor data is continually being published by the simulator or robot,
  // we don't want our callbacks to fire until we're in the active state
  if (!active_) {return;}
  if (!first_map_received_) {
    if (checkElapsedTime(2s, last_time_printed_msg_)) {
      RCLCPP_WARN(get_logger(), "Waiting for map....");
      last_time_printed_msg_ = now();
    }
    return;
  }

  std::string laser_scan_frame_id = nav2_util::strip_leading_slash(laser_scan->header.frame_id);
  last_laser_received_ts_ = now();
  int laser_index = -1;
  geometry_msgs::msg::PoseStamped laser_pose;

  // Do we have the base->base_laser Tx yet?
  if (frame_to_laser_.find(laser_scan_frame_id) == frame_to_laser_.end()) {
    if (!addNewScanner(laser_index, laser_scan, laser_scan_frame_id, laser_pose)) {
      return;  // could not find transform
    }
  } else {
    // we have the laser pose, retrieve laser index
    laser_index = frame_to_laser_.at(laser_scan_frame_id);
  }

  // Where was the robot when this scan was taken?
  pf_vector_t pose;
  if (!getOdomPose(
      latest_odom_pose_, pose.v[0], pose.v[1], pose.v[2],
      laser_scan->header.stamp, base_frame_id_))
  {
    RCLCPP_ERROR(get_logger(), "Couldn't determine robot's pose associated with laser scan");
    return;
  }

  const rclcpp::Time stamp(laser_scan->header.stamp, get_clock()->get_clock_type());
  if (last_scan_ && stamp <= *last_scan_) {
    return;
  }
  last_scan_ = stamp;
  const auto fix = initial_pose_is_known_ ? trackGnss(stamp) : std::nullopt;
  if (fix) {
    force_update_ = true;
  }

  pf_vector_t delta = pf_vector_zero();
  bool force_publication = false;
  if (!pf_init_) {
    // Pose at last filter update
    pf_odom_pose_ = pose;
    pf_init_ = true;

    for (unsigned int i = 0; i < lasers_update_.size(); i++) {
      lasers_update_[i] = true;
    }

    force_publication = true;
    resample_count_ = 0;
  } else {
    // Set the laser update flags
    if (shouldUpdateFilter(pose, delta)) {
      for (unsigned int i = 0; i < lasers_update_.size(); i++) {
        lasers_update_[i] = true;
      }
    }
    if (lasers_update_[laser_index]) {
      motion_model_->odometryUpdate(pf_, pose, delta);
    }
    force_update_ = false;
  }

  bool resampled = false;

  // If the robot has moved, update the filter
  if (lasers_update_[laser_index]) {
    if (!updateFilter(laser_index, laser_scan, pose)) {
      return;
    }

    // Resample the particles
    if (++resample_count_ % resample_interval_ == 0 || fix) {
      resampleWithGnss(fix);
      resampled = true;
    }

    pf_sample_set_t * set = pf_->sets + pf_->current_set;
    RCLCPP_DEBUG(get_logger(), "Num samples: %d\n", set->sample_count);

    if (!force_update_) {
      publishParticleCloud(set);
      publishLegacyCloud(*set, laser_scan->header.stamp);
    }
  }
  if (resampled || force_publication || !first_pose_sent_) {
    amcl_hyp_t max_weight_hyps;
    std::vector<amcl_hyp_t> hyps;
    int max_weight_hyp = -1;
    if (getMaxWeightHyp(hyps, max_weight_hyps, max_weight_hyp)) {
      publishAmclPose(laser_scan, hyps, max_weight_hyp);
      calculateMaptoOdomTransform(laser_scan, hyps, max_weight_hyp);

      if (tf_broadcast_ == true) {
        // We want to send a transform that is good up until a
        // tolerance time so that odom can be used
        auto stamp = tf2_ros::fromMsg(laser_scan->header.stamp);
        tf2::TimePoint transform_expiration = stamp + transform_tolerance_;
        sendMapToOdomTransform(transform_expiration);
        sent_first_transform_ = true;
      }
    } else {
      RCLCPP_ERROR(get_logger(), "No pose!");
    }
  } else if (latest_tf_valid_) {
    if (tf_broadcast_ == true) {
      // Nothing changed, so we'll just republish the last transform, to keep
      // everybody happy.
      tf2::TimePoint transform_expiration = tf2_ros::fromMsg(laser_scan->header.stamp) +
        transform_tolerance_;
      sendMapToOdomTransform(transform_expiration);
    }
  }
}
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<GnssEmcl2>();
  rclcpp::spin(node->get_node_base_interface());
  rclcpp::shutdown();
  return 0;
}

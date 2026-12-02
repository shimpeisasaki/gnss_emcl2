// SPDX-License-Identifier: LGPL-3.0-or-later
#include "gnss_emcl2/gnss_emcl2_node.h"

#include <cmath>

namespace gnss_emcl2
{
void EMcl2Node::clearGnssFusion()
{
  gnss_fixes_.clear();
  last_tracked_fix_.reset();
  last_fused_fix_.reset();
  gnss_fusion_epoch_ = now();
}

std::optional<GnssObservation> EMcl2Node::takeGnssObservation(double x, double y, double yaw)
{
  std::optional<GnssObservation> observation;
  auto selected_stamp = last_fused_fix_;
  const double cos_yaw = std::cos(yaw);
  const double sin_yaw = std::sin(yaw);
  const double floor_variance = sigma_floor_ * sigma_floor_;
  const auto current = now();
  const auto received = Steady::now();
  for (auto it = gnss_fixes_.begin(); it != gnss_fixes_.end();) {
    const auto & fix = *it;
    const rclcpp::Time stamp(fix.pose->header.stamp, current.get_clock_type());
    if (stamp > scan_time_stamp_ || stamp > current) {
      break;
    }
    if ((last_tracked_fix_ && stamp <= last_tracked_fix_->stamp) ||
      (current - stamp).seconds() > gnss_max_age_ ||
      std::chrono::duration<double>(received - fix.received).count() > gnss_max_age_)
    {
      it = gnss_fixes_.erase(it);
      continue;
    }

    geometry_msgs::msg::TransformStamped antenna;
    try {
      antenna = tf_->lookupTransform(odom_frame_id_, antenna_frame_, stamp);
    } catch (const tf2::TransformException &) {
      // Let later fixes proceed while waiting for odometry at this stamp.
      ++it;
      continue;
    }
    const double odom_x = antenna.transform.translation.x;
    const double odom_y = antenna.transform.translation.y;
    if (!std::isfinite(odom_x) || !std::isfinite(odom_y)) {
      it = gnss_fixes_.erase(it);
      continue;
    }

    const auto & pos = fix.pose->pose.pose.position;
    const auto & cov = fix.pose->pose.covariance;
    const double xx = cov[0] + floor_variance;
    const double xy = (cov[1] + cov[6]) * 0.5;
    const double yy = cov[7] + floor_variance;
    const double mean_variance = 0.5 * xx + 0.5 * yy;
    double reliability = gnss_params_.prior;
    if (last_tracked_fix_) {
      const auto & previous = *last_tracked_fix_;
      const double dt = (stamp - previous.stamp).seconds();
      const double residual = std::hypot(pos.x - previous.x, pos.y - previous.y) -
        std::hypot(odom_x - previous.odom_x, odom_y - previous.odom_y);
      const double updated = updateGnssReliability(
        gnss_params_, previous.reliability, dt, residual, mean_variance + previous.mean_variance);
      if (std::isfinite(updated)) {
        reliability = updated;
      }
    }
    last_tracked_fix_ = TrackedFix{stamp, pos.x, pos.y, odom_x, odom_y, mean_variance, reliability};
    if (!last_fused_fix_ || (stamp - *last_fused_fix_).seconds() >= gnss_params_.min_interval) {
      // The inherited odometry update uses the latest footprint pose. Express the
      // antenna at observation time in exactly that particle frame.
      const double dx = odom_x - x;
      const double dy = odom_y - y;
      observation = GnssObservation{pos.x, pos.y, xx, xy, yy,
        cos_yaw * dx + sin_yaw * dy, -sin_yaw * dx + cos_yaw * dy, reliability};
      selected_stamp = stamp;
    }
    it = gnss_fixes_.erase(it);
  }
  last_fused_fix_ = selected_stamp;
  return observation;
}
}  // namespace gnss_emcl2

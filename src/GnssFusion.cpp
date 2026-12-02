// SPDX-License-Identifier: LGPL-3.0-or-later
#include "gnss_emcl2/GnssFusion.h"

#include <algorithm>
#include <cmath>

namespace gnss_emcl2
{
namespace
{
constexpr double pi = 3.14159265358979323846;

bool isFree(const nav_msgs::msg::OccupancyGrid & map, double x, double y)
{
  const double ix = std::floor((x - map.info.origin.position.x) / map.info.resolution);
  const double iy = std::floor((y - map.info.origin.position.y) / map.info.resolution);
  if (!(ix >= 0.0 && iy >= 0.0 && ix < map.info.width && iy < map.info.height)) {
    return false;
  }
  const auto index = static_cast<size_t>(ix) + static_cast<size_t>(iy) * map.info.width;
  return index < map.data.size() && map.data[index] >= 0 && map.data[index] <= 50;
}
}  // namespace

double updateGnssReliability(
  const GnssFusionParameters & params, double previous, double elapsed, double residual,
  double mean_xy_variance)
{
  const double decay = std::exp(-elapsed / params.time_constant);
  const double prior = params.prior + decay * (previous - params.prior);
  const double nominal = mean_xy_variance + params.odom_sigma * params.odom_sigma * elapsed;
  const double degraded = nominal + params.degraded_sigma * params.degraded_sigma;
  const double normalized = residual / std::sqrt(nominal);
  const double log_ratio = 0.5 * (std::log(degraded / nominal) -
    normalized * normalized * (1.0 - nominal / degraded));
  // Consecutive displacement pairs share a fix, so limit high-rate evidence.
  const double evidence = std::min(elapsed / params.min_interval, 1.0);
  const double log_odds = std::log(prior) - std::log1p(-prior) + evidence * log_ratio;
  const double odds = std::exp(-std::abs(log_odds));
  return log_odds >= 0.0 ? 1.0 / (1.0 + odds) : odds / (1.0 + odds);
}

std::optional<GnssUpdate> updateGnssWeights(
  std::vector<Particle> & particles, const GnssObservation & obs,
  const GnssFusionParameters & params)
{
  const double a = std::sqrt(obs.xx);
  const double b = obs.xy / a;
  const double c = std::sqrt(obs.yy - b * b);
  const double area = a * c;
  const double scale = obs.reliability / (2.0 * pi * area);
  if (!(area > 0.0) || !std::isfinite(scale) || !std::isfinite(area)) {
    return std::nullopt;
  }

  std::vector<double> weights;
  weights.reserve(particles.size());
  double overlap = 0.0;
  double sum = 0.0;
  for (const auto & particle : particles) {
    const auto & pose = particle.p_;
    const double cos_yaw = std::cos(pose.t_);
    const double sin_yaw = std::sin(pose.t_);
    const double dx = pose.x_ + cos_yaw * obs.antenna_x - sin_yaw * obs.antenna_y - obs.x;
    const double dy = pose.y_ + sin_yaw * obs.antenna_x + cos_yaw * obs.antenna_y - obs.y;
    const double u = dx / a;
    const double v = (dy - b * u) / c;
    const double agreement = std::exp(-0.5 * (u * u + v * v));
    overlap += particle.w_ * agreement;
    weights.push_back(params.lidar_scale * particle.w_ + scale * agreement);
    sum += weights.back();
  }
  if (!(sum > 0.0) || !std::isfinite(sum)) {
    return std::nullopt;
  }
  for (size_t i = 0; i < particles.size(); ++i) {
    particles[i].w_ = weights[i] / sum;
  }
  const double reference_area = params.sigma_floor * params.sigma_floor;
  return GnssUpdate{scale, params.max_injection * obs.reliability *
    (reference_area / (reference_area + area)) * std::clamp(1.0 - overlap, 0.0, 1.0)};
}

void injectGnssParticles(
  std::vector<Particle> & particles, const GnssObservation & obs,
  double probability, const nav_msgs::msg::OccupancyGrid & map, std::mt19937 & random)
{
  if (probability <= 0.0) {
    return;
  }
  const double a = std::sqrt(obs.xx);
  const double b = obs.xy / a;
  const double c = std::sqrt(obs.yy - b * b);
  std::bernoulli_distribution inject(probability);
  std::normal_distribution<double> normal;
  std::uniform_real_distribution<double> heading(-pi, pi);
  for (auto & particle : particles) {
    if (!inject(random)) {
      continue;
    }
    for (int attempt = 0; attempt < 8; ++attempt) {
      const double yaw = heading(random), u = normal(random), v = normal(random);
      const double x = obs.x + a * u - std::cos(yaw) * obs.antenna_x +
        std::sin(yaw) * obs.antenna_y;
      const double y = obs.y + b * u + c * v - std::sin(yaw) * obs.antenna_x -
        std::cos(yaw) * obs.antenna_y;
      if (isFree(map, x, y)) {
        particle.p_.set(x, y, yaw);
        break;
      }
    }
  }
}
}  // namespace gnss_emcl2

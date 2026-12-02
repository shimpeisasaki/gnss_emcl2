// SPDX-License-Identifier: LGPL-3.0-or-later
#pragma once

#include <optional>
#include <random>
#include <vector>

#include <nav_msgs/msg/occupancy_grid.hpp>
#include "gnss_emcl2/Particle.h"

namespace gnss_emcl2
{
struct GnssFusionParameters
{
  double min_interval, prior, time_constant, odom_sigma, degraded_sigma;
  double sigma_floor, lidar_scale, max_injection;
};

struct GnssObservation
{
  double x, y, xx, xy, yy;
  double antenna_x, antenna_y;  // Antenna at fix time, expressed in the current particle frame.
  double reliability;
};

struct GnssUpdate
{
  double density_scale;
  double injection_probability;
};

double updateGnssReliability(
  const GnssFusionParameters & params, double previous, double elapsed, double residual,
  double mean_xy_variance);

std::optional<GnssUpdate> updateGnssWeights(
  std::vector<Particle> & particles, const GnssObservation & obs,
  const GnssFusionParameters & params);

void injectGnssParticles(
  std::vector<Particle> & particles, const GnssObservation & obs,
  double probability, const nav_msgs::msg::OccupancyGrid & map, std::mt19937 & random);
}  // namespace gnss_emcl2

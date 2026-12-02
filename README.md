# gnss_emcl2

ROS 2 Humble localizer based on the workspace's
[EMCL2](../emcl2_ros2) at
`18affc808a211d97766bc979d3ade32776f7755c`. It implements EMCL2's fixed
particle count, LiDAR likelihood field, expansion and sensor resetting,
initial pose, global localization, health and requested GNSS recovery.
Continuous probabilistic GNSS weighting and candidate injection are optional.

The localizer runs as one process. It depends on the shared `emcl2_msgs`
interface package for wire compatibility. Launching the original `emcl2`
node is unnecessary. `nav2_msgs` provides the type of the previous
`particle_cloud` output. A map server can be launched with this package when
a map YAML is supplied.

## Run

Build from the workspace root after sourcing ROS 2 Humble.

```sh
colcon build --base-paths src --packages-up-to gnss_emcl2
source install/setup.bash
ros2 launch gnss_emcl2 gnss_emcl2.launch.py
```

The launch uses the existing `/localization/map` and `/scan`, wheel odometry
TF, and robot sensor transforms. Use `map:=/absolute/path/map.yaml` to start
a saved-map server when there is no existing map publisher. Use
`map_topic:=/map` to subscribe to a map published on `/map`.
Use the [gnss2map calibration and startup contract](../gnss2map/README.md) to
provide `/gnss/map_pose` from the GNSS receiver. Match the calibration to the
map. A sensor or hardware driver is started separately.

| Mode | Launch arguments |
| --- | --- |
| EMCL2 tracking and expansion resetting | `use_gnss_fusion:=false` |
| EMCL2 with continuous probabilistic GNSS | Default launch |
| Enable the externally requested GNSS reset service | `use_gnss_reset:=true`, either with or without continuous GNSS |

The direct executable defaults both GNSS features to disabled. Launch supplies
`gnss_antenna_link`; set `antenna_frame:=...` for a different sensor TF.
The supplied parameter YAML uses the cat_robot footprint frame `base_link`.
Pass `params_file:=/absolute/path/to/params.yaml` for other EMCL2
configurations. Use a `gnss_emcl2` or `/**` ROS parameter stanza.
Set `use_sim_time:=true` for a ROS clock supplied by replay. Restart after
a backward clock jump. Pose and particle outputs use the node's ROS clock.
The LiDAR mounting transform is evaluated at the scan timestamp.

One localizer should publish `map → odom` and the localization topics in
each navigation stack. For comparisons in the same graph, use a distinct
namespace for the recovery topics and service, `tf_broadcast:=false`, and
separate pose and particle cloud topics.

## Interfaces

Names are relative in the executable. Defaults below use the supplied launch.

| Interface | Type or role |
| --- | --- |
| `/localization/map`, `/scan`, TF | Saved occupancy grid (transient local), laser scan (Best Effort), and odometry and sensor transforms |
| `/initialpose` | EMCL2 initial pose (RViz) |
| `/global_localization` | `std_srvs/srv/Empty`; requests redistribution over the map |
| `/mcl_pose`, `/particlecloud`, `/alpha`, `map → odom` | EMCL2 pose with covariance, pose array, nonpenetrating-particle fraction, TF |
| `/particle_cloud` | `nav2_msgs/msg/ParticleCloud`, previous ROS 2 experiment's particle output |
| `/gnss/map_pose` | Best Effort map-frame antenna XY and covariance |
| `/localization/status`, `/localization/gnss_reset_status`, `/localization/request_gnss_reset` | Existing `emcl2_msgs` health and requested recovery contract |

See the [EMCL2 scan and parameter reference](../emcl2_ros2/emcl2/README.md)
and [requested GNSS recovery contract](../emcl2_ros2/GNSS_RECOVERY.md).
Here, `laser_min_range` and `laser_max_range` narrow the range reported by
each scan. A scan must retain at least one finite, in-range beam after
`scan_increment` is applied to refresh localization or trigger a pending
GNSS reset. The pose covariance uses the ROS X, Y and yaw axes.
The requested reset owns the filter until the attempt ends. Continuous fusion
pauses for the entire attempt, and only fixes acquired after the attempt are
eligible for continuous fusion again. The injection scan and subsequent
LiDAR evidence follow the original recovery contract. Health and reset
notifications retain their existing meaning. This package emits no motion
commands. Independent motion supervision remains the responsibility of the
robot.

## Continuous GNSS fusion

The localizer tracks the GNSS reliability probability with a two-state model.
It compares successive GNSS antenna displacement lengths with odometric
antenna displacement lengths at the same fix times. The nominal residual
distribution uses both fixes' XY variance and elapsed odometry uncertainty.
The degraded distribution adds variance. The likelihood ratio updates the
probability, and closely spaced residuals contribute less evidence.

After the ordinary LiDAR weighting, consistency calculation and optional
expansion reset, a fresh fix can reweight existing particles before EMCL2
resampling. The additional term is the GNSS XY Gaussian density multiplied by
the reliability probability. It compares antenna positions, using the
observation's timestamp and the odometry pose used by the particle update.
When the existing particles have little overlap with trustworthy GNSS,
a small fraction of the resampled particles may be replaced with GNSS
candidates. Headings are sampled uniformly and candidates are checked
against free map cells. The particle count remains fixed. If LiDAR provides
too little weight for a normal resample, a usable GNSS fix can still
reweight the uniform prior over existing particles.

| Startup parameter | Default |
| --- | --- |
| `gnss_max_age` | 1.0 s freshness limit |
| `gnss_min_interval` | 0.5 s between selected fixes, also the evidence scaling interval |
| `gnss_reliability_prior` | 0.8 startup and equilibrium probability |
| `gnss_reliability_time_constant` | 3.0 s toward equilibrium |
| `gnss_odom_displacement_sigma` | 0.25 m per square root of a second |
| `gnss_degraded_displacement_sigma` | 3.0 m additional standard deviation in quadrature |
| `gnss_sigma_floor` | 0.25 m XY standard-deviation floor added in quadrature |
| `gnss_lidar_scale` | 200.0 multiplier on normalized EMCL2 weights |
| `gnss_max_injection_probability` | 0.01 nominal upper limit per particle slot |

Quality changes influence GNSS continuously through the likelihood and
covariance. Stale, malformed, duplicate and out-of-order input is rejected
as part of input validation. A fix waiting for its timestamped odometry
transform allows later fixes with available transforms to proceed. Once
reliability tracking advances past a waiting fix, that fix expires from the
queue. A sustained GNSS bias with consistent relative
motion can still appear nominal. The model estimates reliability from motion
and does not estimate an absolute GNSS bias. These defaults require
evaluation with calibrated data before hardware use. Set `log_level:=debug`
to see the reliability, density scale and injection probability.

## Provenance and offline tests

EMCL2 is from the workspace source revision named above, with its
[COPYING](COPYING) and [Apache-2.0](LICENSE-Apache-2.0) notices preserved.
The previous implementation in this repository follows
[de Miguel et al. (2020)](https://doi.org/10.3390/s20113145) and the local
[upstream gps_amcl](https://github.com/midemig/gps_amcl) port at `cad6025`.
See [the original attribution](LICENSE).

`colcon test --base-paths src/gnss_emcl2 --packages-select gnss_emcl2` runs the recovery suite and unit
tests. `test/smoke_humble.py <launch-log-path>` exercises the installed
launch, legacy topics and continuous GNSS with synthetic measurements on
`ROS_LOCALHOST_ONLY=1` and a dedicated `ROS_DOMAIN_ID`. Add
`--with-map-server` to exercise the optional saved-map launch. The pipeline case in
the recovery suite uses synthesized UBX data.

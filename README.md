# gnss_emcl2

ROS 2 Humble localization with probabilistic GNSS weighting and particle
injection. The node uses Nav2 Humble AMCL for its LiDAR models, odometry,
lifecycle, map handling, and KLD resampling. Its launch uses EMCL2's
workspace topics for saved-map localization. It builds independently of
`emcl2_ros2`.

The GNSS particle weighting and injection follow
[de Miguel et al. (2020)](https://doi.org/10.3390/s20113145). This repository
starts from the local ROS 2 port at
`cad6025`, originally developed on the `ros2-humble` branch of
[upstream gps_amcl](https://github.com/midemig/gps_amcl). It also uses the
[Nav2 Humble scan callback](https://github.com/ros-navigation/navigation2/blob/3c3db59d6969d8ecee8e68468693d006397f4a0c/nav2_amcl/src/amcl_node.cpp).
See [LICENSE-LGPL-2.1](LICENSE-LGPL-2.1) and the original
[gps_amcl license](LICENSE).

## Saved-map localization

Build from the workspace root after sourcing ROS 2 Humble.

```sh
colcon build --packages-select gnss_emcl2
source install/setup.bash
ros2 launch gnss_emcl2 gnss_emcl2.launch.py
```

The launch starts the localizer and its lifecycle manager. The map server,
scan publisher and odometry TF must already be available. For live GNSS, use
the existing u-blox driver and the `gnss2map` calibration for the selected map.
See the [gnss2map contract](../gnss2map/README.md) for calibration and startup.
Supply the initial pose on `/initialpose` (for example, RViz 2D Pose Estimate).

| Default interface | Type and purpose |
| --- | --- |
| `/localization/map` | Transient-local `nav_msgs/msg/OccupancyGrid` |
| `/scan` | `sensor_msgs/msg/LaserScan` |
| `/gnss/map_pose` | Best-effort `geometry_msgs/msg/PoseWithCovarianceStamped` with map-frame antenna XY and covariance |
| TF input | `odom → base_link`, plus the LiDAR and `gnss_antenna_link` transforms |
| `/initialpose` | `geometry_msgs/msg/PoseWithCovarianceStamped` in `map` |
| `/mcl_pose` | Estimated base pose and covariance, remapped from Nav2 AMCL's `amcl_pose` |
| `/particlecloud`, `/particle_cloud` | EMCL2-compatible `PoseArray` and Nav2 `ParticleCloud` respectively |
| TF output | `map → odom` when `tf_broadcast:=true` |

Stop the other global localizer before using the default pose and TF outputs.
For side-by-side observation, use `tf_broadcast:=false pose_topic:=/gnss_emcl2_pose`
and set `particlecloud_topic` and `particle_cloud_topic` to separate topics. The launch accepts `map_topic`,
`scan_topic`, `gnss_topic`, `antenna_frame`, `use_sim_time`, and `use_gnss`.
The launch accepts the first map only. Restart when changing maps, calibration,
or rewinding a replay clock. EMCL2's recovery status and reset service belong
to the separate EMCL2 node.

Pass a ROS 2 parameter YAML using `params_file:=/absolute/path/to/params.yaml`
with a `gnss_emcl2.ros__parameters` section to tune the filter at startup.
Explicit launch arguments take precedence over the YAML.

## GNSS updates

The localizer orders fixes by their original observation time and verifies the
frame, age and XY covariance. The timestamped antenna TF in odom provides the
lever arm and the displacement between the fix and the scan. Each fix can
affect the particles once, with a minimum interval between fusion updates.

The localizer estimates the probability that GNSS is in the nominal state. The alternative state models degraded measurements. At each new fix it compares the GNSS displacement length with the
odometric antenna displacement length. The nominal model uses a zero-mean
Gaussian whose variance is approximated from both fixes' XY covariance and
elapsed odometry uncertainty. The degraded model adds a wider variance. Their
likelihood ratio updates the probability. Elapsed time moves the prior toward
its equilibrium, and closely spaced fixes add less evidence because successive
displacement pairs overlap.

After the LiDAR update, the localizer adds the 2D GNSS Gaussian density
multiplied by the nominal-state probability to the scaled LiDAR weights. KLD
resampling can also add GNSS position candidates. The probability of a GNSS draw
decreases continuously with degradation probability, covariance area, and
overlap with the existing cloud. Invalid input and stale timestamps still
fail input validation. Large displacement residuals and covariances adjust the GNSS contribution continuously. Candidate headings are uniform, and candidates are
checked against free map cells.

| Startup parameter | Default |
| --- | --- |
| `gnss_max_age` | 1.0 s for source and receipt freshness |
| `gnss_min_interval` | 0.5 s between fused fixes, also the evidence scaling interval |
| `gnss_reliability_prior` | 0.8 startup and equilibrium probability for the nominal state |
| `gnss_reliability_time_constant` | 3.0 s for the probability to drift toward equilibrium |
| `gnss_odom_displacement_sigma` | 0.25 m per square root of a second |
| `gnss_degraded_displacement_sigma` | 3.0 m additional residual standard deviation in quadrature |
| `gnss_sigma_floor` | 0.25 m of independent XY standard deviation in quadrature, also setting the reference covariance area for injection |
| `gnss_lidar_scale` | 200.0 multiplier on normalized AMCL weights before GNSS is added |
| `gnss_max_injection_probability` | 0.01 per draw |

These defaults are starting values. A sustained position bias with consistent
displacement can still be mistaken for nominal measurements. The model estimates
the GNSS reliability state from relative motion and does not estimate absolute
GNSS bias. Set `log_level:=debug` to see the nominal probability, density scale,
and candidate injection probability for each fusion update.

## Offline smoke test

After sourcing the build, run `test/smoke_humble.py` with the path to a
launch log. Set `ROS_LOCALHOST_ONLY=1` and a dedicated `ROS_DOMAIN_ID`.
The test supplies synthetic maps, scans, TF and GNSS messages.

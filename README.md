# Vehicle Odometry and GPS-Based Trajectory Reconstruction

This ROS 1 C++ project reconstructs a vehicle's path around a circuit using speed, steering wheel angle and front GPS measurements. Three nodes publish vehicle odometry, GPS odometry, a GPS-aided trajectory and live sector statistics for comparison during bag playback.

**Over 5.79 km of integrated vehicle motion, the GPS-aided trajectory stayed within 10.12 m of the front GPS position at 95% of valid fixes.** The vehicle model continued to estimate motion through all five GPS outages.

![Full circuit in local east and north coordinates, a close-up of the 3.4-second GPS gap and horizontal separation over time](docs/images/course.png)

## Experimental results

The 415.8-second recording contains 8,285 speed and steering samples at 19.93 Hz and 4,158 front GPS fixes at 10 Hz. The estimator accepted 4,079 fixes (98.1%). Recorded speed averaged 50.1 km/h and peaked at 57.6 km/h.

| GPS-aided odometry vs front GPS | Separation |
| --- | ---: |
| Median | 5.85 m |
| 95th percentile | 10.12 m |
| Maximum | 10.84 m |
| Last valid fix | 5.25 m |

The green trace shows horizontal separation from front GPS. Grey bands mark intervals when GPS was unavailable and the vehicle model continued to integrate speed and steering.

![Vehicle speed, steering wheel angle and separation between GPS-aided odometry and front GPS over time](docs/images/telemetry.png)

**GPS availability test.** A second continuous replay withheld up to five seconds of GPS data every 20 seconds, starting at 35 s. Across the 951 omitted fixes, median separation was 18.57 m and the 95th percentile was 37.65 m. The estimator continued from its current position after each gap.

**Measurement method.** The figures come from offline replay using the same C++ bicycle model and course tracker as the ROS node. Python reads the bag, projects the GPS fixes and plots the results. Vehicle positions are linearly interpolated at accepted GPS header timestamps from 0.032 to 415.742 s after the first vehicle sample. Separation is the horizontal distance between simultaneous positions.

Front GPS provides both heading information and the comparison positions. These measurements quantify agreement with that receiver. GPS uncertainty and the unknown distance between the antenna and rear axle limit conclusions about absolute accuracy.

## ROS architecture

| Node | Input topics | Output topics | Responsibility |
| --- | --- | --- | --- |
| [odometer](src/odometer.cpp) | `/speedsteer`, `/gps_odom` | `/odom`, `/course_odom` | Integrate vehicle motion and apply GPS course updates only to the second trajectory |
| [gps_odometer](src/gps_odometer.cpp) | `/swiftnav/front/gps_pose` | `/gps_odom` | Project GPS fixes into local coordinates and estimate heading |
| [sector_times](src/sector_times.cpp) | `/speedsteer`, `/swiftnav/front/gps_pose` | `/sector_times` | Publish the current sector, elapsed seconds and mean speed in m/s |

The inputs are `geometry_msgs/PointStamped` and `sensor_msgs/NavSatFix`. Each trajectory uses `nav_msgs/Odometry` and its source measurement timestamp. An identity transform connects the local frames `odom` and `gps_odom`.

```text
odom
├── vehicle          /odom
├── course_vehicle   /course_odom
└── gps_odom
    └── gps_vehicle  /gps_odom
```

## Method

### Vehicle motion

The [kinematic bicycle model](src/vehicle_model.h) uses a wheelbase $L = 1.765$ m. The node converts speed from km/h to m/s by dividing `point.y` by 3.6. For steering wheel angle $s$ in degrees from `point.x`, zero offset $b$ and steering ratio $R$, the equivalent road-wheel angle is $\delta = (s-b)\pi/(180R)$. The reported results use $R=32$ and $b=0$.

$$
\dot{x}=v\cos\theta,\qquad
\dot{y}=v\sin\theta,\qquad
\dot{\theta}=\frac{v}{L}\tan\delta
$$

The first sample initializes the clock. The model assumes planar motion and negligible slip. It integrates constant-curvature arcs between samples and uses midpoint heading when the yaw rate magnitude is at most 0.01 rad/s.

### GPS projection and heading correction

The [GPS projection](src/gps_projection.h) converts latitude, longitude and altitude to Earth-centred, Earth-fixed coordinates, subtracts the first front fix and projects the displacement onto the local east and north axes. Both vehicle estimates start at the origin with a heading of 1.4793 rad counterclockwise from east, measured from the first 10 m of GPS displacement.

The GPS node estimates course from consecutive valid fixes at least 1 cm apart. The [course tracker](src/course_tracker.h) compares GPS and vehicle displacement directions over matching time intervals once both displacements reach 1 m. It applies the angular difference to future vehicle increments without resetting position.

The recording uses zero longitude to indicate missing GPS data. After a gap longer than 0.18 s, the first valid fix establishes a new reference for the next course update. Until then, the tracker retains the last angular correction.

### Sector timing

ROS `ApproximateTime` pairs vehicle and GPS messages by header timestamp. The [sector message](msg/sector_times.msg) reports mean speed as cumulative horizontal GPS distance divided by elapsed sector time. The vehicle message supplies synchronization timing only.

| Sector | Elapsed time (s) | Mean speed (m/s) |
| --- | ---: | ---: |
| 1 | 137.9 | 12.3 |
| 2 | 109.8 | 14.8 |
| 3 | 168.0 | 14.5 |

These estimates use all accepted front fixes and recording-specific transition timestamps. Both transitions coincide with GPS recovery, so exact crossing times are uncertain. Elapsed time continues through gaps. Connecting the last and next valid fixes with straight segments gives 5.76 km of GPS travel, compared with 5.63 km when those segments are excluded.

## Build and run

The `first_project` package requires ROS 1, catkin, a C++11 compiler, rosdep, rosbag and RViz. The [package manifest](package.xml) lists the ROS dependencies. The offline checks cover the estimator code. ROS 1 compilation, callback timing and RViz playback remain unverified.

From the repository root in Bash, with `ROS_DISTRO` set and rosdep initialized, build the package and start all three nodes.

```bash
source /opt/ros/"$ROS_DISTRO"/setup.bash
mkdir -p ~/catkin_ws/src
ln -s "$PWD" ~/catkin_ws/src/first_project
cd ~/catkin_ws
rosdep install --from-paths src --ignore-src -r -y
catkin_make
source devel/setup.bash
roslaunch first_project launch.launch
```

The [launch file](launch/launch.launch) enables simulation time and opens [RViz](rviz/project_config.rviz). In a second ROS shell, play an authorized local copy of the recording. The repository excludes the bag and assignment slides.

```bash
rosbag play --clock /path/to/project.bag
```

RViz displays dead reckoning in blue, front GPS in red and GPS-aided odometry in green. Toggle the displays to inspect overlapping paths. Restart the nodes before replaying from the beginning because they ignore non-increasing timestamps.

| Launch arguments | Units and purpose |
| --- | --- |
| `lat_r`, `lon_r`, `alt_r` | Reference latitude and longitude in decimal degrees, ellipsoidal height in metres |
| `initial_yaw` | Radians counterclockwise from east |
| `steering_ratio`, `steering_zero_deg` | Dimensionless steering ratio and steering wheel offset in degrees |
| `start_time`, `sector1_end`, `sector2_end` | Absolute measurement timestamps in seconds for this recording |

## Reproduce the figures

Run the following from the repository root with Python 3.13 and a C++11 compiler. The [analysis script](scripts/analyze.py) passes measurements in timestamp order to the [C++ replay driver](scripts/replay.cpp) and writes the figures to `docs/images/`. ROS message queues can affect which samples are paired during live playback.

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install rosbags==0.11.11 numpy==2.5.5 matplotlib==3.10.8
mkdir -p build
c++ -std=c++11 -O2 scripts/replay.cpp -o build/replay
python scripts/analyze.py /path/to/project.bag --replay build/replay
```

## Academic context and contributors

Robotics team assignment at **Politecnico di Milano** by **Francesco Street**, **Andrea Venezia** and **Francesco Urbano Sereno**. The assignment covers vehicle odometry, GPS projection, sector timing and RViz visualization. GPS course correction and offline evaluation extend that scope.

[Original repository](https://github.com/francescostreet/First-project-Ros) · [MIT license](LICENSE)

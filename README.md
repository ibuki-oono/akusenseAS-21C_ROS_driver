## AkuSense AS-21C ROS driver

this is a Aku-Sense AS-21C ROS 2 driver (C++)

![AkuSense LiDAR image](images.jpg)

to use this driver

- clone the repository
```
git clone https://github.com/ibuki-oono/akusenseAS-21C_ROS_driver.git
```

- set the parameter to match your environements
  - on AKU-SENSE/lidar_driver_cpp/config/param.yaml file
  - change "lidar_ip" to your lidar ip

- build the driver (build again after editing param.yaml)
```
cd akusenseAS-21C_ROS_driver/AKU-SENSE
colcon build
```

- source the driver
```
source install/setup.bash
```

- then launch the node
```
ros2 launch lidar_driver_cpp lidar.launch.py
```

- visualize the data
  - launch rviz with "rviz2"
  - set Fixed Frame to "laser_frame"
  - add LaserScan data from "/scan"
- then you will see the following image

![rviz2](laser_scan.png)

### parameters

| name | value in param.yaml | description |
|---|---|---|
| `lidar_ip` | `192.168.137.82` | IP address of the LiDAR |
| `lidar_port` | `2112` | TCP port of the LiDAR |
| `angle_min_limit` | `-2.61666` | minimum angle of the published scan [rad] |
| `angle_max_limit` | `2.61666` | maximum angle of the published scan [rad] |
| `shadow_filter` | `true` | remove points trailing from object edges |
| `shadow_min_angle_deg` | `10.0` | strength of the filter, larger removes more |

### output

- topic `/scan` (`sensor_msgs/msg/LaserScan`), frame `laser_frame`
- directions with no echo, and points removed by the filter, are `NaN`

### troubleshooting

- `Connection lost: ...` in the log shows why the connection dropped; the driver reconnects by itself
- check that the PC can reach the LiDAR with `ping`
- to change the IP address of the LiDAR itself, use the vendor's FILPS software

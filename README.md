## AkuSense AS-21C ROS driver

this is a Aku-Sense AS-21C ROS 2 driver

![AkuSense LiDAR image](images.jpg)

to use this driver

- clone the repository
```
git clone https://github.com/ibuki-oono/akusenseAS-21C_ROS_driver.git
```

- set the parameter to match your environements
  - on config/param.yaml file
  - change "lidar_ip" to your lidar ip

- build the driver
```
cd akusenseAS-21C_ROS_driver/
colcon build
```

- source the driver
```
source install/setup.bash
```

- then launch the node
```
ros2 launch lidar_driver_py lidar.launch.py
```

- visualize the data
  - launch rviz with "rviz2"
  - set base_frame to "laser_frame"
  - add LaserScan data to "scan"
- then you will see the following image

![rviz2](laser_scan.png)
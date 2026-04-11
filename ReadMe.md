# VID-SLAM

VID-SLAM is a robust underwater SLAM algorithm that tightly integrates Visual-Inertial and Doppler Velocity Log (DVL) measurements. This underwater SLAM algorithm is built upon the highly effective VINS-Mono visual-inertial SLAM system. On this basis, we incorporated DVL sensors and made targeted optimizations for the underwater environment, resulting in a SLAM algorithm with strong localization accuracy and robustness in underwater conditions.

If you encounter any issues while running our project, you are welcome to leave a question in the Q&A section of this repository.

## 1.Demo Videos
You can watch examples of the algorithm in action through the following links:

- Bilibili link to the VID-SLAM demo video on the Caves dataset:  
  [https://www.bilibili.com/video/BV1YdRCYdEzm](https://www.bilibili.com/video/BV1YdRCYdEzm)

- Bilibili link to the VID-SLAM demo video on the simulated dataset, path S01:  
  [https://www.bilibili.com/video/BV1XdRCYdEio](https://www.bilibili.com/video/BV1XdRCYdEio)

- Bilibili link to the VID-SLAM demo video on the simulated dataset, path S06:  
  [https://www.bilibili.com/video/BV1YdRCYdEjT](https://www.bilibili.com/video/BV1YdRCYdEjT)

- Bilibili link to the VID-SLAM demo video on the simulated dataset, path S11:  
  [https://www.bilibili.com/video/BV1YdRCYdEur](https://www.bilibili.com/video/BV1YdRCYdEur)

---

## 2.Prerequisites for Running VID-SLAM

This algorithm is implemented based on VINS-Mono.  You can refer to the VINS-Mono GitHub repository  
[https://github.com/HKUST-Aerial-Robotics/VINS-Mono](https://github.com/HKUST-Aerial-Robotics/VINS-Mono)  
to set up the required environment. If you encounter any issues during environment setup, you can search online for solutions corresponding to VINS-Mono.
 
> **Note:** Once your software environment can compile and run VINS-Mono, you will also be able to compile and run this underwater SLAM algorithm.

---

## 3.Building VID-SLAM in ROS

You can build the VID-SLAM executable by following these steps:

```bash
cd ~/catkin_ws/src
git clone https://github.com/uestc-icsp/VID-SLAM.git
cd ../
catkin_make
source ~/catkin_ws/devel/setup.bash
```

## 4.Underwater Datasets

We generated several trajectory datasets in HoloOcean through simulation. You can download our generated datasets (including monocular camera, IMU, DVL, depth sensor, and ground-truth underwater robot poses) via the provided links:

```
datasets link: 
https://pan.baidu.com/s/1DNiGQAkJoxCoCwaL-ScXiQ?pwd=yw33 
password: 
yw33
```

Note: We only provide a subset of the bag file examples for each trajectory (for other trajectories, please contact us for access). However, we provide the raw sensor data and corresponding ground-truth trajectories for all paths. Using these raw datasets, you can easily construct bag files in ROS or MATLAB.

Important: In this implementation, DVL measurements are packaged using the IMU sensor data format:

- LinearAcceleration.X corresponds to the DVL-measured velocity in the X-axis.
- LinearAcceleration.Y corresponds to the DVL-measured velocity in the Y-axis.
- LinearAcceleration.Z corresponds to the DVL-measured velocity in the Z-axis.
---

## 5.Running the Algorithm
On Ubuntu, open three terminals to launch vid_estimator, rviz, and play the bag file. Taking path S01 as an example, execute the following commands in the three terminals respectively:

```bash
roslaunch vid_slam_estimator VID_holoocean_S01.launch
roslaunch vid_slam_estimator vid_slam_rviz.launch
rosbag play YOUR_PATH_TO_DATASET/holoocean_S01.bag
```


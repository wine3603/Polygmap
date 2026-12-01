ICRA 2026 Paper: 

Real-time and efficient polygonal mapping designed for humanoid robots.

## Demo
### Simulated Stair-Climbing Experiment
![straight_stairs_mapping](assets/f3.gif)

### Real-World Stair-Climbing Experiment
![spiral_stairs_mapping](assets/s3.gif)

## Install

### Requirements
- Tested on `Ubuntu 20.04 / ROS Noetic`

### Dependencies
This package depends on
- ocs2
- cupy
- ...

### Installation procedure
It is assumed that ROS is installed.

1. Clone to your catkin_ws
```bash
mkdir -p catkin_ws/src
cd catkin_ws/src
git clone ocshttps://github.com/wine3603/Polygmap.git

```

2. Install dependent packages.
 

3. Build a package.
```bash
cd catkin_ws
catkin config -DCMAKE_ASM_COMPILER=/usr/bin/as -DCMAKE_BUILD_TYPE=Release # Important! 
source installed/setup.bash # 加载一些已经安装的ROS包依赖环境，包括硬件包等
catkin build
```

## Running on Gazebo
```bash
roslaunch humanoid_controllers load_kuavo_gazebo_sim.launch run_polygon_mapping:=true
```
Now, you can run the test case with the following command:
```bash
rosrun humanoid_interface_ros simStepControlSwingTest.py
```
or
```bash
rosrun humanoid_controllers stairClimbPlanner1.py
```

## Citing

If you find this code useful in your research, please consider citing our paper:
[PolygMap: A Perceptive Locomotion Framework for Humanoid Robot Stair Climbing](https://arxiv.org/abs/2510.12346)

```bash
@INPROCEEDINGS{11696224,
  author={Li, Bingquan and Wang, Ning and He, Zhicheng and Wu, Yucong and Zhang, Tianwei},
  booktitle={2026 IEEE International Conference on Robotics and Automation (ICRA)}, 
  title={PolygMap: A Perceptive Locomotion Framework for Humanoid Robot Stair Climbing}, 
  year={2026},
  volume={},
  number={},
  pages={9066-9073},
  keywords={Equations;Robots;Foot;Arrays;Humanoid robots;Stairs;Tagging;Planning;Timing;Planing},
  doi={10.1109/ICRA57385.2026.11696224}}
}
```

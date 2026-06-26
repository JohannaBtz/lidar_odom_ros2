# Advanced Mobile Robotics Exercise

## Lidar Odometry Implementation
This is  a c++ implementation of a lidar odometry for the three datasets from https://kinas1.informatik.uni-stuttgart.de:5001/sharing/TrD57NgSK

### Usage

- Move the 'st180465' folder in a ros2 workspace.
- The program shows the ground truth trajectory additionally to the calculated trajectory in rviz. To configure which dataset is used set the parameter `ground_truth_path` in `config/params.yaml`
- Compile the code with `colcon build --packages-select st180465 --cmake-args -DCMAKE_BUILD_TYPE=Release`
- Launch the program with `ros2 launch st180465 odom.launch.py`
- In another terminal play the point cloud with `os2 bag play /path/to/dataset/dataset1.mcap --clock --rate 0.5`

## Additional Info

- This program was created with ros2 jazzy.


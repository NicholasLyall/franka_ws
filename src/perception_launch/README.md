# Perception Launch

This package contains launch files and configurations for the Azure Kinect ROS2 driver.

## Features

- Provides a launch file to start the Azure Kinect ROS2 driver with parameters loaded from a YAML file.
- Includes a full set of parameters for configuring the Azure Kinect device.

## Installation

Clone this package into your ROS2 workspace and build it using `colcon`:

```
colcon build --packages-select perception_launch
```

## Usage

Source your workspace:

```
source <ROS2 ws>/install/setup.bash
```

Launch the Azure Kinect driver:

```
ros2 launch perception_launch azure_kinect_driver.launch.py
```

## Configuration

Edit the `config/azure_kinect_params.yaml` file to customize the parameters for the Azure Kinect device. Changes to the YAML file do not require rebuilding the package; simply restart the launch file to apply the changes.

## stuff
- ros2 launch <your_pkg> handeye_calibrate.launch.py
- ros2 launch <your_pkg> handeye_publish.launch.py
ros2 launch easy_handeye2 calibrate.launch.py -s


## License

[MIT License](LICENSE)


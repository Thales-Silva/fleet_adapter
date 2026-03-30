# Spot Fleet Adapter for Open-RMF

This repository contains a fleet adapter for integrating the **Boston Dynamics Spot** into the Open Robotics fleet management system, **Open-RMF**.

## 1. Architecture

The repository consists of two main classes that handle the integration:

* **`FleetAdapter`**: Responsible for grouping and managing all the robot parameters.
* **`Robot`**: Acts as the interface between Open-RMF and the Spot robot. This class utilizes the official Boston Dynamics C++ SDK, which is available and documented at [spot-cpp-sdk](https://github.com/boston-dynamics/spot-cpp-sdk).

## 2. Execution Flow

The execution flow of the program follows these steps:

1. **Parameter frouping**: In the `FleetAdapter` class, all robot parameters are grouped together.
2. **Fleet addition**: If all parameters are correct, a lambda function adds the robots to the fleet, creating an instance of the `Robot` class for each Spot in the fleet.
3. **Robot initialization**: Upon creating a `Robot` object, the following sequence occurs:
   * The **authentication** process is executed.
   * Clients for the **Robot State**, **Robot Command**, **E-Stop**, and **Lease** services are created.
   * If no errors occur, an update **thread** is started to continuously inform Open-RMF about the robot's state (current 2D pose, battery level, and current map).
   * The robot's motors are **powered on**.
   * The robot is commanded to **stand up**.
4. **Task waiting**: Finally, the robot remains idle, waiting for navigation goals sent by Open-RMF.

## 3. Important Points

> ⚠️ **Not yet tested**: This implementation has not been fully tested on the physical hardware yet.
> 
> ⚠️ **Coordinate frame assumption**: At this point, the adapter assumes an known transformation between the `kVisionFrame` and the RMF coordinate system (an identity for now).
> 
> ⚠️ **Odometry frame**: Further comprehension and implementation are needed regarding the `kOdomFrame`.
>
> ⚠️ **Robot level implementation**: This implementation is done at robot level: commanding the robot directly, without the assistance of the manufacturer fleet manager, i.e., **Orbit**.

## 4. Dependencies

To build and run this package, you must have the following installed:

* **ROS Jazzy**
* **Open-RMF**
* **spot-cpp-sdk** (Boston Dynamics C++ SDK)

## 5. Installation

First, install the Open-RMF binaries:

```bash
sudo apt update
sudo apt install ros-jazzy-rmf-dev
```

*(Ensure you have properly installed the `spot-cpp-sdk` before proceeding).*

Clone this repository into a workspace on your host machine (let's call it `some_ws`) and build it:

```bash
cd ~/some_ws/src
git clone https://gitlab.com/gscar-coppe-ufrj/projeto-quadrupedes/fleet_adapter.git
cd ~/some_ws
colcon build --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
source ~/some_ws/install/setup.bash
```

The `-DCMAKE_EXPORT_COMPILE_COMMANDS=ON` option is optional, but it generates a `compile_commands.json` file in the build folder, which is highly useful for tools like *clangd* when working in VSCode.

Optionally, add the source command to your `~/.bashrc` so it is loaded automatically in every new terminal:

```bash
echo "source ~/some_ws/install/setup.bash" >> ~/.bashrc
```

## 6. Usage

To launch the Open-RMF fleet manager (notably the `rmf_task_dispatcher`, `rmf_traffic_schedule`, `rmf_traffic_blockade`, and `rmf_visualizer` nodes), please refer to the `rmf_bringup` package documentation.
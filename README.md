# fleet_adapter

This package provides a custom fleet adapter that enables different classes of robots to be integrated with **OpenRMF**.

The fleet adapter acts as the direct interface between RMF and the robot. When using the `EasyFullControl` class, no separate fleet manager or intermediate interface is required — the adapter communicates directly with the robot.

> ⚠️ **Note 1**: This code has been tested for some functionalities and works reliably. However, certain aspects still need clarification and further testing, such as the namespace handling implemented in this version and the QoS configuration for topics (currently, the default settings are being used).  

> ⚠️ **Note 2**: To use this adapter within a namespace, configure your launch file with the Python launch API using `GroupAction` and `PushROSNamespace`, then, include `adapter.launch.py` to this namespaced group.  
> 
> The current namespace solution for running multiple similar robots expects a `namespace` parameter in the fleet configuration file. For example, consider an agent named `foo_bot1`. In the fleet config file `fleet_config.yaml`, you must specify:  
> ```yaml
> robots:
>   robot1:
>     namespace: "foo_bot1"
> ```  
> This implies that this adapter expects a navigation server running under `/foo_bot1/navigate_to_pose` and an odometry topic published under `/foo_bot1/odom`.
> **TFs for each robot must also be namespaced.**  
>   
> ⚠️ This feature is yet to be tested.

---

## 1. Basic structure

As shown in the figure, the `FleetAdapter` class contains a member attribute `data_` of type `Data`. This object encapsulates all the handles required to manage the fleet:
- Adapter handle (`adapter_`)
- Fleet handle (`fleet_handle_`)
- Array of robot handles (`robots`)

The architecture is built around the `Adapter` class. An instance of `Adapter` is created, and its method `Adapter::add_easy_fleet` is used to obtain a fleet handle for registering and managing robots.

Once a fleet is registered, robots are added using the custom method `FleetAdapter::addRobots`. This method sets up the required objects to call `EasyFullControl::add_robot`, which returns an `EasyRobotUpdateHandle`. This handle is then stored in `FleetAdapter` under `data_`.

To call `EasyFullControl::add_robot`, each robot must provide a `RobotCallbacks` object. This object defines the callbacks that connect to the internal methods of the `Robot` class, which implements navigation and task execution logic.

During task execution, the robot must continuously call `robot_handle_->update()` with a `RobotState` and `ActivityIdentifier`. This allows RMF to monitor task progress.

![fleet_adapter](./img/adapter.png)

### 1.1. Task execution flow example

Consider a navigation task where the robot must move to position `(X, Y)`. The flow is:

1. `RobotCallbacks::NavigationRequest` is triggered.  
2. It calls `Robot::navigate`, passing the destination and an execution handle.  
3. Inside `Robot::navigate`, a navigation goal is sent to the robot’s action server.  
4. While moving, the update thread continuously reports the robot’s pose to RMF.  
5. Once navigation completes (successfully, aborted, or canceled), the application calls `EasyFullControl::CommandExecution::finished`, notifying RMF that the command is complete.

---

### 1.2. The `Robot` class

The `Robot` class is responsible for interfacing with the robot’s hardware/software and translating RMF task requests into actionable commands.

It encapsulates robot-specific logic, including:
- ROS topic subscriptions  
- Service clients  
- Action servers provided by Nav2  
- Coordinate transformations  
- Pose updates to RMF  

---

## 2. Installation

Install OpenRMF binaries:

```bash
sudo apt install ros-jazzy-rmf-dev
```

Clone this repository into a workspace on the robot (let’s call it some_ws) and build it:
```bash
cd ~/some_ws/src
git clone https://gitlab.com/gscar-coppe-ufrj/projeto-quadrupedes/fleet_adapter.git
cd ~/some_ws
colcon build --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
source ~/some_ws/install/setup.bash
```

The -DCMAKE_EXPORT_COMPILE_COMMANDS=ON option is optional. It generates a compile_commands.json file in the build folder, useful for tools like clangd when working in VSCode.

Optionally, add the source command to your ~/.bashrc so it’s loaded automatically:
```bash
echo "source ~/some_ws/install/setup.bash" >> ~/.bashrc
```

## 3. Usage

To launch the OpenRMF fleet manager (notably the nodes rmf_task_dispatcher, rmf_traffic_schedule, rmf_traffic_blockade, and rmf_visualizer), refer to the rmf_bringup
 package.
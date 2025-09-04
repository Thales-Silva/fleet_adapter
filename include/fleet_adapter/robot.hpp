#ifndef ROBOT_HPP
#define ROBOT_HPP

#include <memory>
#include <optional>
#include <string>
#include <mutex>
#include <condition_variable>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/exceptions.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>

#include <fleet_adapter/definitions.hpp>

namespace fleet_adapter
{
    class Robot : public std::enable_shared_from_this<Robot>
    {   
        private:
            rclcpp::Node::SharedPtr node_;
            rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;

            NavigateToPoseClient::SharedPtr nav2_client_;
            NavGoalHandle::SharedPtr nav_goal_handle_;

            std::condition_variable odom_cv;
            std::atomic<bool> odom_rcv;
            
            tf2::Transform t_rmf_map;
            tf2::Transform t_map_odom;
            tf2::Transform t_rmf_robot;

            std::thread robot_update_thread;
            std::thread t_map_odom_thread;
            std::atomic<bool> robot_update_running;
            std::atomic<bool> t_map_odom_running;
            
            std::mutex t_map_odom_mute;
            std::mutex t_rmf_robot_mute;
            std::mutex odom_cv_mute;
            std::mutex robot_state_mute;
            std::mutex nav_goal_handle_mute;
            std::mutex lookuptarget_goal_handle_mute;

            std::string name;
            std::string ns;
            std::string charger;
            std::string map_name;

            std::string map_frame;
            std::string odom_frame;

            std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
            std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

            std::shared_ptr<const ActivityIdentifier> activity_id_;
            std::shared_ptr<CommandExecution> cmd_exec_;
            std::shared_ptr<ActionExecution> action_exec_;
            std::shared_ptr<RobotState> robot_state_;

            EasyRobotUpdateHandlePtr robot_handle_;
            double battery_soc;

        public:
            Robot();
            ~Robot();

            bool initialize(const std::string& robot_ns,
                const std::string& robot_name,
                const std::string& charger_name,
                const std::string& initial_map_name,
                rclcpp::Node::SharedPtr n_);

            /** @brief This method recieves a series of points mapped into both, RMF and
            * odom coordinate systems. Supposing that there is an homogeneous matrix transform
            * between the two, calculates the right inverse to find the matrix T from odom to
            * rmf. Currently these points come from a yaml file... Tho, we might use aruco to
            * help us solving from rmf <-> map <-> aruco <-> odom <-> robot
            */
            bool setOdom2RmfTransform();
            
            /** @brief This method starts a thread that constantly updates the transform from
            * odom to rmf (i.e. t_map_odom or t_map_odom). This transform is constantly changing
            * with AMCL running. 
            */
            void startOdom2RmfThread();
        
            /** @brief This method recieves a navigation call from the RMF, transforms it
            * from the RMF to the odom coordinate system (which is the same as map by now),
            * then sends it to the according navigation action server (nav2 for now), holding
            * the goal handle and the command identifier provided by the RMF.
            */
            void navigate(Destination &desired_pose,
                CommandExecution &cmd_exec);

            /** @brief This method stops the robot, independent of the current action being
            * executed, navigatie() or action_execution().
            */
            void stop();
            
            /** @brief This method recieves an action call to guide the manipulator to a
            * given pose. Still a test task. We consider that the x axis of the sensor
            * coordinate system is normal to the sensor panel surface.
            * @param target_position is the target position in the map coordinate system.
            * @param target_ypr is target orientation in the map coordinate system.
            * @param dist is the distance away from the sensor face the robot should reach.
            */
            void lookupTarget(ActionExecution &execution,
                tf2::Vector3 target_position = {0.0, 0.0, 0.0},
                tf2::Vector3 target_ypr = {0.0, 0.0, 0.0},
                double dist = 0.2);
            
            RobotState getState();
            std::string getName();
            EasyRobotUpdateHandlePtr& getRobotHandlePtr();
            
            /** @brief This method starts the odometry subscriber and waits for 5 seconds
            * for the first message arrives. Case it fails to receoeve messages, it returns
            * false.
            */
            bool startOdometrySubscriber();

            /** @brief This method listens to the /odom topic, gets the robot position,
            * transforms it to the RMF coordinate system then saves it into the robot_state_
            * object. The t_map_odom and t_odom_rmf are static transforms, by now calculated
            * from the set of points provided in the fleet_config.yaml.
            */
            void odometryCallback(const nav_msgs::msg::Odometry::SharedPtr msg);

            /** @brief This method constantly updates RMF about the robot position
            * using this class's robot_state_ object. The odometry topic updates 
            */
            void robotUpdateThread();

            /** @brief This method starts the robotUpdateThread() 
            */
            void startRobotUpdate();
    };
}

#endif
#ifndef ROBOT_HPP
#define ROBOT_HPP

#include <memory>
#include <string>
#include <mutex>
#include <thread>
#include <iostream>
#include <condition_variable>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/exceptions.hpp>

#include <fleet_adapter/definitions.hpp>

#include <bosdyn/client/robot/robot.h>
#include <bosdyn/client/sdk/client_sdk.h>
#include <bosdyn/client/robot_state/robot_state_client.h>

#include <bosdyn/client/robot_command/robot_command_client.h>
#include <bosdyn/client/robot_command/robot_command_builder.h>

#include <bosdyn/client/lease/lease.h>
#include <bosdyn/client/lease/lease_client.h>
#include <bosdyn/client/lease/lease_keepalive.h>

#include <bosdyn/client/estop/estop_client.h>
#include <bosdyn/client/estop/estop_endpoint.h>
#include <bosdyn/client/estop/estop_keepalive.h>

#include <bosdyn/client/docking/docking_client.h>

#include <bosdyn/client/world_objects/world_object_client.h>

#include <bosdyn/common/status.h>

#include <bosdyn/client/time_sync/time_sync_helpers.h>
#include <bosdyn/math/frame_helpers.h>
#include <bosdyn/math/proto_math.h>
#include <bosdyn/math/api_common_frames.h>

#include <bosdyn/api/geometry.pb.h>
#include <bosdyn/api/robot_state.pb.h>
#include <bosdyn/api/estop.pb.h>
#include <bosdyn/api/world_object.pb.h>
#include <bosdyn/api/docking/docking.pb.h>

namespace fleet_adapter
{
    class Robot : public std::enable_shared_from_this<Robot>
    {   
        private:
            std::unique_ptr<bosdyn::client::ClientSdk> client_sdk_;
            std::unique_ptr<bosdyn::client::Robot> robot_;

            bosdyn::client::LeaseClient* lease_client_ = nullptr;
            std::unique_ptr<bosdyn::client::LeaseKeepAlive> lease_keep_alive_;
            std::unique_ptr<bosdyn::api::Lease> current_lease_;

            bosdyn::client::EstopClient* estop_client_ = nullptr;
            std::unique_ptr<bosdyn::client::EstopKeepAlive> estop_keep_alive_;
            std::unique_ptr<bosdyn::client::EstopEndpoint> estop_endpoint_;

            bosdyn::client::RobotStateClient* state_client_ = nullptr;
            bosdyn::client::RobotCommandClient* cmd_client_ = nullptr;
            bosdyn::client::TimeSyncEndpoint* timesync_endpoint_ = nullptr;
            bosdyn::client::DockingClient* docking_client_ = nullptr;
            bosdyn::client::WorldObjectClient* wo_client_ = nullptr;

            bosdyn::api::FrameTreeSnapshot internal_snapshot;
            bosdyn::api::SE3Pose t_vision_chargeroffset;
            bosdyn::api::SE3Pose t_chargeroffset_vision;
            bosdyn::api::SE3Pose t_rmf_chargeroffset;
            bosdyn::api::SE3Pose t_chargeroffset_rmf;

            rclcpp::Node::SharedPtr node_;

            std::condition_variable odom_cv;
            std::atomic<bool> odom_rcv;
            
            std::thread robot_update_thread;
            std::thread t_map_odom_thread;

            std::atomic<bool> robot_update_running;
            std::atomic<bool> t_map_odom_running;
            
            std::mutex cmd_client_mute;
            std::mutex state_client_mute;
            std::mutex docking_client_mute;

            std::string name;
            std::string charger;
            std::string map_name;

            std::string dock_fiducial_frame;
            std::string charger_offset_frame;

            std::shared_ptr<const ActivityIdentifier> activity_id_;
            std::shared_ptr<CommandExecution> cmd_exec_;
            std::shared_ptr<ActionExecution> action_exec_;

            EasyRobotUpdateHandlePtr robot_handle_;
            double battery_soc;

            /** @brief Initializes the Boston Dynamics SDK, authenticates the robot, and sets
            * up necessary clients.
            * @param[in] host_ip The IP address of the robot.
            * @param[in] username The username for authentication.
            * @param[in] password The password for authentication.
            * @return A bosdyn::common::Status indicating success or failure of the setup
            * process.
            */
            bosdyn::common::Status spotSetup(
                const std::string& host_ip,
                const std::string& username,
                const std::string& password);
            
            /** @brief Placeholder function for loading a navigation graph.
            * @return A bosdyn::common::Status indicating success.
            */
            bosdyn::common::Status loadNavigationGraph();

            /** @brief Clears the E-Stop level by forcing a simple setup on the E-Stop endpoint
            * and starting the keep-alive.
            * @return A bosdyn::common::Status indicating success or failure.
            */
            bosdyn::common::Status clearEStopLevel();
            
            /** @brief Acquires the body lease required to command the robot and starts the lease
            * keep-alive.
            * @return A bosdyn::common::Status indicating success or failure.
            */
            bosdyn::common::Status acquireBodyLease();

            /** @brief Stops the lease keep-alive and returns the body lease to the robot's wallet.
            * @return A bosdyn::common::Status indicating success or failure.
            */
            bosdyn::common::Status returnBodyLease();

            /** @brief Powers on the robot motors. This automatically clears the E-Stop level and
            * acquires the body lease.
            * @return A bosdyn::common::Status indicating the success or failure of the power-on
            * sequence.
            */
            bosdyn::common::Status powerOn();

            /** @brief Sends a robot command asynchronously and retrieves the command identifier via
            * reference.
            * @param[in] cmd The robot command to be sent.
            * @param[out] cmd_id Reference variable to store the generated command ID.
            * @param[in] end_time The maximum time allowed for the command (defaults to 0).
            * @return A bosdyn::common::Status indicating if the command was successfully sent.
            */
            bosdyn::common::Status sendCommand(bosdyn::api::RobotCommand &cmd,
                int32_t& cmd_id,
                bosdyn::common::TimePoint end_time =
                bosdyn::common::TimePoint(::bosdyn::common::Duration(0)));
            
            /** @brief Sends a robot command asynchronously and returns the command identifier directly.
            * @param[in] cmd The robot command to be sent.
            * @param[in] end_time The maximum time allowed for the command (defaults to 0).
            * @return The command ID if successful, or -1 if an error occurred.
            */
            int32_t sendCommand(bosdyn::api::RobotCommand &cmd,
                bosdyn::common::TimePoint end_time =
                bosdyn::common::TimePoint(::bosdyn::common::Duration(0)));

            /** @brief Sends a robot command asynchronously and returns the command identifier directly.
            * @param[in] cmd The robot command to be sent.
            * @param[in] end_time The maximum time allowed for the command (defaults to 0).
            * @return The command ID if successful, or -1 if an error occurred.
            */
            int32_t sendSyncCommand(bosdyn::api::RobotCommand &cmd,
                bosdyn::common::TimePoint end_time =
                bosdyn::common::TimePoint(::bosdyn::common::Duration(0)));
            
            bool standUp(const unsigned int timeout_sec = 15);

            /** @brief Commands the robot to stand up.
            */
            void standUpAsync(const unsigned int timeout_sec = 15);

            bool powerOff(const unsigned int timeout_sec = 15);

            /** @brief This function constantly updates RMF about the robot SE2 pose 
            * getRmfRobotStates(). All the information is gathered directly via 
            * spot-cpp-sdk. 
            */
            void robotUpdateThread();

        public:

            void sitDown();
    
            /** @brief Default constructor for the Robot class.
            */
            Robot();

            /** @brief Destructor for the Robot class. Safely joins the robot update thread if
            * it is running.
            */
            ~Robot();
            
            /** @brief This function initializes the interface with the Spot robot, i.e.,
            * authenticating with the robot, and allocating all objects necessary to
            * read robot states and send commands.
            * @param[in] param is the entry with RMF and authentication parameters.
            * @param[in] n_ Is a pointer to a valid node handle is ROS is beeing used.
            * @return True if the robot is successfuly initiated, false otherwise.
            * @details This function is supposed to work as a factory constructor, but
            * as for now it must return a boolean value, indicating to the adapter either
            * to follow next steps to add this robot to the fleet or not.
            */
            bool initialize(const RobotInitParameters& param,
                rclcpp::Node::SharedPtr n_ = nullptr);

            int32_t dockAndCharge();

            void rmfDockAndCharge(RobotUpdateHandle::ActionExecution exec);

            bosdyn::api::docking::DockState::DockedStatus getDockStatus();
            
            /** @brief This function sets the local variables to transform vectors
            * between rmf, map and odom coordinate systems.
            */
            bool setOdom2RmfTransform();

            /** @brief This function calls the spot-cpp-sdk to gather the information
            * to update RMF about the robot states, i.e, the SE2 pose, battery level
            * and activity identification.
            * @returns Returns an allocated constant unique pointer of the current
            * robot state.
            * @details This methos is thread safe, and can be safelly called from several
            * places on the code.
            */
            const std::unique_ptr<RobotState> getRmfRobotStates();

            /** @brief Sends a trajectory command for the robot to move to a specific SE2 pose
            * in the vision frame.
            * @param[in] x Target X coordinate.
            * @param[in] y Target Y coordinate.
            * @param[in] yaw Target yaw angle.
            * @return The command ID of the sent trajectory command, or -1 if the command failed.
            */
            int32_t move2SE2Pose(const double &x, const double &y, const double &yaw);
            
            /** @brief This function recieves a navigation calls from the RMF, transforms it
            * from the RMF to the map/odom coordinate system, then sends it to the spot-cpp-sdk,
            * holding the goal handle and the command identifier provided by the RMF.
            * @param[in] desired_pose Is a reference to the desired SE2 pose represented on the RMF
            * coordinate system.
            * @param[in] cmd_exec Is a reference to a command execution object, used to manage the
            * command execution during runtime.
            */
            void navigate(const Destination desired_pose, CommandExecution cmd_exec);

            /** @brief This function stops the robot, independent of the current action being
            * carried out.
            */
            void stop();
            
            /** @brief Retrieves the assigned name of the robot.
            * @return The robot's name as a string.
            */
            std::string getName();

            /** @brief Retrieves the handle used to update the robot's state in RMF.
            * @return A reference to the EasyRobotUpdateHandlePtr object.
            */
            EasyRobotUpdateHandlePtr& getRobotHandlePtr();

            /** @brief This function starts the robotUpdateThread() 
            */
            void startRobotUpdate();

            void quit();
    };
}

#endif
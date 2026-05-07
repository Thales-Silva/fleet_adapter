#include "fleet_adapter/definitions.hpp"
#include <Eigen/src/Core/Matrix.h>
#include <bosdyn/api/docking/docking.pb.h>
#include <bosdyn/api/geometry.pb.h>
#include <bosdyn/client/service_client/result.h>
#include <bosdyn/math/proto_math.h>
#include <fleet_adapter/robot.hpp>
#include <iostream>
#include <mutex>

using bosdyn::client::CreateStandardSDK;
using bosdyn::client::RobotStateResultType;

using namespace fleet_adapter;

Robot::Robot() :
    odom_rcv(false),
    robot_update_running(false),
    name("adapter"),
    charger(""),
    map_name(""),
    battery_soc(0.99)
{

}

bool Robot::initialize(const RobotInitParameters& param,
    rclcpp::Node::SharedPtr n_)
{
    name = param.robot_name;
    charger = param.charger_name;
    map_name = param.initial_map_name;

    dock_fiducial_frame = std::string(bosdyn::api::kDockName) + "521";
    charger_offset_frame = "charger_offset_frame";

    node_ = n_;

    auto status = spotSetup(param.host_ip, param.username, param.password);
    if (!status)
    {
        std::cerr << "Initialization failed."
            " Setup failed: " << status.DebugString() << std::endl;
        return false;
    }
    
    status = powerOn();
    if (!status)
    {
        std::cerr << "Initialization failed."
            " PowerOn sequence failed: " << status.DebugString() << std::endl;
        return false;
    }

    startRobotUpdate();
    
    return true;
}

bosdyn::common::Status Robot::spotSetup(const std::string& host_ip,
    const std::string& username,
    const std::string& password)
{
    client_sdk_ = CreateStandardSDK(host_ip + "_adapter");

    auto robot_result = client_sdk_->CreateRobot(host_ip);
    if (!robot_result)
        return robot_result.status.Chain("Failed to create the robot.");
    robot_ = robot_result.move();

    auto status = robot_->Authenticate(username, password);
    if (!status)
        return status.Chain("Failed to authenticate with the robot.");

    std::cout << "Authentication successful." << std::endl;

    auto state_client_resp = robot_->EnsureServiceClient<bosdyn::client::RobotStateClient>();
    if (!state_client_resp.status)
        return state_client_resp.status.Chain( "Could not create the robot state client.");
    state_client_ = state_client_resp.move();

    std::cout << "Robot state client created." << std::endl;

    auto cmd_client_result = robot_->EnsureServiceClient<bosdyn::client::RobotCommandClient>(
        bosdyn::client::RobotCommandClient::GetDefaultServiceName());
    if (!cmd_client_result.status)
        return cmd_client_result.status.Chain( "Could not create the robot command client.");
    cmd_client_ = cmd_client_result.move();

    std::cout << "Robot command client created." << std::endl;
        
    auto timesync_endpoint_result = robot_->StartTimeSyncAndGetEndpoint();
    if (!timesync_endpoint_result.status)
        return timesync_endpoint_result.status.Chain( "Could not get the robot's timesync endpoint.");
    cmd_client_->AddTimeSyncEndpoint(timesync_endpoint_result.response);
    timesync_endpoint_ = timesync_endpoint_result.move();
    
    std::cout << "Timesync endpoint created." << std::endl;

    auto estop_client_result = robot_->EnsureServiceClient<bosdyn::client::EstopClient>(
        bosdyn::client::EstopClient::GetDefaultServiceName());
    if (!estop_client_result.status)
        return estop_client_result.status.Chain("Could not create the E-Stop client.");
    estop_client_ = estop_client_result.move();
    
    std::cout << "Robot E-Stop client created." << std::endl;

    auto lease_client_result = robot_->EnsureServiceClient<bosdyn::client::LeaseClient>(bosdyn::client::LeaseClient::GetDefaultServiceName());
    if (!lease_client_result.status)
        return lease_client_result.status.Chain("Could not create the lease client.");
    lease_client_ = lease_client_result.move();

    std::cout << "Robot lease client created." << std::endl;

    auto docking_client_result = robot_->EnsureServiceClient<bosdyn::client::DockingClient>(bosdyn::client::DockingClient::GetDefaultServiceName());
    if (!docking_client_result.status)
        return docking_client_result.status.Chain("Could not create the docking client.");
    docking_client_ = docking_client_result.move();

    std::cout << "Robot docking client created." << std::endl;

    auto wo_client_result = robot_->EnsureServiceClient<bosdyn::client::WorldObjectClient>(bosdyn::client::WorldObjectClient::GetDefaultServiceName());
    if (!wo_client_result.status)
        return wo_client_result.status.Chain("Could not create world object client.");
    wo_client_ = wo_client_result.move();

    std::cout << "Interface with Spot on host_ip " << host_ip
        << " successfully initialized." << std::endl;

    return bosdyn::common::Status(bosdyn::client::SDKErrorCode::Success);
}

bosdyn::common::Status Robot::loadNavigationGraph()
{
    return bosdyn::common::Status(bosdyn::client::SDKErrorCode::Success);
}

bosdyn::common::Status Robot::clearEStopLevel()
{
    std::cout << "Request to clear EStop level." << std::endl;

    if (!estop_client_)
        return bosdyn::common::Status(bosdyn::client::SDKErrorCode::GenericSDKError);

    auto now = std::chrono::system_clock::now().time_since_epoch().count();
    std::string unique_endpoint_name = name + "_estop_" + std::to_string(now);

    estop_endpoint_ = std::make_unique<bosdyn::client::EstopEndpoint>(estop_client_,
        unique_endpoint_name, std::chrono::seconds(3));

    bosdyn::common::Status simple_setup_status;
    unsigned int counter = 0;
    
    while (true)
    {
        simple_setup_status = estop_endpoint_->ForceSimpleSetup();
        if (!simple_setup_status)
        {
            if (counter < 4)
            {
                std::cerr << "Could not force EStop endpoint simple setup. Will retry in 1 second." <<
                    simple_setup_status.DebugString() << std::endl;
                counter++;

                std::this_thread::sleep_for(std::chrono::seconds(1));
            }
            else
                return simple_setup_status.Chain("Could not force EStop endpoint simple setup.");
        }
        break;
    }

    estop_keep_alive_ = std::make_unique<bosdyn::client::EstopKeepAlive>(estop_endpoint_.get());

    std::cout << "EStop level cleared." << std::endl;

    return bosdyn::common::Status(bosdyn::client::SDKErrorCode::Success);
}

bosdyn::common::Status Robot::acquireBodyLease()
{
    std::cout << "Body lease requested." << std::endl;

    if (!lease_client_)
        return bosdyn::common::Status(bosdyn::client::SDKErrorCode::GenericSDKError);

    bosdyn::client::Result<bosdyn::api::TakeLeaseResponse> lease_result;
    unsigned int count = 0;
    
    while (true)
    {
        lease_result = lease_client_->TakeLease(bosdyn::client::kBodyResource);

        if (!lease_result)
            std::cerr << "RPC Error: " << lease_result.status.DebugString() << std::endl;
        else
        {
            auto status = lease_result.response.status();

            if (status == ::bosdyn::api::TakeLeaseResponse_Status::TakeLeaseResponse_Status_STATUS_OK)
                break;
            
            std::cerr << lease_result.status.DebugString() << std::endl;
        }
    
        if (count > 4)
            return lease_result.status.Chain("Could not take body lease after.");
        count++;
        
        std::cerr << "Could not take body lease. Will retry in 1 s." << std::endl;
        std::this_thread::sleep_for(std::chrono::seconds(1));
    }
    
    lease_keep_alive_ = std::make_unique<bosdyn::client::LeaseKeepAlive>(lease_client_);

    std::cout << "Body lease accquired." << std::endl;

    return bosdyn::common::Status(bosdyn::client::SDKErrorCode::Success);
}

bosdyn::common::Status Robot::returnBodyLease()
{
    std::cout << "Body lease return requested." << std::endl;

    if (!lease_keep_alive_)
        return bosdyn::common::Status(bosdyn::client::SDKErrorCode::GenericSDKError);
    
    lease_keep_alive_->StopKeepAliveThread();

    auto lease_wallet = robot_->GetWallet();

    auto body_lease_result = lease_wallet->GetOwnedLeaseProto(bosdyn::client::kBodyResource);
    if (!body_lease_result)
        return body_lease_result.status.Chain("Could not get owned body lease proto.");
    auto body_lease = body_lease_result.move();

    bosdyn::api::ReturnLeaseRequest return_lease_request;
    *return_lease_request.mutable_lease() = body_lease;
    auto return_lease_result = lease_client_->ReturnLease(return_lease_request);

    if (!return_lease_result)
        return return_lease_result.status.Chain("Failed to return body lease.");
    
    std::cout << "Body lease returned." << std::endl;

    return bosdyn::common::Status(bosdyn::client::SDKErrorCode::Success);
}

bosdyn::common::Status Robot::powerOn()
{
    std::cout << "PowerOn requested..." << std::endl;

    auto acquire_lease_status = acquireBodyLease();
    if (!acquire_lease_status)
        return acquire_lease_status.Chain("Could not acquire body lease.");

    auto clear_estop_status = clearEStopLevel();
    if (!clear_estop_status)
        return clear_estop_status.Chain("Could not clear E-Stop level.");

    auto power_on_status = robot_->PowerOnMotors(std::chrono::seconds(10));
     if (!power_on_status)
        return power_on_status.Chain("PowerOn failed.");

    std::cout << "Robot powered on! Be careful..." << std::endl;

    return bosdyn::common::Status(bosdyn::client::SDKErrorCode::Success);
}

bosdyn::common::Status Robot::sendCommand(bosdyn::api::RobotCommand &cmd, int32_t &cmd_id,
    bosdyn::common::TimePoint end_time)
{
    std::shared_future<bosdyn::client::Result<::bosdyn::api::RobotCommandResponse>> cmd_response;
    {
        std::lock_guard<std::mutex> lock(cmd_client_mute);

        if (cmd_client_ == nullptr)
            return bosdyn::common::Status(bosdyn::client::SDKErrorCode::GenericSDKError);
        
        cmd_response = cmd_client_->RobotCommandAsync(cmd,
            nullptr, 
            timesync_endpoint_,
            std::chrono::system_clock::now() + std::chrono::seconds(10));
    };

    if (!cmd_response.get().status)
        return cmd_response.get().status.Chain("Error on command call.");

    cmd_id = cmd_response.get().response.robot_command_id();

    return bosdyn::common::Status(bosdyn::client::SDKErrorCode::Success);
}

int32_t Robot::sendCommand(bosdyn::api::RobotCommand &cmd,
    bosdyn::common::TimePoint end_time)
{
    std::shared_future<bosdyn::client::Result<::bosdyn::api::RobotCommandResponse>> cmd_response;
    {
        std::lock_guard<std::mutex> lock(cmd_client_mute);
        
        if (cmd_client_ == nullptr)
            return -1;
        
        cmd_response = cmd_client_->RobotCommandAsync(cmd,
            nullptr, 
            timesync_endpoint_,
            std::chrono::system_clock::now() + std::chrono::seconds(10));
    };

    if (!cmd_response.get().status)
    {
        std::cerr << cmd_response.get().status.DebugString() << std::endl;
        return -1;
    }        

    return cmd_response.get().response.robot_command_id();
}

int32_t Robot::sendSyncCommand(bosdyn::api::RobotCommand &cmd,
    bosdyn::common::TimePoint end_time)
{
    bosdyn::client::Result<::bosdyn::api::RobotCommandResponse> cmd_response;
    {
        std::lock_guard<std::mutex> lock(cmd_client_mute);
        
        if (cmd_client_ == nullptr)
            return -1;

        cmd_response = cmd_client_->RobotCommand(cmd,
            nullptr, 
            timesync_endpoint_,
            std::chrono::system_clock::now() + std::chrono::seconds(10));
    };

    if (!cmd_response.status)
    {
        std::cerr << cmd_response.status.DebugString() << std::endl;
        return -1;
    }

    return cmd_response.response.robot_command_id();

}

bool Robot::standUp(const unsigned int timeout_sec)
{
    std::cout << "Stand up requested." << std::endl;

    // auto power_on_status = robot_->PowerOnMotors(std::chrono::seconds(10));
    // // if (!power_on_status)
    // //     return power_on_status.Chain("PowerOn failed.");

    auto cmd = bosdyn::client::StandCommand();

    auto cmd_id = sendCommand(cmd);

    if (cmd_id < 0)
    {
        std::cerr << "Standup command failed." << std::endl;
        return false;
    }

    std::cout << "Standing up" << std::flush;

    auto start_time = std::chrono::steady_clock::now();

    while (true)
    {
        auto now = std::chrono::steady_clock::now();
        if (std::chrono::duration_cast<std::chrono::seconds>(now - start_time).count() > timeout_sec)
        {
            std::cerr << "Stand up command timed out after " << timeout_sec << " seconds." << std::endl;
            return false;
        }

        bosdyn::api::RobotCommandFeedbackRequest feedback_request;
        feedback_request.set_robot_command_id(cmd_id);
        
        auto feedback_result = [this, &feedback_request]() -> auto
        {
            std::lock_guard<std::mutex> lock(cmd_client_mute);

            if (cmd_client_ == nullptr)
                throw std::runtime_error("Client destroyed");
            
            return cmd_client_->RobotCommandFeedbackAsync(feedback_request);
        }().get();

        if (!feedback_result.status)
        {
            std::cerr << "Error on feedback call: " <<
                feedback_result.status.DebugString() << std::endl;
            return false;
        }

        auto feedback = feedback_result.move();
        
        auto status = feedback.feedback().synchronized_feedback().mobility_command_feedback().stand_feedback().status();

        if (status == bosdyn::api::StandCommand::Feedback::STATUS_IN_PROGRESS)
            std::cout << "." << std::flush;
        else if (status == bosdyn::api::StandCommand::Feedback::STATUS_IS_STANDING)
        {
            std::cout << std::endl;
            std::cout << "Stand up complete." << std::endl;
            return true;
        }
        else
        {
            std::cout << std::endl;
            std::cerr << "Standing status unknown or not expected. Stand command failed." << std::endl;
            return false;
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }
}

void Robot::standUpAsync(const unsigned int timeout_sec)
{
    std::cout << "Stand requested." << std::endl;

    auto cmd = bosdyn::client::StandCommand();

    auto cmd_id = sendCommand(cmd);

    if (cmd_id < 0)
    {
        std::cerr << "Standup command failed." << std::endl;
        return;
    }

    std::thread t(
        [this, cmd_id, timeout_sec]() mutable -> void
        {
            std::cout << "Standing up" << std::flush;
            auto start_time = std::chrono::steady_clock::now();
            
            while (true)
            {
                auto now = std::chrono::steady_clock::now();
                if (std::chrono::duration_cast<std::chrono::seconds>(now - start_time).count() > timeout_sec)
                {
                    std::cerr << "Stand up command timed out after " << timeout_sec << " seconds." << std::endl;
                    return;
                }

                bosdyn::api::RobotCommandFeedbackRequest feedback_request;
                feedback_request.set_robot_command_id(cmd_id);

                std::shared_future<bosdyn::client::Result<bosdyn::api::RobotCommandFeedbackResponse>> feedback_result;
                {
                    std::lock_guard<std::mutex> lock(cmd_client_mute);

                    if (cmd_client_ == nullptr)
                        throw std::runtime_error("Client destroyed");
                    
                    feedback_result = cmd_client_->RobotCommandFeedbackAsync(feedback_request);
                };

                auto feedback_response = feedback_result.get();

                if (!feedback_response.status)
                {
                    std::cerr << "Error on feedback call: " <<
                        feedback_response.status.DebugString() << std::endl;
                    return;
                }

                auto feedback = feedback_response.move();
                
                auto status = feedback.feedback().synchronized_feedback().mobility_command_feedback().stand_feedback().status();

                if (status == bosdyn::api::StandCommand::Feedback::STATUS_IN_PROGRESS)
                    std::cout << "." << std::flush;
                else if (status == bosdyn::api::StandCommand::Feedback::STATUS_IS_STANDING)
                {
                    std::cout << "Stand up complete." << std::endl;
                    return;
                }
                else
                {
                    std::cerr << "Standing status unknown or not expected. Stand command failed." << std::endl;
                    return;
                }
                
                std::this_thread::sleep_for(std::chrono::milliseconds(200));
            }
        }
    );

    t.detach();
}

void Robot::sitDown()
{
    std::cout << "Sit down requested." << std::endl;

    auto sit_cmd = bosdyn::client::SitCommand();
    
    sendCommand(sit_cmd);
}

bool Robot::powerOff(const unsigned int timeout_sec)
{
    std::cerr << "PowerOff requested." << std::endl;

    auto cmd = bosdyn::client::SafePowerOffCommand();
    
    auto cmd_id = sendCommand(cmd);

    if (cmd_id < 0)
    {
        std::cerr << "Could not poweroff robot." << std::endl;
        return false;
    }

    std::cout << "Powering off" << std::flush;
    auto start_time = std::chrono::steady_clock::now();
    while (true)
    {
        auto now = std::chrono::steady_clock::now();
        if (std::chrono::duration_cast<std::chrono::seconds>(now - start_time).count() > timeout_sec)
        {
            std::cerr << "Power off command timed out after " << timeout_sec << " seconds." << std::endl;
            return false;
        }

        bosdyn::api::RobotCommandFeedbackRequest feedback_request;
        feedback_request.set_robot_command_id(cmd_id);

        std::shared_future<bosdyn::client::Result<bosdyn::api::RobotCommandFeedbackResponse>> feedback_future_result;
        {
            std::lock_guard<std::mutex> lock(cmd_client_mute);

            if (cmd_client_ == nullptr)
            {
                std::cerr << "Command client detroyed." << std::endl;
                return false;
            }

            feedback_future_result = cmd_client_->RobotCommandFeedbackAsync(feedback_request);
        };
        
        auto feedback_result = feedback_future_result.get();

        if (!feedback_result.status)
        {
            std::cerr << "Error on feedback call: " <<
                feedback_result.status.DebugString() << std::endl;
            return false;
        }

        auto feedback_response = feedback_result.response;
        
        auto status = feedback_response.feedback().full_body_feedback().safe_power_off_feedback().status();

        if (status == bosdyn::api::SafePowerOffCommand_Feedback_Status::SafePowerOffCommand_Feedback_Status_STATUS_IN_PROGRESS)
            std::cout << "." << std::flush;
        else if (status == bosdyn::api::SafePowerOffCommand_Feedback_Status::SafePowerOffCommand_Feedback_Status_STATUS_POWERED_OFF)
        {
            std::cout << std::endl;
            std::cout << "Poweroff up complete." << std::endl;
            return true;
        }
        else
        {
            std::cout << std::endl;
            std::cerr << "Poweroff status unknown or not expected. Stand command failed." << std::endl;
            return false;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }
}

int32_t Robot::dockAndCharge()
{
    std::cout << "Dock requested." << std::endl;

    bosdyn::client::Result<bosdyn::api::docking::DockingCommandRequest> docking_req_result;
    {
        std::lock_guard<std::mutex> lock(docking_client_mute);
        docking_req_result = docking_client_->DockingCommandBuilder(
            521,
            std::chrono::system_clock::now() + std::chrono::seconds(40),
            timesync_endpoint_);
    }
    
    if (!docking_req_result.status)
    {
        std::cerr << docking_req_result.status.DebugString() << std::endl;
        return -1;
    }

    auto docking_req = docking_req_result.move();
    
    std::shared_future<bosdyn::client::Result<bosdyn::api::docking::DockingCommandResponse>> dock_cmd_future_result;
    {
        std::lock_guard<std::mutex> lock(docking_client_mute);
        dock_cmd_future_result = docking_client_->DockingCommandAsync(docking_req);
    };

    auto dock_cmd_result = dock_cmd_future_result.get();

    if (!dock_cmd_result.status)
    {
       std::cerr << dock_cmd_result.status.DebugString() << std::endl;
       return -1;
    }

    return dock_cmd_result.response.docking_command_id();
}

void Robot::rmfDockAndCharge(CommandExecution cmd_exec)
{
    auto id = dockAndCharge();

    activity_id_ = cmd_exec.identifier();

    std::thread t(
        [this, id, cmd_exec]() mutable -> void
        {
            while (cmd_exec.okay())
            {
                std::shared_future<bosdyn::client::Result<bosdyn::api::docking::DockingCommandFeedbackResponse>> feedback_future_result;
                {
                    std::lock_guard<std::mutex> lock(docking_client_mute);
                    feedback_future_result = docking_client_->DockingCommandFeedbackAsync(id);
                }
                
                auto feedback_result = feedback_future_result.get();

                if (!feedback_result.status)
                {
                    std::cerr << feedback_result.status.DebugString() << std::endl;
                    activity_id_ = nullptr;
                }

                auto feedback_response = feedback_result.move();

                auto status = feedback_response.status();

                if (status == bosdyn::api::docking::DockingCommandFeedbackResponse::STATUS_IN_PROGRESS)
                    std::cout << "Docking in progress." << std::endl;
                else if (status == bosdyn::api::docking::DockingCommandFeedbackResponse::STATUS_DOCKED)
                {
                    cmd_exec.finished();
                    activity_id_ = nullptr;
                }
                else
                {
                    std::cerr << "Docking state incorrect or unexpected. Docking failed." << std::endl;
                    activity_id_ = nullptr;
                }
            }
        }
    );

    t.detach();
}

bosdyn::api::docking::DockState::DockedStatus Robot::getDockStatus()
{
   bosdyn::client::Result<bosdyn::api::docking::GetDockingStateResponse> docking_state_result;
    {
        std::lock_guard<std::mutex> lock(docking_client_mute);
        if (docking_client_ == nullptr)
        {
            std::cerr << "docking_client_ has been destryed." << std::endl;
            return bosdyn::api::docking::DockState::DOCK_STATUS_UNKNOWN;
        }
    
        docking_state_result = docking_client_->GetDockingState();
    }

    if (!docking_state_result.status)
    {
        std::cerr << docking_state_result.status.DebugString() << std::endl;
        return bosdyn::api::docking::DockState::DOCK_STATUS_UNKNOWN;
    }

    return docking_state_result.response.dock_state().status();        
}

bool Robot::setOdom2RmfTransform()
{
    bosdyn::api::ListWorldObjectRequest req;
    req.add_object_type(::bosdyn::api::WorldObjectType::WORLD_OBJECT_DOCK);

    auto wo_list_result = wo_client_->ListWorldObjects(req);
    if (!wo_list_result.status)
    {
        std::cerr << wo_list_result.status.DebugString() << std::endl;
        return false;
    }

    auto response = wo_list_result.move();

    for (unsigned int i = 0; i < response.world_objects_size(); i++)
    {
        const bosdyn::api::WorldObject& obj = response.world_objects(i);

        std::string frame_name = obj.dock_properties().frame_name_dock();

        if (frame_name == dock_fiducial_frame)
        {
            internal_snapshot = obj.transforms_snapshot();

            /*The dock April Tag is not like an ordinary tag, where the z axis is pointing out the tag surface.
            * Instead, it has the x axis pointing inside the tag surface, with the z axis pointing upwards. As
            * such, the coordinate system located 1.2 m away from the tag, and with the x out of the surface can
            * be defined by just rotating the z axis by 180 degrees.
            */
            bosdyn::api::SE3Pose t_offset;
            auto p = t_offset.mutable_position();
            p->set_x(-1.2);
            p->set_y(0.0);
            p->set_z(0.0);
            
            auto r = t_offset.mutable_rotation();
            r->set_w(0.0);
            r->set_x(0.0);
            r->set_y(0.0);
            r->set_z(-1.0);

            auto frame_tree_edges = bosdyn::api::AddEdgeToFrameTree(
                dock_fiducial_frame,
                charger_offset_frame,
                t_offset,
                &internal_snapshot);

            if (!bosdyn::api::get_a_tform_b(
                internal_snapshot,
                charger_offset_frame,
                bosdyn::api::kVisionFrame,
                &t_chargeroffset_vision))
            {
                std::cerr << "Could not determine the transform from " <<
                    bosdyn::api::kVisionFrame << " to " << charger_offset_frame << std::endl;
                return false;
            }

            if (!bosdyn::api::get_a_tform_b(
                internal_snapshot,
                bosdyn::api::kVisionFrame,
                charger_offset_frame,
                &t_vision_chargeroffset))
            {
                std::cerr << "Could not determine the transform from " <<
                    charger_offset_frame << " to " << bosdyn::api::kVisionFrame << std::endl;
                return false;
            }

            auto p_rmf_charger = t_rmf_chargeroffset.mutable_position();
            p_rmf_charger->set_x(3.5031);
            p_rmf_charger->set_y(-1.8943);
            
            auto r_rmf_charger = t_rmf_chargeroffset.mutable_rotation();
            r_rmf_charger->set_w(0.0);
            r_rmf_charger->set_x(0.0);
            r_rmf_charger->set_y(0.0);
            r_rmf_charger->set_z(-1.0);

            auto q = bosdyn::api::EigenFromApiProto(*r_rmf_charger);
            auto pos = bosdyn::api::EigenFromApiProto(*p_rmf_charger);

            auto q_inv = q.inverse();
            Eigen::Vector3d pos_inv = -q.inverse()._transformVector(pos);

            *t_chargeroffset_rmf.mutable_rotation() = bosdyn::api::EigenToApiProto(q_inv); 
            *t_chargeroffset_rmf.mutable_position() = bosdyn::api::EigenToApiProtoVector(pos_inv); 

            return true;
        }
    }

    std::cerr << "Could not set transform between RMF and odometry." << std::endl;
    
    return false;
}

int32_t Robot::move2SE2Pose(const double &x, const double &y, const double &yaw)
{
    if (getDockStatus() == bosdyn::api::docking::DockState::DOCK_STATUS_DOCKED)
        standUp();

    bosdyn::api::SE3Pose t_rmf_desired;

    auto p = t_rmf_desired.mutable_position();
    p->set_x(x);
    p->set_y(y);
    p->set_z(0);

    auto q = t_rmf_desired.mutable_rotation();
    q->CopyFrom(bosdyn::api::FromYaw(yaw));
    
    bosdyn::api::SE3Pose t_vision_desired = t_vision_chargeroffset * t_chargeroffset_rmf * t_rmf_desired;
    bosdyn::api::SE2Pose target_pose = bosdyn::api::Flatten(t_vision_desired);

    auto cmd = bosdyn::client::TrajectoryCommand(
        target_pose, bosdyn::api::kVisionFrame);
    
    int32_t cmd_id;

    auto send_command_status = sendCommand(cmd, cmd_id);
    if (!send_command_status)
    {
        std::cerr << "Command failed. Could not move to the desired pose." << std::endl;
        return -1;
    }

    return cmd_id;
}

void Robot::navigate(const Destination desired_pose, CommandExecution cmd_exec)
{
    /* This would be an alternative in case the dock finishing request approach doesn't work
    check if the waypoint name is the docking stations'. Case it is, use the dockAndCharge
    method.
    */
    auto cmd_id = move2SE2Pose(
        desired_pose.position().x(),
        desired_pose.position().y(),
        desired_pose.yaw());
    
    if (cmd_id < 0)
        return;

    activity_id_ = cmd_exec.identifier();

    std::thread t(
        [this, cmd_id, cmd_exec, point_name = desired_pose.name()]() mutable -> void
        {
            std::cout << "Navigating" << std::flush;
            while (cmd_exec.okay())
            {
                bosdyn::api::RobotCommandFeedbackRequest feedback_request;
                feedback_request.set_robot_command_id(cmd_id);

                std::shared_future<bosdyn::client::Result<bosdyn::api::RobotCommandFeedbackResponse>> feedback_result;
                {
                    std::lock_guard<std::mutex> lock(cmd_client_mute);
                    if (cmd_client_ == nullptr)
                    {
                        std::cerr << "Error on feedback call." <<
                            " Command client has been destroyed." << std::endl;
                        return;
                    }
                    feedback_result = cmd_client_->RobotCommandFeedbackAsync(feedback_request);
                };

                auto feedback_response = feedback_result.get();
                                
                if (!feedback_response.status)
                {
                    std::cerr << "Error on feedback call." <<
                        " Could not get a feedback response." << std::endl;
                    activity_id_ = nullptr;
                    return;
                }

                auto feedback = feedback_response.move();
                
                auto status = feedback.feedback().synchronized_feedback().mobility_command_feedback().se2_trajectory_feedback().status();

                if (status == bosdyn::api::SE2TrajectoryCommand::Feedback::STATUS_GOING_TO_GOAL ||
                    status == bosdyn::api::SE2TrajectoryCommand::Feedback::STATUS_NEAR_GOAL ||
                    status == bosdyn::api::SE2TrajectoryCommand::Feedback::STATUS_IN_PROGRESS)
                    std::cout << "." << std::flush;
                else if (status == bosdyn::api::SE2TrajectoryCommand::Feedback::STATUS_AT_GOAL)
                {
                    std::cerr << "Navigation successfully accomplished." << std::endl;
                    cmd_exec.finished();
                    activity_id_ = nullptr;

                    if (point_name.compare(charger) == 0)
                        rmfDockAndCharge(cmd_exec);

                    return;
                }
                else
                {
                    std::cerr << "Navigation status unknown or not expected. Navigation failed." << std::endl;
                    activity_id_ = nullptr;
                    return;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
            }
        }
    );
    t.detach();
}

void Robot::stop()
{
    std::cout << "Stop requested." << std::endl;
    
    auto cmd = bosdyn::client::StopCommand();
    
    sendCommand(cmd);
}

std::string Robot::getName()
{
    return name;
}

EasyRobotUpdateHandlePtr& Robot::getRobotHandlePtr()
{
    return robot_handle_;
}

void Robot::robotUpdateThread()
{
    std::cout << "Update thread running." << std::endl;

    while (robot_update_running)
    {
        const std::unique_ptr<RobotState> rmf_state_ = getRmfRobotStates();
        
        if (rmf_state_)
        {        
            if (robot_handle_)
                robot_handle_->update(*rmf_state_, activity_id_);
        }
        // else
        //     std::cerr << "Failed to get states." << std::endl;

        std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }
    return;
}

const std::unique_ptr<RobotState> Robot::getRmfRobotStates()
{
    RobotStateResultType state;    
    {
        std::lock_guard<std::mutex> lock(state_client_mute);
        if (!state_client_)
            return nullptr;
        state = state_client_->GetRobotState();
    }

    if (!state.response.robot_state().has_kinematic_state() || !state.response.robot_state().has_power_state())
        return nullptr;

    const auto& rs_snapshot = state.response.robot_state().kinematic_state().transforms_snapshot();

    bosdyn::api::SE3Pose t_vision_body;

    if (!bosdyn::api::get_a_tform_b(
        rs_snapshot,
        bosdyn::api::kVisionFrame,
        bosdyn::api::kBodyFrame,
        &t_vision_body))
        return nullptr;

    bosdyn::api::SE3Pose t_chargeroffset_body = t_chargeroffset_vision * t_vision_body;
    bosdyn::api::SE3Pose t_rmf_body = t_rmf_chargeroffset * t_chargeroffset_body;
    bosdyn::api::SE2Pose t_rmf_body_flatten = bosdyn::api::Flatten(t_rmf_body);

    const Eigen::Vector3d se2_pose({
        t_rmf_body_flatten.position().x(),
        t_rmf_body_flatten.position().y(),
        t_rmf_body_flatten.angle()
    });
    
    const auto& power_state = state.response.robot_state().power_state();

    return std::make_unique<RobotState>(
        map_name,
        se2_pose,
        power_state.locomotion_charge_percentage().value()/100.0);
}

void Robot::startRobotUpdate()
{
    std::cout << "Starting update thread." << std::endl;

    if (robot_update_running || !state_client_)
    {
        std::cerr << "Failed to start update thread. Or the thread "
            "is already running or state_client_ is nullptr." << std::endl;
        return;
    }
    
    robot_update_running = true;
    robot_update_thread = std::thread(std::bind(&Robot::robotUpdateThread, this));
}

void Robot::quit()
{
    std::cerr << "Quit requested." << std::endl;

    robot_update_running = false;
    if (robot_update_thread.joinable())
        robot_update_thread.join();
    
    powerOff();
    
    estop_keep_alive_->StopKeepAliveThread();
    auto endpoint_degerister_status = estop_endpoint_->Deregister();
    if (!endpoint_degerister_status)
        std::cerr << "Could not deregister estop_endpoint: "<< endpoint_degerister_status.DebugString() << std::endl;

    auto return_lease_status = returnBodyLease();
    if (!return_lease_status)
        std::cerr << "Could not return body lease: "<< return_lease_status.DebugString() << std::endl;
}

Robot::~Robot()
{

}
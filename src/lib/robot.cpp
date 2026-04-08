#include <bosdyn/api/lease.pb.h>
#include <bosdyn/client/docking/docking_client.h>
#include <bosdyn/client/robot_command/robot_command_builder.h>
#include <bosdyn/client/service_client/result.h>
#include <fleet_adapter/robot.hpp>
#include <iostream>
#include <chrono>
#include <string>
#include <thread>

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
    charger = param.charger_name;
    map_name = param.initial_map_name;

    node_ = n_;

    auto status = spotSetup(param.host_ip, param.username, param.password);
    if (!status)
        return false;

    status = powerOn();
    if (!status)
        return false;

    standUp();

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
    if (!estop_client_result)
        return estop_client_result.status.Chain("Could not create the E-Stop client.");
    estop_client_ = estop_client_result.move();
    
    std::cout << "Robot E-Stop client created." << std::endl;

    auto lease_client_result = robot_->EnsureServiceClient<bosdyn::client::LeaseClient>(bosdyn::client::LeaseClient::GetDefaultServiceName());
    if (!lease_client_result)
        return lease_client_result.status.Chain("Could not create the lease client.");
    lease_client_ = lease_client_result.move();

    std::cout << "Robot lease client created." << std::endl;

    auto docking_client_result = robot_->EnsureServiceClient<bosdyn::client::DockingClient>(bosdyn::client::DockingClient::GetDefaultServiceName());
    if (!docking_client_result)
        return docking_client_result.status.Chain("Could not create the docking client.");
    docking_client_ = docking_client_result.move();

    std::cout << "Robot docking client created." << std::endl;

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
        unique_endpoint_name, std::chrono::seconds(5));

    auto simple_setup_result = estop_endpoint_->ForceSimpleSetup();
    if (!simple_setup_result)
        return simple_setup_result.Chain("Could not force EStop endpoint simple setup.");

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
        {
            auto status = lease_result.response.status();

            if (status == ::bosdyn::api::TakeLeaseResponse_Status::TakeLeaseResponse_Status_STATUS_OK)
                break;
            
            std::cerr << lease_result.status.DebugString() << std::endl;
            
            if (count > 4)
                return lease_result.status.Chain("Could not take body lease after.");
            count++;
            
            std::cerr << "Could not take body lease. Will retry in 500 ms." << std::endl;
            std::this_thread::sleep_for(std::chrono::milliseconds(500));
        }
        else
            break;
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
    auto cmd_response = [this, &cmd]() -> auto
    {
        std::lock_guard<std::mutex> lock(cmd_client_mute);
        return cmd_client_->RobotCommandAsync(cmd,
            nullptr, 
            timesync_endpoint_,
            std::chrono::system_clock::now() + std::chrono::seconds(10));
    }();

    if (!cmd_response.get().status)
        return cmd_response.get().status.Chain("Error on command call.");

    cmd_id = cmd_response.get().response.robot_command_id();

    return bosdyn::common::Status(bosdyn::client::SDKErrorCode::Success);
}

int32_t Robot::sendCommand(bosdyn::api::RobotCommand &cmd,
    bosdyn::common::TimePoint end_time)
{
    auto cmd_response = [this, &cmd]() -> auto
    {
        std::lock_guard<std::mutex> lock(cmd_client_mute);
        return cmd_client_->RobotCommandAsync(cmd,
            nullptr, 
            timesync_endpoint_,
            std::chrono::system_clock::now() + std::chrono::seconds(10));
    }();

    if (!cmd_response.get().status)
    {
        std::cerr << cmd_response.get().status.DebugString() << std::endl;
        return -1;
    }        

    return cmd_response.get().response.robot_command_id();
}

void Robot::standUp()
{
    std::cout << "Stand requested." << std::endl;

    auto cmd = bosdyn::client::StandCommand();

    sendCommand(cmd);    
}

int32_t Robot::dockAndCharge()
{
    std::cout << "Sit down requested." << std::endl;

    auto docking_req_response = docking_client_->DockingCommandBuilder(521,
        std::chrono::system_clock::now() + std::chrono::seconds(10),
        timesync_endpoint_);
    if (!docking_req_response)
    {
        std::cerr << docking_req_response.status.DebugString() << std::endl;
        return -1;
    }

    auto docking_req = docking_req_response.move();
    
    auto dock_result = [this, &docking_req]()
    {
        return docking_client_->DockingCommandAsync(docking_req);
    }();

    if (!dock_result.get().status)
    {
       std::cerr << dock_result.get().status.DebugString() << std::endl;
       return -1;
    }
    
    return dock_result.get().response.docking_command_id();
}

bool Robot::setOdom2RmfTransform()
{
    return true;
}

int32_t Robot::move2SE2Pose(const double &x, const double &y, const double &yaw)
{
    bosdyn::api::SE2Pose target_pose;
    target_pose.set_angle(yaw);

    bosdyn::api::Vec2* p = target_pose.mutable_position();
    p->set_x(x);
    p->set_y(y);
    
    auto cmd = bosdyn::client::TrajectoryCommand(
        target_pose,
        bosdyn::api::kVisionFrame);
    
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
    auto cmd_id = move2SE2Pose(
        desired_pose.position().x(),
        desired_pose.position().y(),
        desired_pose.yaw());
    
    if (cmd_id < 0)
        return;

    activity_id_ = cmd_exec.identifier();

    std::thread t(
        [cmd_id, &cmd_client_ = cmd_client_, cmd_exec, &cmd_client_mute = cmd_client_mute]() mutable -> void
        {
            while (cmd_exec.okay())
            {
                bosdyn::api::RobotCommandFeedbackRequest feedback_request;
                feedback_request.set_robot_command_id(cmd_id);
                
                auto feedback_result = [&cmd_client_ = cmd_client_, &feedback_request, &cmd_client_mute = cmd_client_mute]() -> auto
                {
                    std::lock_guard<std::mutex> lock(cmd_client_mute);
                    return cmd_client_->RobotCommandFeedbackAsync(feedback_request);
                }().get();
                                
                if (!feedback_result.status)
                {
                    std::cerr << "Error on feedback call." <<
                        " Could not get a feedback response." << std::endl;
                    cmd_exec.finished();
                    return;
                }

                auto feedback = feedback_result.move();
                
                auto status = feedback.feedback().synchronized_feedback().mobility_command_feedback().se2_trajectory_feedback().status();

                if (status == bosdyn::api::SE2TrajectoryCommand::Feedback::STATUS_GOING_TO_GOAL ||
                    status == bosdyn::api::SE2TrajectoryCommand::Feedback::STATUS_NEAR_GOAL)
                    std::cout << "Navigation in progress..." << std::endl;
                else if (status == bosdyn::api::SE2TrajectoryCommand::Feedback::STATUS_AT_GOAL)
                {
                    std::cerr << "Navigation successfully accomplished." << std::endl;
                    cmd_exec.finished();
                    return;
                }
                else
                {
                    std::cerr << "Navigation status unknown or not expected. Navigation failed." << std::endl;
                    cmd_exec.finished();
                    return;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(200));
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
            // else
            //     std::cerr << "Trying to use robot_handle_ while its null." << std::endl;
        }
        else
            std::cerr << "Failed to get states." << std::endl;

        std::this_thread::sleep_for(std::chrono::milliseconds(100));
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

    const auto& transform_snapshot = state.response.robot_state().kinematic_state().transforms_snapshot();
    bosdyn::api::SE2Pose t_odom_body;
    
    if (!bosdyn::api::get_a_tform_b(transform_snapshot,
        bosdyn::api::kVisionFrame,
        bosdyn::api::kBodyFrame,
        &t_odom_body))
        return nullptr;
    
    const Eigen::Vector3d se2_pose({
        t_odom_body.position().x(),
        t_odom_body.position().y(),
        t_odom_body.angle()
    });
    
    const auto& power_state = state.response.robot_state().power_state();

    // std::cerr << se2_pose.transpose() << "\n";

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

Robot::~Robot()
{
    if (robot_update_thread.joinable())
    {
        robot_update_running = false;
        robot_update_thread.join();
    }
}
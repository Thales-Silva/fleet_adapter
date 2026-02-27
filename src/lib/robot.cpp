#include <fleet_adapter/robot.hpp>

using bosdyn::client::CreateStandardSDK;
using bosdyn::client::RobotStateResultType;

using namespace fleet_adapter;

Robot::Robot() :
    odom_rcv(false),
    robot_update_running(false),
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

  auto robot_state_client_resp =
      robot_->EnsureServiceClient<bosdyn::client::RobotStateClient>();
  if (!robot_state_client_resp)
    return robot_state_client_resp.status.Chain(
        "Could not create the robot state client.");
  robot_state_client_ = robot_state_client_resp.response;

  std::cout << "Interface with robot on host_ip " << host_ip
            << " created and authenticated." << std::endl;

  return {bosdyn::client::SDKErrorCode::Success};
}

bool Robot::setOdom2RmfTransform()
{
    return true;
}

void Robot::navigate(Destination &desired_pose, CommandExecution &cmd_exec)
{
    
}

void Robot::stop()
{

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
    while (robot_update_running)
    {
        const std::unique_ptr<RobotState> rmf_state_ = getRmfRobotStates();
        
        if (rmf_state_)
        {        
            if (robot_handle_)
                robot_handle_->update(*rmf_state_, activity_id_);
            else
                std::cerr << "Trying to use robot_handle_ while its null." << std::endl;
        }
        else
            std::cerr << "Failed to get robot states." << std::endl;

        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    return;
}

const std::unique_ptr<RobotState> Robot::getRmfRobotStates()
{
    RobotStateResultType state;    
    {
        std::lock_guard<std::mutex> lock(robot_state_client_mute);
        if (!robot_state_client_)
            return nullptr;
        state = robot_state_client_->GetRobotState();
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

    const Eigen::Vector3d se2_pose({t_odom_body.position().x(),
        t_odom_body.position().y(),
        t_odom_body.angle()
    });
    
    const auto& power_state = state.response.robot_state().power_state();

    std::cerr << se2_pose.transpose() << "\n";

    return std::make_unique<RobotState>(map_name, se2_pose,
        power_state.locomotion_charge_percentage().value()/100.0);
}

void Robot::startRobotUpdate()
{
    if (robot_update_running || !robot_state_client_)
    {
        std::cerr << "Failed to start robot update thread. Or the thread "
            "is already running or robot_state_client_ is nullptr." << std::endl;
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
#include <cassert>
#include <fleet_adapter/fleet_adapter.hpp>
#include <rclcpp/executors.hpp>
#include <rclcpp/logging.hpp>

using namespace fleet_adapter;

std::shared_ptr<FleetAdapter> FleetAdapter::create()
{
    auto instance = std::shared_ptr<FleetAdapter>(new FleetAdapter());
    instance->initialize();
    return instance;
}

void FleetAdapter::initialize()
{
    data_ = std::make_shared<fleet_adapter::Data>();
    
    data_->adapter_ = Adapter::make("fleet_adapter");
    data_->node_ = std::make_shared<rclcpp::Node>("robot_manager");
    data_->adapter_->start();

    RCLCPP_INFO(data_->node_->get_logger(), "Fleet adapter bringup.");

    data_->threads.push_back(std::thread( 
        [n = data_->node_]() -> void
        {
            rclcpp::spin(n);
        }
    ));

    std::string fleet_config_path = data_->node_->declare_parameter<std::string>("fleet_config_path", std::string(""));
    
    if (fleet_config_path.empty())
        exit_with_exception("[ ERROR] No parameter fleet_config_path wasn't found in launch file.");

    std::string nav_graph_path = data_->node_->declare_parameter<std::string>("nav_graph_path", std::string(""));
    
    if (nav_graph_path.empty())
        exit_with_exception("[ ERROR] No parameter nav_graph_path wasn't found in launch file.");

    std::cerr << "Antes do from_config_files" << std::endl;

    std::string server_uri = data_->node_->declare_parameter<std::string>("server_uri", std::string(""));
    auto config = server_uri.empty() ? EasyFullControl::FleetConfiguration::from_config_files(fleet_config_path, nav_graph_path) :
        EasyFullControl::FleetConfiguration::from_config_files(fleet_config_path, nav_graph_path, server_uri); 
    
    std::cerr << "Depois do from_config_files" << std::endl;
    
    if (!config.has_value())
        exit_with_exception("[ ERROR] Failed to load fleet_config_path and/or nav_graph_path.");

    RCLCPP_INFO(data_->node_->get_logger(), "Configuring fleet [%s].", data_->fleet_name.c_str());
    
    data_->fleet_name = config->fleet_name();
    if (data_->fleet_name.empty())
        exit_with_exception("[ ERROR] No parameter fleet_name wasn't found in configuration file.");

    data_->fleet_handle_ = data_->adapter_->add_easy_fleet(config.value());

    YAML::Node node = YAML::LoadFile(fleet_config_path);

    robot_update_period = 0.1;

    if (!node["rmf_fleet"])
        exit_with_exception("[ ERROR] Malformed configuration file: rmf_fleet parameter is missing.");

    if (node["rmf_fleet"]["robot_state_update_frequency"].IsDefined())
        robot_update_period = 1 / node["rmf_fleet"]["robot_state_update_frequency"].as<double>();
    else
        RCLCPP_WARN(data_->node_->get_logger(), "robot_state_update_frequency not found on configuration file. Using 10 Hz.");

    auto robots = node["rmf_fleet"]["robots"];

    if (robots.IsDefined())
    {
        for (auto i = robots.begin(); i != robots.end(); i++)
        {
            auto robot_i = i->second;
            
            RobotInitParameters params;
            params.robot_name = i->first.as<std::string>();
            
            /* These are optional parameters */
            params.robot_ns = robot_i["namespace"].IsDefined() ? robot_i["namespace"].as<std::string>() : "";
            params.host_ip = robot_i["host_ip"].IsDefined() ? robot_i["host_ip"].as<std::string>() : "";
            params.username = robot_i["username"].IsDefined() ? robot_i["username"].as<std::string>() : "";
            params.password = robot_i["password"].IsDefined() ? robot_i["password"].as<std::string>() : "";

            /* These are essential parameters */
            params.initial_map_name = robot_i["initial_map"].as<std::string>();
            params.charger_name = robot_i["charger"].as<std::string>();
            
            robot_init_params.push_back(params);
        }
    }
    else
        exit_with_exception("[ ERROR] Parameter rmf_fleet.robots wasn't found in configuration file.");

    auto rmf_yaml = node["rmf_fleet"]["reference_coordinates"]["L1"]["rmf"];
    auto odom_yaml = node["rmf_fleet"]["reference_coordinates"]["L1"]["robot"];
    
    if (rmf_yaml.IsDefined())
        rmf_pts = rmf_yaml.as<std::vector<std::vector<double>>>();

    if (odom_yaml.IsDefined())
        odom_pts = odom_yaml.as<std::vector<std::vector<double>>>();    

    RCLCPP_INFO(data_->node_->get_logger(), "Adding robots to the fleet.");

    addRobots();
}

void FleetAdapter::addRobots()
{    
    auto add_robot = [this, data = data_](
        const RobotInitParameters param,
        rclcpp::Node::SharedPtr n_,
        std::vector<std::vector<double>> rmf_points,
        std::vector<std::vector<double>> odom_points) -> void
    {
        auto robot = std::make_shared<Robot>();
        std::weak_ptr<Robot> weak_robot = robot;

        if (!robot->initialize(param, n_))
        {
            RCLCPP_ERROR(data->node_->get_logger(), "Failed to initialize."
                " Robot [%s] could not be added to the fleet.", param.robot_name.c_str());
            return;
        }

        RobotCallbacks robot_cbs(
            [weak_robot](auto dest, auto cmd_execution) -> void
            {
                if (auto r = weak_robot.lock())
                    r->navigate(dest, cmd_execution);
            },
            [weak_robot](RobotUpdateHandle::ConstActivityIdentifierPtr id_) -> void
            {
                if (auto r = weak_robot.lock())
                    r->stop();
            },
            [weak_robot](
                const std::string& category,
                const nlohmann::json& description,
                RobotUpdateHandle::ActionExecution execution) -> void
            {
                // if (category.compare("dock") == 0)
                //     if (auto r = weak_robot.lock())
                //         r->rmfDockAndCharge(execution);
            }
        );

        if (!robot->setOdom2RmfTransform())
        {
            RCLCPP_ERROR(data->node_->get_logger(), "Failed to set a transform between "
                "odometry and RMF coordinate frames. "
                "Robot [%s] could not be added to the fleet.", param.robot_name.c_str());
            return;
        }

        const auto state = robot->getRmfRobotStates();

        RCLCPP_INFO(data->node_->get_logger(), "Adding robot [%s] to the map [%s] with intial pose x: %f, y: %f, phi: %f.",
            param.robot_name.c_str(),
            state->map().c_str(),
            state->position().x(),
            state->position().y(),
            state->position().z());
            
        RobotConfiguration robot_config(
            std::vector<std::string>(1, param.charger_name),
            false,
            0.3,
            0.3);
        
        {
            std::lock_guard<std::mutex> lock(add_robot_mute);
            robot->getRobotHandlePtr() = data->fleet_handle_->add_robot(
                robot->getName(),
                *state,
                robot_config,
                robot_cbs);
        }
        
        {
            std::lock_guard<std::mutex> lock(unordered_mute);
            auto insertion = data->robots.insert({param.robot_name, nullptr});
            insertion.first->second = std::move(robot);
        }
        
    };

    for (size_t i = 0; i != robot_init_params.size(); i++)
        data_->threads.push_back(
            std::thread(
                add_robot,
                robot_init_params[i],
                data_->node_,
                rmf_pts,
                odom_pts));
}

void FleetAdapter::run()
{
    data_->adapter_->wait();
}

void FleetAdapter::quit()
{
    RCLCPP_WARN(data_->node_->get_logger(), "Fleet adapter is shutting down!");

    if (data_)
    {
        data_->adapter_->stop();
        
        for (auto& r: data_->robots)
            r.second->quit();

        for (auto& t : data_->threads) 
            if (t.joinable()) 
                t.join();
    }
}

FleetAdapter::FleetAdapter()
{

}

FleetAdapter::~FleetAdapter()
{
    
}
#ifndef FLEET_ADAPTER_HPP
#define FLEET_ADAPTER_HPP

#include <memory>

#include <mutex>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include <rmf_fleet_adapter/agv/EasyFullControl.hpp>

#include <fleet_adapter/definitions.hpp>
#include <fleet_adapter/robot.hpp>
#include <fleet_adapter/data.hpp>

#include <vector>
#include <yaml-cpp/yaml.h>

namespace fleet_adapter
{
    class FleetAdapter : public std::enable_shared_from_this<FleetAdapter>
    {
        private:
            std::vector<RobotInitParameters> robot_init_params;
            std::vector<std::vector<double>> rmf_pts;
            std::vector<std::vector<double>> odom_pts;

            double robot_update_period;

            std::mutex add_robot_mute;
            std::mutex unordered_mute;

            FleetAdapter();
            std::shared_ptr<fleet_adapter::Data> data_;
            void initialize();

        public:
            ~FleetAdapter();
            static std::shared_ptr<FleetAdapter> create();    
            void addRobots();
            void run();
            void quit();
    };
}

#endif
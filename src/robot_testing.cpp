#include "fleet_adapter/definitions.hpp"
#include <fleet_adapter/robot.hpp>

#include <csignal>
#include <condition_variable>
#include <mutex>

std::condition_variable cv;
std::mutex m;
bool shutdown_requested = false;

void signal_handler(int)
{
    std::lock_guard<std::mutex> lock(m);
    shutdown_requested = true;
    cv.notify_one();
}

int main(int argc, char* argv[])
{
    fleet_adapter::RobotInitParameters param;
    param.host_ip = "192.168.80.3";
    param.username = "admin";
    param.password = "spotadmin2017";

    fleet_adapter::Robot robot;
    robot.initialize(param, nullptr);

    // robot.navigate(Destination &desired_pose, CommandExecution &cmd_exec)
    robot.move2SE2Pose(1.0, 0.0, 0.0);

    std::unique_lock<std::mutex> lock(m);
    cv.wait(lock, [] { return shutdown_requested; });

    return 0;
}
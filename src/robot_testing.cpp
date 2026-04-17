#include "fleet_adapter/definitions.hpp"
#include <chrono>
#include <fleet_adapter/robot.hpp>

#include <csignal>
#include <condition_variable>
#include <mutex>
#include <thread>

std::condition_variable cv;
std::mutex m;
bool shutdown_requested = false;
fleet_adapter::Robot* r;

void signal_handler(int)
{
    shutdown_requested = true;

    std::lock_guard<std::mutex> lock(m);
    cv.notify_one();
}

int main(int argc, char* argv[])
{
    std::signal(SIGINT, signal_handler);

    fleet_adapter::RobotInitParameters param;
    param.host_ip = "192.168.80.3";
    param.username = "admin";
    param.password = "spotadmin2017";

    fleet_adapter::Robot robot;
    
    if ( robot.initialize(param, nullptr) )
    {
        if ( robot.setOdom2RmfTransform() )
            robot.startRobotUpdate();
    }        

    r = &robot;
    
    std::unique_lock<std::mutex> lock(m);
    cv.wait(lock, [] { 
        return shutdown_requested;
    });

    if ( r != nullptr )
        r->quit();

    return 0;
}
#include <fleet_adapter/fleet_adapter.hpp>

#include <csignal>
#include <condition_variable>

#include <memory>
#include <mutex>
#include <rclcpp/utilities.hpp>
#include <thread>

std::condition_variable cv;
std::mutex cv_mute;

std::shared_ptr<fleet_adapter::FleetAdapter> fleet_adapter_;
bool shutdown_requested = false;

void signal_handler(int)
{
    shutdown_requested = true;

    std::lock_guard<std::mutex> lock(cv_mute);
    cv.notify_all();
}

int main(int argc, char* argv[])
{
    std::signal(SIGINT, signal_handler);

    rclcpp::init(argc, argv);

    auto fleet_adapter = fleet_adapter::FleetAdapter::create();

    std::thread t([&]{
        fleet_adapter->run();
    });

    {
        std::unique_lock<std::mutex> lock(cv_mute);
        cv.wait(lock, []() -> bool
        {
            return shutdown_requested;;
        });
    }

    fleet_adapter->quit();
    
    if (t.joinable())
        t.join();

    return 0;
}
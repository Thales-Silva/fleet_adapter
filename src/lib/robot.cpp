#include <fleet_adapter/robot.hpp>

using namespace fleet_adapter;

Robot::Robot() :
    odom_rcv(false),
    robot_update_running(false),
    t_map_odom_running(false),
    name(""),
    charger(""),
    map_name(""),
    t_rmf_map(tf2::Transform::getIdentity()),
    battery_soc(0.99)
{

}

bool Robot::initialize(const std::string& robot_ns,
    const std::string& robot_name,
    const std::string& charger_name,
    const std::string& initial_map_name,
    rclcpp::Node::SharedPtr n_)
{
    name = robot_name;
    ns = robot_ns;
    charger = charger_name;
    map_name = initial_map_name;
    node_ = n_;

    std::string action_client_str = ns.empty() ? "/navigate_to_pose" : "/" + ns + "/navigate_to_pose";
    nav2_client_ = rclcpp_action::create_client<NavigateToPose>(node_, action_client_str);

    RCLCPP_INFO(node_->get_logger(), "Blocking this thread until Nav2 action server of robot [%s] is up.", name.c_str());
    
    if (!nav2_client_->wait_for_action_server(std::chrono::milliseconds(5000)))
    {
        RCLCPP_ERROR(node_->get_logger(), "Robot [%s] initialization failed. " 
            "Nav2 action server wasn't found after 5 seconds.", name.c_str());
        return false;
    }

    robot_state_ = std::make_shared<RobotState>(map_name, Eigen::Vector3d::Zero(), battery_soc);

    map_frame = "map";
    odom_frame = "odom";

    if (!ns.empty())
    {
        map_frame = ns + "/map";
        odom_frame = ns + "/odom";
    }

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    return true;
}

bool Robot::setOdom2RmfTransform()
{
    geometry_msgs::msg::TransformStamped t;
    try
    {
        t = tf_buffer_->lookupTransform(map_frame, odom_frame,
            tf2::TimePointZero, tf2::durationFromSec(5));
    }
    catch (const tf2::TransformException & ex)
    {
        RCLCPP_ERROR(node_->get_logger(), "Could not transform odom to map after 5 seconds: %s", ex.what());
        return false;
    }

    std::lock_guard<std::mutex> lock(t_map_odom_mute);
    tf2::fromMsg(t.transform, t_map_odom);

    return true;
}

void Robot::startOdom2RmfThread()
{
    if (!t_map_odom_thread.joinable())
    {
        t_map_odom_running = true;
        t_map_odom_thread = std::thread([&]() -> void
        {
            while (t_map_odom_running)
                setOdom2RmfTransform();
        });
    }
}

void Robot::navigate(Destination &desired_pose, CommandExecution &cmd_exec)
{
    tf2::Quaternion q_rmf;
    q_rmf.setRPY(0.0, 0.0, desired_pose.yaw());

    tf2::Vector3 p_rmf(desired_pose.position().x(),
        desired_pose.position().y(),
        0);
    
    tf2::Transform t_rmf_d = t_rmf_map * tf2::Transform(q_rmf, p_rmf);

    NavigateToPose::Goal goal = NavigateToPose::Goal();
    goal.pose.header.frame_id = "map";
    goal.pose.header.stamp = node_->get_clock()->now();
    tf2::toMsg(t_rmf_d, goal.pose.pose);

    auto goal_options = NavigateToPoseClient::SendGoalOptions();

    goal_options.goal_response_callback =
    [this, cmd_exec](const NavGoalHandle::SharedPtr &handle_) -> void
    {
        if (!handle_)
            RCLCPP_ERROR(node_->get_logger(),
            "Navigation goal was rejected by server on robot [%s]", name.c_str());
        else
        {
            RCLCPP_INFO(node_->get_logger(),
            "Navigation goal was accepted by server on robot [%s]", name.c_str());

            nav_goal_handle_ = handle_;
            cmd_exec_ = std::make_shared<CommandExecution>(cmd_exec);
            activity_id_ = cmd_exec.identifier();
        }
    };

    goal_options.result_callback =
    [this](const NavGoalHandle::WrappedResult &result) -> void
    {
        switch (result.code)
        {
            case rclcpp_action::ResultCode::SUCCEEDED:
            {
                RCLCPP_WARN(node_->get_logger(),
                    "Navigation goal succeeded for robot %s.", name.c_str());
                cmd_exec_->finished();
                break;
            }

            case rclcpp_action::ResultCode::ABORTED:
                RCLCPP_ERROR(node_->get_logger(),
                    "Navigation goal aborted for robot %s.", name.c_str());
                cmd_exec_->finished();
                break;

            case rclcpp_action::ResultCode::CANCELED:
                RCLCPP_ERROR(node_->get_logger(),
                    "Navigation goal canceled for robot %s.", name.c_str());
                cmd_exec_->finished();
                break;
            
            default:
                RCLCPP_ERROR(node_->get_logger(), "Unknown result code.");
                break;
        }
        cmd_exec_.reset();   
    };

    nav2_client_->async_send_goal(goal, goal_options);
}

void Robot::stop()
{
    {
        std::lock_guard<std::mutex> lock(nav_goal_handle_mute);
        if (nav_goal_handle_)
        {
            RCLCPP_WARN(node_->get_logger(), "navigate action canceled.");
            nav2_client_->async_cancel_goal(nav_goal_handle_);
            nav_goal_handle_.reset();
        }
    }
}

void Robot::lookupTarget(ActionExecution &execution, tf2::Vector3 target_position,
    tf2::Vector3 target_ypr, double dist)
{
    // RCLCPP_INFO(node_->get_logger(), "LookupTarget action recieved.");
    
    // if (!lookuptarget_client_)
    // {
    //     execution.error("LookupTarget action server is down. "
    //         "Robot cannot execute this task.");
    //     return;
    // }

    // tf2::Quaternion q;
    // q.setEuler(target_ypr[0], target_ypr[1], target_ypr[2]);

    // tf2::Matrix3x3 m_d(q);
    // tf2::Vector3 x_d = m_d.getColumn(0);
    // tf2::Vector3 z_d = m_d.getColumn(2);
    
    // target_position += dist * x_d;
    // x_d = -x_d;

    // tf2::Vector3 y_d = z_d.cross(x_d);
    
    // m_d = tf2::Matrix3x3(x_d.x(), y_d.x(), z_d.x(),
    //     x_d.y(), y_d.y(), z_d.y(),
    //     x_d.z(), y_d.z(), z_d.z());

    /* @info At this point, t_d is the homogeneous matrix transform from the desired pose to
    * rmf i.e., t_rmf_d. We proceed to calculate t_robot_d = t_rmf_robot.inverse() * t_map_d
    */
    
    // tf2::Transform t_d(m_d, x_d);
    // {
    //     std::lock_guard<std::mutex> lock(t_rmf_robot_mute);
    //     t_d = t_rmf_robot.inverse() * t_d;
    // }

    // rosi_msgs::action::LookupTarget::Goal goal = rosi_msgs::action::LookupTarget::Goal();
    // goal.target.header.stamp = node_->now();
    // goal.target.header.frame_id = "map";
    // tf2::toMsg(t_d, goal.target.pose);

    // auto goal_options = LookupTargetClient::SendGoalOptions();

    // goal_options.goal_response_callback =
    // [this, execution](const LookupTargetGoalHandle::SharedPtr &handle_) -> void
    // {
    //     if (!handle_)
    //         RCLCPP_ERROR(node_->get_logger(),
    //         "LookupTarget goal was rejected by the robot [%s]", name.c_str());
    //     else
    //     {
    //         RCLCPP_INFO(node_->get_logger(),
    //         "LookupTarget goal was accepted by the robot [%s]", name.c_str());

    //         lookuptarget_goal_handle_ = handle_;
    //         action_exec_ = std::make_shared<ActionExecution>(execution);
    //         activity_id_ = execution.identifier();
    //     }
    // };

    // goal_options.result_callback =
    // [this](const LookupTargetGoalHandle::WrappedResult &result) -> void
    // {
    //     switch (result.code)
    //     {
    //         case rclcpp_action::ResultCode::SUCCEEDED:
    //         {
    //             RCLCPP_WARN(node_->get_logger(),
    //                 "LookupTarget goal succeeded for robot %s.", name.c_str());
    //             action_exec_->finished();
    //             break;
    //         }

    //         case rclcpp_action::ResultCode::ABORTED:
    //             RCLCPP_ERROR(node_->get_logger(),
    //                 "LookupTarget goal aborted for robot %s.", name.c_str());
    //             action_exec_->error("Activity was aborted.");
    //             break;

    //         case rclcpp_action::ResultCode::CANCELED:
    //             RCLCPP_ERROR(node_->get_logger(),
    //                 "LookupTarget goal canceled for robot %s.", name.c_str());
    //             action_exec_->error("Activity was canceled.");
    //             break;
            
    //         default:
    //             RCLCPP_ERROR(node_->get_logger(), "Unknown result code.");
    //             break;
    //     }
    //     action_exec_.reset();
    // };
}

RobotState Robot::getState()
{
    std::lock_guard<std::mutex> lock(robot_state_mute);
    return *robot_state_;
}

std::string Robot::getName()
{
    return name;
}

EasyRobotUpdateHandlePtr& Robot::getRobotHandlePtr()
{
    return robot_handle_;
}

bool Robot::startOdometrySubscriber()
{
    std::string odom_topic_str = ns.empty() ? "/odom" : "/" + ns + "/odom";
    odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(odom_topic_str, rclcpp::QoS(5),
        std::bind(&Robot::odometryCallback, this, std::placeholders::_1));
    
    std::unique_lock<std::mutex> lock(odom_cv_mute);
    bool success = odom_cv.wait_for(lock, std::chrono::seconds(5), [this]() -> bool
    {
        return odom_rcv;
    });

    if (!success)
    {
        RCLCPP_WARN(node_->get_logger(), "Timeout waiting for first odometry message.");
        return false;
    }

    return true;
}

void Robot::odometryCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
    tf2::Quaternion q_odom_robot(msg->pose.pose.orientation.x,
        msg->pose.pose.orientation.y,
        msg->pose.pose.orientation.z,
        msg->pose.pose.orientation.w);

    tf2::Vector3 p_odom_robot(msg->pose.pose.position.x,
        msg->pose.pose.position.y,
        msg->pose.pose.position.z);
    
    tf2::Transform t_map_odom_cpy;
    {
        std::lock_guard<std::mutex> lock(t_map_odom_mute);
        t_map_odom_cpy = t_map_odom;
    }

    tf2::Transform t_rmf_robot_cpy = t_rmf_map * t_map_odom_cpy * tf2::Transform(q_odom_robot, p_odom_robot);
    {
        std::lock_guard<std::mutex> lock(t_rmf_robot_mute);
        t_rmf_robot = t_rmf_robot_cpy;
    }
    
    double roll, pitch, yaw;
    tf2::Matrix3x3(t_rmf_robot_cpy.getRotation()).getRPY(roll, pitch, yaw);
    {
        std::lock_guard<std::mutex> lock(robot_state_mute);
        robot_state_->set_position(Eigen::Vector3d({t_rmf_robot_cpy.getOrigin()[0],
            t_rmf_robot_cpy.getOrigin()[1],
            yaw}));
    }

    {
        std::lock_guard<std::mutex> lock(odom_cv_mute);
        if (!odom_rcv)
        {
            odom_rcv = true;
            odom_cv.notify_all();
        }
    }
}

void Robot::robotUpdateThread()
{
    while (robot_update_running && rclcpp::ok())
    {
        if (robot_handle_)
        {
            std::lock_guard<std::mutex> lock(robot_state_mute);
            robot_handle_->update(*robot_state_, activity_id_);
        }
        else
            RCLCPP_ERROR(node_->get_logger(), "Trying to use robot_handle_ while its null.");
        
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    return;
}

void Robot::startRobotUpdate()
{
    if (!robot_update_thread.joinable())
    {
        robot_update_running = true;
        robot_update_thread = std::thread(std::bind(&Robot::robotUpdateThread, this));
    }
}

Robot::~Robot()
{
    if (t_map_odom_thread.joinable())
    {
        t_map_odom_running = false;
        t_map_odom_thread.join();
    }

    if (robot_update_thread.joinable())
    {
        robot_update_running = false;
        robot_update_thread.join();
    }
}
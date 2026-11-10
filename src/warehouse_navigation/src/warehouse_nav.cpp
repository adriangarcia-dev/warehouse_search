#include <rclcpp/rclcpp.hpp> 
#include <navigation/navigation.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <vector>

class WarehouseNav : public rclcpp::Node {
    
public:
    WarehouseNav() : Node("warehousenav") {
        // Create the navigator (debug on, verbose off)
        nav = std::make_shared<Navigator>(true, false);

        //Hardcoded test waypoints for now (haven't tested them yet)
        waypoints.push_back(makePose(0.0, 0.0, 0.0));
        waypoints.push_back(makePose(5.0, 0.0, 0.0));
        waypoints.push_back(makePose(5.0, 5.0, 1.57));
    }
    void run(){
        // 1. Tell ACML where the robot starts; must match with spawn pose
        
        // BES: Had issues with the setinitpose, where it would 'hangup' on waiting for the pose; after some light research, perhaps Gazebo intros the init pose without us specifiying (?)  

        // nav->SetInitialPose(makePose(0.0, 0.0, 0.0)); // double check this is where it actually spawns; will break if not correct

        // 2. Wait till Nav2 fully boots up
        nav->WaitUntilNav2Active();

        // 3. Visit each waypoint and check how each drive ended
        for (size_t i = 0; i < waypoints.size(); i++) {
            RCLCPP_INFO(nav->get_logger(), "Going to waypoint %zu", i);
            
            // 3.1 Returns false if Nav2 rejects point before trying
            if (!nav->GoToPose(waypoints[i])) {
                RCLCPP_ERROR(nav->get_logger(), "Failed to reach waypoint %zu", i);
                continue;
            }

            // 3.2 Detect people on the route to waypoint (optional but free data on the way to a waypoint)
            while (!nav->IsTaskComplete()) {
            }
            
            // 3.3 (Result; what happened)
            switch (nav->GetResult()) {
            case rclcpp_action::ResultCode::SUCCEEDED:
                RCLCPP_INFO(nav->get_logger(), "Reached waypoint %zu", i);
                // code for spinning and scanning people
                break;

                case rclcpp_action::ResultCode::ABORTED:
                // couldn't get to the waypoint (e.g inside of a shelf or wall)

                RCLCPP_WARN(nav->get_logger(), "Waypoint %zu ABORTED (blocked?)", i);
                // code for handling the aborted waypoint (e.g alternate routes, etc.)
                break;

                case rclcpp_action::ResultCode::CANCELED:
                RCLCPP_WARN(nav->get_logger(), "Waypoint %zu CANCELED", i);
                break;
                
                default:
                RCLCPP_WARN(nav->get_logger(), "Waypoint %zu ended with unknown result", i);
                break;
            }
            
        }
        RCLCPP_INFO(nav->get_logger(), "Done visiting all waypoints");
    }
private:
    // Build a Pose from x, y and a heading (yaw, in radians). 
    geometry_msgs::msg::Pose::SharedPtr makePose(double x, double y, double yaw) {
        auto p = std::make_shared<geometry_msgs::msg::Pose>();
        p->position.x = x;
        p->position.y = y;
        tf2::Quaternion q;
        q.setRPY(0.0, 0.0, yaw);
        p->orientation = tf2::toMsg(q);
        return p;
    }
    std::shared_ptr<Navigator> nav; // nav = shared ptr to a Navigator
    std::vector<geometry_msgs::msg::Pose::SharedPtr> waypoints; // vector of poses
};




int main(int argc, char** argv){

    rclcpp::init(argc, argv);
    auto node = std::make_shared<WarehouseNav>();
    node->run();
    rclcpp::shutdown();
    return 0;
}
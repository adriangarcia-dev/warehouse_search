#include <rclcpp/rclcpp.hpp> 
#include <navigation/navigation.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <vector>
#include <chrono>

using namespace std::chrono_literals;

class WarehouseNav : public rclcpp::Node {
      
public:
    WarehouseNav() : Node("warehousenav") {
        // Create the navigator (debug on, verbose off)
        nav = std::make_shared<Navigator>(true, false);

        //Hardcoded test waypoints for now (haven't tested them yet)
        waypoints.push_back(makePose(0.0, 0.0, 0.0));
        waypoints.push_back(makePose(2.3, 2.3, 0.0)); // makePose(7.5, 0.0, 0.0) makes a waypoint within a Dead zone; this is to test the fallback logic
        waypoints.push_back(makePose(5.0, 0.0, 0.0));
        waypoints.push_back(makePose(5.0, 5.0, 1.57));
        
    }
    void run(){
        // 1. Tell ACML where the robot starts; must match with spawn pose
        
        // A. utilizes getCurrentPose() to gather the robots inital point, even if it differs with the World's initial point
        auto init = getCurrentPose();
        nav->SetInitialPose(init);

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

                // couldn't get to the waypoint (e.g inside of a shelf or wall)
                case rclcpp_action::ResultCode::ABORTED:{
                    // These values are used to then calculate a new waypoint 
                        // Currently there are not any safety measures for if the new waypoint fails; because then, in theory, would just recursively fail O.o 
                    double newX = waypoints[i]->position.x + 1.0; 
                    double newY = waypoints[i]->position.y + 1.0;
                    
                    RCLCPP_WARN(nav->get_logger(), "Waypoint %zu ABORTED (blocked?)", i);
                    
                    // inserts new waypoint that will execute after the waypoint that was aborted
                    waypoints.insert(waypoints.begin() + i + 1, makePose(newX, newY, 0.0));
                    RCLCPP_INFO(nav->get_logger(), "New fallback Waypoint addded:  (x: %f, y: %f)", waypoints[i+1]->position.x, waypoints[i+1]->position.y); 

                    break;
                }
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

    // Helper function to gather the current pose of the robot
    geometry_msgs::msg::Pose::SharedPtr getCurrentPose(){
        tf2_ros::Buffer buffer(this->get_clock());
        tf2_ros::TransformListener listener(buffer);
        geometry_msgs::msg::TransformStamped tf2Transform;
        rclcpp::Rate rate(2.0);
        bool found = false;
        
        // loops until we are able to lookup the transform between map and base_link (gathers the initial position of the bot)
        while (rclcpp::ok() && !found){
            try{
                tf2Transform = buffer.lookupTransform("map", "base_link", tf2::TimePointZero, 200ms); // waits 200ms to detect transform before 'giving up' 
                found = true;
            }
            catch (const tf2::TransformException &ex){
                RCLCPP_WARN(this->get_logger(), "Waiting for transform %s", ex.what());
                rclcpp::spin_some(this->get_node_base_interface());
                rate.sleep();
            }
        }
        // attaches the current tf2transform to a pose, and returns respective pose
        auto currentPose = std::make_shared<geometry_msgs::msg::Pose>();
        currentPose->position.x = tf2Transform.transform.translation.x;
        currentPose->position.y = tf2Transform.transform.translation.y;
        currentPose->position.z = tf2Transform.transform.translation.z;
        currentPose->orientation = tf2Transform.transform.rotation;

        return currentPose;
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
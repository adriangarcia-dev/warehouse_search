#include <rclcpp/rclcpp.hpp> 
#include <navigation/navigation.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <vision_msgs/msg/detection2_d_array.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <vector>
#include <chrono>
#include <cmath>

using namespace std::chrono_literals;

class WarehouseNav : public rclcpp::Node {
      
public:
    WarehouseNav() : Node("warehousenav") {
        // Create the navigator (debug on, verbose off)
        nav = std::make_shared<Navigator>(true, false);

        //Hardcoded test waypoints for now (haven't tested them yet)
        waypoints.push_back(makePose(1.79, 8.97, -0.00534));
        waypoints.push_back(makePose(1.0, 2.04, 0.0024));
        waypoints.push_back(makePose(-12.5, 20.3, -0.00143));

        // Subscribe to person_detector's detections topic
        detection_sub = this->create_subscription<vision_msgs::msg::Detection2DArray>("detections", 10, std::bind(&WarehouseNav::detectionCallback, this, std::placeholders::_1));
        marker_pub = this->create_publisher<visualization_msgs::msg::MarkerArray>("people_markers", 10);
                // Camera intrinsics (fx, fy, cx, cy) for the pinhole model
        info_sub = this->create_subscription<sensor_msgs::msg::CameraInfo>("/rgbd_camera/camera_info", rclcpp::SensorDataQoS(), std::bind(&WarehouseNav::cameraInfoCallback, this, std::placeholders::_1));
        rclcpp::Subscription<vision_msgs::msg::Detection2DArray>::SharedPtr detection_sub;
        rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub;
    }
    void run(){
        // 1. Sends the initial pose to Nav2 (this is where the robot will spawn in the map)
        auto init = makePose(2.12, -21.3, 1.57);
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
                //spins to gather data
                rclcpp::spin_some(this->get_node_base_interface());
            }
            
            // 3.3 (Result; what happened)
            switch (nav->GetResult()) {
                case rclcpp_action::ResultCode::SUCCEEDED:
                    RCLCPP_INFO(nav->get_logger(), "Reached waypoint %zu", i);
                    spinAndScan(); // added spin and scan logic
                    // code for spinning and scanning people
                    break;

                case rclcpp_action::ResultCode::ABORTED:
                    // couldn't get to the waypoint (e.g inside of a shelf or wall)
                    RCLCPP_WARN(nav->get_logger(), "Waypoint %zu ABORTED (blocked?)", i);
                    spinAndScan(); // added spin and scan if not able to get to waypoint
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

        // 4. Return to the initial pose (e.g go back to "home")
        RCLCPP_INFO(nav->get_logger(), "Returning back to spawn.");
        if (nav->GoToPose(init)) {
            while (!nav->IsTaskComplete()) {
                rclcpp::spin_some(this->get_node_base_interface());
            }
        }
        RCLCPP_INFO(nav->get_logger(), "Returned back to spawn. Done with search.");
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

    struct Person {
        double x;
        double y;
        int count;
    };

    const double mergeDistance = 0.6;
    const int minDetections = 2;

    // Save the latest camera intrinsics (they don't change, so we just keep the newest)
    void cameraInfoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr msg) {
        cam_info = msg;
    }
    // Callback for person_detector detections
    void detectionCallback(const vision_msgs::msg::Detection2DArray::SharedPtr msg) {
        if (!msg->detections.empty()) {
            person_found_ = true;
            RCLCPP_INFO(this->get_logger(), "Person detected! %zu detection(s) received.",msg->detections.size());
            addOrMerge(2.12, -21.3);
            publishMarkers();
        }
    }

    void spinAndScan() {
        if (nav->Spin(2 * M_PI)) {
            while (!nav->IsTaskComplete()) {
                rclcpp::spin_some(this->get_node_base_interface());
            }
        }
    }

    void publishMarkers() {
        visualization_msgs::msg::MarkerArray arr;   // the container we'll send
        
        
        for (size_t i = 0; i < people.size(); i++) {          // loop over everyone
            const Person &p = people[i];
            if (p.count < MIN_DETECTIONS)                     // skip people seen only once
                continue;
            m.header.frame_id = "map";                  
            m.header.stamp = this->now();
            m.ns = "people";                            // group name for these markers
            m.id = static_cast<int>(i);
            m.type = visualization_msgs::msg::Marker::CYLINDER;
            m.action = visualization_msgs::msg::Marker::ADD;

            m.scale.x = p.x;                            
            m.scale.y = p.y;
            m.scale.z = 1.8;                            

            m.color.r = 1.0f;                           
            m.color.g = 0.0f;
            m.color.b = 1.0f;
            m.color.a = 0.8f;                           

            arr.markers.push_back(m);                   // put the marker in the container
        }
        marker_pub->publish(arr);                   // send it
    }

    void addOrMerge(double x, double y) {
        int best = -1;                  // index of the closest match (-1 = none yet)
        double best_dist = MERGE_DIST;  // only accept matches closer than this

        // 1. Find the closest known person within MERGE_DIST
        for (size_t i = 0; i < people.size(); i++) {
            double dist = std::hypot(people[i].x - x, people[i].y - y);
            if (dist < best_dist) {
                best_dist = dist;
                best = static_cast<int>(i);
            }
        }

        if (best >= 0) {
            // 2a. Same person: update their running average
            Person &p = people[best];
            p.count++;
            p.x += (x - p.x) / p.count;
            p.y += (y - p.y) / p.count;
        } else {
            // 2b. Nobody close enough: new person
            people.push_back({x, y, 1});
        }
    }

    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub;
    sensor_msgs::msg::CameraInfo::SharedPtr cam_info;   // latest camera_info (nullptr until the first one arrives)

    rclcpp::Subscription<vision_msgs::msg::Detection2DArray>::SharedPtr detection_sub;
    bool person_found_ = false;

    std::vector<Person> people;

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
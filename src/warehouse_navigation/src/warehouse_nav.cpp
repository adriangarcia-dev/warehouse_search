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
#include <geometry_msgs/msg/point_stamped.hpp>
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
        // waypoints.push_back(makePose(1.79, 8.97, -0.00534));
        // waypoints.push_back(makePose(1.0, 2.04, 0.0024));
        // waypoints.push_back(makePose(-12.5, 20.3, -0.00143));

        //Test waypoints 12-1-26:
        // waypoints.push_back(makePose(3.71, -4.34, 0.0));

        waypoints.push_back(makePose(2.0,-13.0, 0.0));   //middle point
        waypoints.push_back(makePose(2.0, -3.0, 0.0));
        waypoints.push_back(makePose(-5.0, -3.0, 0.0));
        waypoints.push_back(makePose(-5.0, -13.0, 0.0));    //middle point
        waypoints.push_back(makePose(-5.0, -22.0, 0.0));
        waypoints.push_back(makePose(10.0, -22.0, 0.0));
        waypoints.push_back(makePose(10.0, -13.0, 0.0));    //middle point
        waypoints.push_back(makePose(10.0, -3.0, 0.0));
        waypoints.push_back(makePose(-12.0, -3.0, 0.0)); // too long, the 30s fallback cancels movement. 
        waypoints.push_back(makePose(-12.0, -13.0, 0.0));
        waypoints.push_back(makePose(0.0, 0.0, 0.0));
        waypoints.push_back(makePose(-7.0, 4.0, 0.0));
        waypoints.push_back(makePose(-7.0, 11.0, 0.0));
        waypoints.push_back(makePose(0.0, 16.0, 0.0));
        waypoints.push_back(makePose(9.0, 20.0, 0.0));
        waypoints.push_back(makePose(2.0, 22.0, 0.0));
        waypoints.push_back(makePose(-7.0, 22.0, 0.0));
        waypoints.push_back(makePose(-12.0, 22.0, 0.0));
        waypoints.push_back(makePose(-12.0, 13.0, 0.0));


        // Subscribe to person_detector's detections topic
        detection_sub = this->create_subscription<vision_msgs::msg::Detection2DArray>("detections", 10, std::bind(&WarehouseNav::detectionCallback, this, std::placeholders::_1));
        marker_pub = this->create_publisher<visualization_msgs::msg::MarkerArray>("people_markers", 10);
        
        // Camera intrinsics (fx, fy, cx, cy) for the pinhole model
        info_sub = this->create_subscription<sensor_msgs::msg::CameraInfo>("/rgbd_camera/camera_info", rclcpp::SensorDataQoS(), std::bind(&WarehouseNav::cameraInfoCallback, this, std::placeholders::_1));

        tf_buffer = std::make_shared<tf2_ros::Buffer>(this->get_clock());
        tf_listener = std::make_shared<tf2_ros::TransformListener>(*tf_buffer);
        
    }
    void run(){
        //Time before Robot 'gives up' on pursuing a specific waypoint
        const auto TIMEOUT = rclcpp::Duration::from_seconds(30.0);

        // 1. Sends the initial pose to Nav2 (this is where the robot will spawn in the map)
        auto init = makePose(2.12, -21.3, 1.57);
        nav->SetInitialPose(init);

        // 2. Wait till Nav2 fully boots up
        nav->WaitUntilNav2Active();

        // bonus: spin and scan before moving to the waypoints
        spinAndScan();

        // 3. Visit each waypoint and check how each drive ended
        for (size_t i = 0; i < waypoints.size(); i++) {
        
            RCLCPP_INFO(nav->get_logger(), "Going to waypoint %zu", i);
            
            // 3.1 Returns false if Nav2 rejects point before trying
            if (!nav->GoToPose(waypoints[i])) {
                RCLCPP_ERROR(nav->get_logger(), "Failed to reach waypoint %zu", i);
                continue;
            }

            // 3.2 Detect people on the route to waypoint (optional but free data on the way to a waypoint)
            auto startTime = this->now();

            while (!nav->IsTaskComplete()) {
                //spins to gather data
                rclcpp::spin_some(this->get_node_base_interface());
                if((this->now() - startTime) > TIMEOUT){
                    RCLCPP_WARN(nav->get_logger(), "Waypoint %zu timed out. Skipping waypoint.", i);
                    nav->CancelTask();
                    break;
                }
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
                    spinAndScan(); //adds spin logic if a waypoint was cancelled (mainly if robot 'gives up' on a waypoint)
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

        printFinalList();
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
    // geometry_msgs::msg::Pose::SharedPtr getCurrentPose(){
    //     tf2_ros::Buffer buffer(this->get_clock());
    //     tf2_ros::TransformListener listener(buffer);
    //     geometry_msgs::msg::TransformStamped tf2Transform;
    //     rclcpp::Rate rate(2.0);
    //     bool found = false;
        
    //     // loops until we are able to lookup the transform between map and base_link (gathers the initial position of the bot)
    //     while (rclcpp::ok() && !found){
    //         try{
    //             tf2Transform = buffer.lookupTransform("map", "base_link", tf2::TimePointZero, 200ms); // waits 200ms to detect transform before 'giving up' 
    //             found = true;
    //         }
    //         catch (const tf2::TransformException &ex){
    //             RCLCPP_WARN(this->get_logger(), "Waiting for transform %s", ex.what());
    //             rclcpp::spin_some(this->get_node_base_interface());
    //             rate.sleep();
    //         }
    //     }
    //     // attaches the current tf2transform to a pose, and returns respective pose
    //     auto currentPose = std::make_shared<geometry_msgs::msg::Pose>();
    //     currentPose->position.x = tf2Transform.transform.translation.x;
    //     currentPose->position.y = tf2Transform.transform.translation.y;
    //     currentPose->position.z = tf2Transform.transform.translation.z;
    //     currentPose->orientation = tf2Transform.transform.rotation;

    //     return currentPose;
    // }

    struct Person {
        double x;
        double y;
        int count;
    };

    const double mergeDistance = 0.6;
    const int minDetections = 5;
    const double maxRange = 10.0;

    // Save the latest camera intrinsics (they don't change, so we just keep the newest)
    void cameraInfoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr msg) {
        cam_info = msg;
    }
    // Callback for person_detector detections
    void detectionCallback(const vision_msgs::msg::Detection2DArray::SharedPtr msg) {
        if (msg->detections.empty())
            return;                                        // nobody in this image

        if (!cam_info) {                                   // camera_info hasn't arrived yet
            RCLCPP_WARN(this->get_logger(), "No camera_info yet, skipping");
            return;
        }
        RCLCPP_INFO(this->get_logger(), "Person detected!", msg->detections.size());

        // Camera intrinsics. K = [fx 0 cx; 0 fy cy; 0 0 1], stored row by row in k[0..8]
        const double fx = cam_info->k[0];
        const double cx = cam_info->k[2];
        const double fy = cam_info->k[4];
        const double cy = cam_info->k[5];

        // One image can contain several people, so handle each detection
        for (const auto &det : msg->detections) {
            const double u = det.bbox.center.position.x;          // box center, pixels (sideways)
            const double v = det.bbox.center.position.y;          // box center, pixels (up/down)
            const double d = det.results[0].pose.pose.position.z; // distance from the detector, meters

            // 1. Skip detections without a valid distance (0 = detector found no depth)
            if (d <= 0.0 || d > maxRange)
                continue;

            // 2. Pinhole model: pixel + distance -> 3D point in the camera optical frame
            geometry_msgs::msg::PointStamped p_cam;
            p_cam.header.frame_id = msg->header.frame_id;   // oakd_rgb_camera_optical_frame
            p_cam.header.stamp = msg->header.stamp;         // when the image was taken
            p_cam.point.x = (u - cx) * d / fx;              // right of center
            p_cam.point.y = (v - cy) * d / fy;              // below center
            p_cam.point.z = d;                              // forward

            // 3. TF: camera frame -> map frame, at the image's timestamp
            geometry_msgs::msg::PointStamped p_map;
            try {
                p_map = tf_buffer->transform(p_cam, "map", tf2::durationFromSec(0.2));
            } catch (const tf2::TransformException &ex) {
                RCLCPP_WARN(this->get_logger(), "TF to map failed: %s", ex.what());
                continue;
            }

            RCLCPP_INFO(this->get_logger(), "Debug: d=%.2f m -> map (%.2f, %.2f)",
                        d, p_map.point.x, p_map.point.y);

            // 4. Real position into the person list
            addOrMerge(p_map.point.x, p_map.point.y);
        }

        publishMarkers();   // update RViz with everyone found so far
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
            if (p.count < minDetections)                     // skip people seen only once
                continue;
            visualization_msgs::msg::Marker m;
            m.header.frame_id = "map";                  
            m.header.stamp = this->now();
            m.ns = "people";                            // group name for these markers
            m.id = static_cast<int>(i);
            m.type = visualization_msgs::msg::Marker::CYLINDER;
            m.action = visualization_msgs::msg::Marker::ADD;

            m.pose.position.x = p.x;                          // person's position
            m.pose.position.y = p.y;
            m.pose.position.z = 0.9;
            m.pose.orientation.w = 1.0;
            
            m.scale.x = 0.4;     
            m.scale.y = 0.4;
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
        double best_dist = mergeDistance;  // only accept matches closer than this

        // 1. Find the closest known person within mergeDistance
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

    void printFinalList() {
        RCLCPP_INFO(this->get_logger(), "===== People found =====");

        int n = 0;   // numbering for people actually reported
        for (const Person &p : people) {
            if (p.count < minDetections)
                continue;   // seen only once: likely a false positive, don't report

            RCLCPP_INFO(this->get_logger(), "Person %d: x = %.2f, y = %.2f  (%d detections)", n, p.x, p.y, p.count);
            n++;
        }

        if (n == 0) {
            RCLCPP_INFO(this->get_logger(), "No people found.");
        }
    }

    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub;
    sensor_msgs::msg::CameraInfo::SharedPtr cam_info;   // latest camera_info (nullptr until the first one arrives)

    rclcpp::Subscription<vision_msgs::msg::Detection2DArray>::SharedPtr detection_sub;

    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub;

    std::vector<Person> people;

    std::shared_ptr<Navigator> nav; // nav = shared ptr to a Navigator
    std::vector<geometry_msgs::msg::Pose::SharedPtr> waypoints; // vector of poses

    std::shared_ptr<tf2_ros::Buffer> tf_buffer;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener;
    
};


int main(int argc, char** argv){
    
    rclcpp::init(argc, argv);
    auto node = std::make_shared<WarehouseNav>();
    node->run();
    rclcpp::shutdown();
    return 0;
}
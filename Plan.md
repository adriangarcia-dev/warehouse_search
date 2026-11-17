## 11/17/2026 - Checkpoint and Group Meeting #2

> Checkpoint went well and TA was satisfied, no comments were made

### Next Tasks

1) Vision:
    * Markers for where the humans are (Philip Task)
        * Look into the merge logic if two people are standing side by side.
    * Bridging with our warehouse_navigation package (Bryan Task)
    * Increase of fps? How to grab the useful data and send that information somewhere?
2) Scan logic:
    * Spinning; how fast the spin is? What is a good spin speed?
3) Waypoint placement:
    * Where and why?
        * Maybe a triad plot placement where we would add a buffer in order merge the points that succeed. (e.g 2/3 points)

    ![YOLO detections in rqt_image_view](Triad_placement_with_Buffers.jpg)

    * Recovery Logic:
        * Idea: Insta-kill waypoints so it doesn't take forever to recover.
    * Will the final-project map have spawned in objects? Or will they already be part of the global map?
4) Add all docs to one place for easier finding (GitHub restructure)














## 11/12/2026 - Next steps now that:
> YOLO is implemented.

> Waypoint navigation is working and gets a new initial pose on second ros2 run of the package.

1) We want to find the appropriate waypoints so that we can scan all the areas where we travel to
    * Also to get the best scans for our buck and why we chose them to be in those spots specifically (e.g part of the grade)
2) How we handle the scan feature (e.g. spin and detect at each waypoint, also detect on the way to the waypoint)
    * Spin, detect, and move closer fights with Nav2 so perhaps not this method
    * (360/70 ~ 5.14) 6 turns to account for the 70 degree FOV of the camera. Also we want to have a pause of about a second so that we don't take too long for the scanning.
    * Add more people to the warehouse to have more entities to detect (optional but a good exercise)
    * How we can scan on the way to a waypoint (free data that we can use since we are looking forward)
3) How to add the timestamps/positons on the map of the humans in a file or keep track of it in order to add to a file afterwards
* During the run:
    1) A vector that holds the position of people
    2) Detection message lands on /detections
    3) Turn the box we get into a point
    4) We merge the people we found and increase their count
    5) Publish the MarkerArray live onto RViz?
* After the run:
    1) Drop all persons with count = 1; as they might be false positives
    2) Print the final list with RCLCPP_INFO
    3) Insert into a CSV?
> TL;DR The detector already sends information to "vision_msgs/msg/Detection2DArray" it has been confirmed.

4) Add the functionality of amcl_pose to make it easier perhaps to identify initial position (e.g might be covered already, not sure).

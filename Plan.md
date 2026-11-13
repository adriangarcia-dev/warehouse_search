## 11/12/2026 - Next steps now that:
> YOLO is implemented.

> Waypoint navigation is working and gets a new initial pose on second ros2 run of the package.

* We want to find the appropriate waypoints so that we can scan all the areas where we travel to
    * Also so that we get the best scans for our buck and why we chose them to be in those spots specifically
* How we handle the scan feature (e.g. spin and detect | spin, detect and get closer to the person)
    * Add more people to the warehouse to have more entities to detect (optional but a good exercise)
    * How we can scan on the way to a waypoint (free data that we can use since we are looking forward)
* How to add the timestamps/positons on the map of the humans in a file or keep track of it in order to add to a file afterwards
> TL;DR I believe that the detector already sends information to "vision_msgs/msg/Detection2DArray". I have to check that and make sure but I am almost certain.
* Add the functionality of amcl_pose to make it easier perhaps to identify initial position (e.g might be covered already, not sure), human position, etc.


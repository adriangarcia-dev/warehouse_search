# warehouse_nav notes
<hr>

### 11/10/26 - Adrian
* The warehouse_nav code will continue to wait for the initial pose if it did not start at the beginning spawn point
* Make sure that the initial pose is given (e.g no idea how to do that yet) 
    * A:<mark>Initial pose is set in gazebo and the values are there along with their orientation. We can find a way to just use amcl_pose to use the code again after running it since it will have a different initial pose if it runs after going waypoint(s).</mark>
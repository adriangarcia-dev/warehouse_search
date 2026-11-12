# human_detector notes

## How to run rqt_image_view

* Add these dependencies to docker/requirements.txt:

  ```
  ultralytics
  numpy<2
  ```

* CRITICAL STEP!!! You need to run the below command in MRTP/docker  for the new requirements.txt to install:

  ```
  make build-image
  ```

* Load up Gazebo and run this ros2 node:

  ```
  ros2 run rqt_image_view rqt_image_view /rgbd_camera/image
  ```

* Should pop up a window like that of rviz and warehouse

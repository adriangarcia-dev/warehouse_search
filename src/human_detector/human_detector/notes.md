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
* In addition to the above you need to replace line 39 in the Dockerfile with this line below :

  ```
  RUN echo "export PYTHONPATH=/.venv/lib/python3.12/site-packages:/usr/lib/python3/dist-packages:\$PYTHONPATH" >> /root/.bashrc

  ```

* Load up Gazebo and run this ros2 node:

  ```
  ros2 run rqt_image_view rqt_image_view /rgbd_camera/image
  ```

* Should pop up a window like that of rviz and warehouse

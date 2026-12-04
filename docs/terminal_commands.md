### Run gazebo + rviz
```
ros2 launch gazeboenvs tb4_warehouse.launch.py use_rviz:=True
```

### Run camera view
```
ros2 run rqt_image_view rqt_image_view
```

### Run warehouse_nav
```
ros2 run warehouse_navigation warehouse_nav --ros-args -p use_sim_time:=true
```

### Run human_detector
```
ros2 run human_detector person_detector --ros-args -p use_sim_time:=true
```

or if docker shows lots of CPU usage then use this one below:

```
OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 OMP_WAIT_POLICY=PASSIVE \
ros2 run human_detector person_detector --ros-args \
  -p use_sim_time:=true
```

### Run detections echo
```
ros2 topic echo /detections
```

### Run gazebo with the randomized world spawn
```
ros2 launch gazeboenvs tb4_warehouse.launch.py use_rviz:=True world:=/MRTP/MRTP/pilot_world.sdf
```
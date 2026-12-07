
### Run gazebo with the randomized world spawn
```
ros2 launch gazeboenvs tb4_warehouse.launch.py use_rviz:=True world:=/MRTP/MRTP/pilot_world.sdf
```

### Run launch file for entire project (camera_view + human detector + warehouse_nav)
```
ros2 launch warehouse_navigation warehouse_search.launch.py
```
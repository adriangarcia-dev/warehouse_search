# Human Detector (YOLO) -  Setup & Run Guide

It is a Python ROS 2 node that runs a pretrained **YOLOv8** model on the robot's RGB camera,
keeps the `person` detections, and publishes them as `vision_msgs/Detection2DArray` to turn into map positions. It also publishes an annotated debug
image so you can watch the boxes live.

---

## Step 1 - `docker/requirements.txt`

These lines are already present; confirm they're there:

```
ultralytics
numpy<2
```

`ultralytics` is the YOLO library (it pulls in PyTorch). numpy is self explanatory.

---

## Step 2 - `docker/Dockerfile`

The important change is the `PYTHONPATH` line near the bottom. It must put the venv's
site-packages **first**:

```dockerfile
RUN echo "export PYTHONPATH=/.venv/lib/python3.12/site-packages:/usr/lib/python3/dist-packages:\$PYTHONPATH" >> /root/.bashrc
```

**Why:** without this, Python loads the system's old `typing_extensions` before the venv's
newer one, and PyTorch fails to import with:
`ImportError: cannot import name 'Format' from 'typing_extensions'`. Putting the venv first fixes it.

---

## Step 3 - Build the image

You must rebuild the image for the new dependencies to take effect:

```bash
cd docker
make build-image
```

First build is slow (10-20 min) because it downloads PyTorch.

---

## Step 4 - Start the container

```bash
cd docker
make vnc        # start noVNC (skip if it's already running — a "name in use" error means it is)
make bash       # start a fresh container from the rebuilt image
```



Sanity check that the dependencies are in place, paste this line below into your terminal:

```bash
python3 -c "import ultralytics, cv_bridge, vision_msgs; print('ok')"
```

It should print `ok`.

---

## Step 5 — The package

**What `person_detector.py` does:**
- Subscribes to `/rgbd_camera/image` using **sensor QoS**.
- Runs YOLOv8n, filtered to the `person` class.
- Publishes `vision_msgs/Detection2DArray` on `/detections`, copying the image header so the timestamp and camera frame travel with each detection.
- Publishes an annotated image on `/detections_image` for rqt.

---

## Step 6 — Build and run

```bash
cd /MRTP/warehouse_search
colcon build human_detector
. install/local_setup.bash
```

Then, with the warehouse sim running, in another shell (e.g make shell):

```bash
ros2 run human_detector person_detector --ros-args -p use_sim_time:=true
```

On startup it logs: `Detector running, subscribed to /rgbd_camera/image`.

---

## Step 7 — See the output

```bash
ros2 topic echo /detections            # the Detection2DArray (boxes + confidence)
```

To watch the boxes, open **rqt_image_view** and select the `/detections_image` topic
(not the raw `/rgbd_camera/image`):

```bash
ros2 run rqt_image_view rqt_image_view /detections_image
```

> or just select in the dropdown menu if you used "ros2 run rqt_image_view rqt_image_view /rgbd_camera/image"

![YOLO detections in rqt_image_view](images/drop_menu.png)

You should see a green box labeled `person h<height> confident<score>` on each person.

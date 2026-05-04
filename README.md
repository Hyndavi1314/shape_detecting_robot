# Ackermann Robot — Box Detection & Navigation (ROS2)

## Overview

This project presents a ROS2-based simulation of an Ackermann-steered mobile robot equipped with a front-facing camera. The robot autonomously identifies a target box object from a scene containing multiple decoy shapes and navigates toward it using a vision-guided control pipeline.

The system is built entirely without Nav2 or GPS — navigation is driven purely by real-time camera perception using OpenCV. The setup is developed and tested in Gazebo (Ignition) with RViz2 for monitoring.

---

## Project Focus

The project implements three tightly integrated subsystems:

* **Perception** → OpenCV-based vision node that detects the box and rejects all decoys
* **Control** → State-machine control node that translates visual error into Ackermann driving commands
* **Simulation** → Gazebo world with one target box and three decoy shapes (sphere, cylinder, capsule)

The primary goal is a complete perception-to-action pipeline where the robot makes all navigation decisions from what it sees — no map, no pre-programmed path.

---

## Key Features

* Two-mode vision system — strict detection for initial confirmation, relaxed tracking once the box is locked
* Ackermann-compliant control — forward motion maintained at all times, no spinning in place
* 5-state navigation state machine: WAIT → CURVE → ALIGN → STOP (with SEARCH fallback)
* Robust to shuffled object arrangements — robot finds the box regardless of position
* Debug image published on `/camera/debug` for live inspection of what the vision node sees
* Temporal stability filtering — requires N consecutive detections to confirm, N misses to lose

---

## Technology Stack

* ROS2 Jazzy
* Gazebo Ignition (Ionic)
* RViz2
* OpenCV + cv_bridge
* Python 3
* URDF / Xacro

---

## System Behavior

* On launch, the robot stays completely still and waits for the vision node to confirm the box
* Once confirmed, the robot drives an Ackermann arc toward the box using a locked initial angle
* As the robot gets close, it switches to fine pixel-level alignment
* The robot stops automatically when the box occupies a target area threshold in the frame
* If the box is lost mid-navigation, the robot slowly sweeps to relocate it before resuming

---

## System Architecture

```
/camera/image_raw
       │
       ▼
 vision_node.py
  ├── SEARCHING mode  →  strict geometric filters
  │       4 consecutive hits → CONFIRMED
  └── TRACKING mode   →  relaxed filters, full-frame ROI
          25 consecutive misses → back to SEARCHING
       │
       ▼  publishes:
  /box_detected   Bool
  /box_error      Float32  (pixel offset from image center)
  /box_angle      Float32  (radians)
  /box_area       Float32  (distance proxy)
       │
       ▼
 control_node.py   (20 Hz)
  WAIT → CURVE → ALIGN → STOP
              ↕
           SEARCH
       │
       ▼
  /cmd_vel → Gazebo Ackermann Controller
```

---

## Vision Logic

The Gazebo world has a light gray background with dark gray objects. The pipeline uses an inverted Otsu threshold to isolate shapes as white blobs.

**SEARCHING mode** — strict filters to avoid false positives:

| Filter | Threshold | Purpose |
|--------|-----------|---------|
| Vertices | exactly 4 | Box has 4 corners |
| Corner score | > 0.85 | Near-90° angles |
| Circularity | < 0.85 | Box is not round |
| Aspect ratio | 0.65 – 2.0 | Eliminates tall-narrow capsule (asp ~0.37) |
| Solidity | > 0.82 | Box fills its convex hull |
| Extent | > 0.75 | Box fills its bounding rectangle |

**TRACKING mode** — relaxed filters to maintain lock through robot motion. The ROI expands to the full image height so the box does not disappear at the bottom of the frame when the robot is close. The closest candidate to the last known position is preferred when multiple contours pass the filter.

---

## Control Logic

The control node is a 5-state machine running at 20 Hz:

* **WAIT** — Robot is completely still. Waits for vision node confirmation before doing anything
* **CURVE** — Robot drives a smooth Ackermann arc. Steering angle is locked at confirmation and held constant to prevent flicker from bad frames
* **ALIGN** — Proportional pixel-error correction while continuing to drive forward
* **SEARCH** — Slow sweep rotation to relocate a lost box. Reverses direction every 6 seconds
* **STOP** — Box area threshold reached. All velocity commands permanently zeroed

The control node includes lost-frame buffers in both CURVE and ALIGN states so a single bad frame does not cause the robot to abandon its arc.

---

## Application Areas

This system can be applied in:

* Autonomous object retrieval in warehouse or logistics environments
* Target-following robots in inspection or monitoring tasks
* Vision-guided docking or approach systems
* Educational platforms for learning perception-based control
* Proof-of-concept for camera-only navigation without external localisation

---

## Advantages

* No Nav2, no LiDAR, no GPS — pure visual navigation
* Clean separation between perception and control via ROS2 topics
* Modular design — vision and control nodes run independently
* Two-mode tracking prevents loss of target during robot motion
* Fully respects Ackermann kinematic constraints throughout

---

## Limitations

* Single camera only — no depth estimation
* Stop distance is area-based, not metric
* Decoy shapes must remain visually distinct from the box in the current world setup
* No obstacle avoidance — assumes clear path to box

---

## Project Structure

```
greenswiprobot/
├── config/
│   ├── controller.yaml          # Ackermann controller gains
│   └── gazebo_bridge.yaml       # ROS ↔ Gazebo topic bridges
├── launch/
│   ├── robot_gazebo.launch.xml  # Spawns robot + world in Gazebo
│   └── robot_rviz.launch.xml    # RViz visualisation
├── rviz/
│   └── robot.rviz
├── scripts/
│   ├── vision_node.py           # OpenCV two-mode box detector
│   ├── control_node.py          # Ackermann navigation state machine
│   └── teleop_ackerman.py       # Manual teleoperation for testing
├── urdf/
│   └── robot.urdf.xacro         # Robot description with camera plugin
└── world/
    ├── shapes.sdf               # Default world — box + 3 decoys
    └── shapes1.sdf              # Shuffled arrangement for robustness test
```

---

## How to Run

### Build the workspace

```
cd ~/ros2_ws
colcon build --packages-select greenswiprobot
source install/setup.bash
```

### Launch the simulation

```
ros2 launch greenswiprobot robot_gazebo.launch.xml
```

### Run the vision node

```
ros2 run greenswiprobot vision_node
```

### Run the control node

```
ros2 run greenswiprobot control_node
```

### Monitor detection live

```
ros2 topic echo /box_detected
rqt_image_view /camera/debug
```

---

## Challenges Faced

* The floor/horizon contour (aspect ~4.9) appeared as a dominant contour when the robot rotated — solved by filtering on `aspect > 3.5` immediately after the variable was computed to avoid a Python `UnboundLocalError`
* The box was lost every time the robot started moving because strict filters rejected the perspective-distorted contour — solved by introducing a dedicated TRACKING mode with relaxed thresholds and full-frame ROI
* The Ackermann robot was spinning in place instead of arcing — caused by insufficient `linear.x` relative to `angular.z`; solved by enforcing a minimum forward speed whenever steer angle exceeded 0.3 rad
* The capsule was intermittently classified as a box — resolved by raising the corner score threshold to 0.85, which cleanly separates the box (score ~0.97) from the capsule (score ~0.67)

---

## Future Enhancements

* Add depth estimation using a stereo camera or RGB-D sensor for metric stop distance
* Integrate obstacle avoidance for cluttered environments
* Implement object re-identification to handle multiple boxes
* Transition to real hardware with an actual Ackermann platform
* Add a ROS2 action server interface for goal-based navigation

---

## Conclusion

This project demonstrates a complete perception-to-action pipeline for an Ackermann mobile robot using only a camera. It progresses from raw image frames to stable box detection and smooth Ackermann navigation — all within a clean two-node ROS2 architecture. The system is robust to object position changes and respects all kinematic constraints of Ackermann steering throughout.

---

## Author

Hyndavi

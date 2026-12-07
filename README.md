# Animal Keypoint Detection

![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy-blue)
![YOLOv8 Pose](https://img.shields.io/badge/YOLOv8-pose-yellow)
![MMPose](https://img.shields.io/badge/MMPose-supported-green)
![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic-orange)
![Python](https://img.shields.io/badge/Python-3.10%2B-3776AB)

26-keypoint animal pose estimation with **YOLOv8/YOLO26 pose** and **MMPose**, plus a
ROS 2 + Gazebo horse arena that streams camera frames through a keypoint detector and
publishes annotated results to RViz.

> **Status:** research/assignment project. Training scripts and the ROS 2 demo are
> functional; paths are currently tuned for the original development machine.

---

## Highlights

- **26-keypoint horse skeleton** using the Animal3D keypoint layout.
- Training, validation, benchmarking, and visualisation scripts for YOLO pose models.
- **MMPose notebook** for an alternative top-down keypoint pipeline.
- **ROS 2 Jazzy package** (`horse_pose_sim`) with:
  - Gazebo horse arena and TurtleBot3 camera,
  - custom `HorseKeypoint`, `HorseDetection`, and `HorseDetections` messages,
  - keypoint overlay node and RViz configuration,
  - multi-terminal launch scripts for simulation, perception, and visualisation.
- Diagnostic tools for dataset inspection, prediction grids, and PR-curve comparison.

## Keypoints

The dataset uses 26 keypoints per horse:

```
L_Eye, R_Eye, Nose, L_EarBase, R_EarBase, L_EarTip, R_EarTip, Throat,
Withers, L_F_Elbow, R_F_Elbow, L_F_Knee, R_F_Knee, L_F_Paw, R_F_Paw,
L_B_Elbow, R_B_Elbow, L_B_Knee, R_B_Knee, L_B_Paw, R_B_Paw,
TailBase, Spine1, Spine2, Spine3, TailTip
```

## Repository layout

```
.
├── dataset.yaml                 # YOLO pose dataset config (26 keypoints)
├── train.py                     # baseline YOLO training entry point
├── train_yolov8s_pose.py        # YOLOv8s-pose training run
├── train_subset.py              # quick subset training
├── yolo_train.py / yolo_val.py  # train + validation helpers
├── yolo_benchmark.py            # ONNX latency / FPS / size benchmark
├── yolo_pr_comparison.py        # adaptive precision-recall comparison grid
├── yolo_grid_viz.py             # prediction grid visualisation
├── yolo_coco_test.py            # COCO sanity check
├── yolo_recovery.py             # resume/repair helpers
├── visualize_dataset.py         # dataset and label inspection
├── diagnostics_visualize.py     # per-image diagnostics
├── mmpose.ipynb                 # MMPose experiments
├── yolov26-pose-model.ipynb     # YOLO26 pose experiments
├── report_assets/               # sample predictions and report figures
└── ros2_ws/
    └── src/horse_pose_sim/      # ROS 2 package
        ├── msg/                 # custom keypoint messages
        ├── scripts/             # pose + overlay nodes
        ├── launch/              # sim, perception, full-stack
        ├── worlds/              # horse arena
        ├── config/              # horse model map
        └── rviz/                # keypoint visualisation
```

## Dataset format

`dataset.yaml` expects a standard YOLO pose layout:

```
images/train
images/val
labels/train
labels/val
```

Each label row is `class x y w h kx1 ky1 v1 ... kx26 ky26 v26`. The sample
`correct_mapping.csv` maps source annotations to the 26-keypoint order.

## Train a YOLO pose model

```bash
pip install ultralytics
python train_yolov8s_pose.py
```

Before running, update the dataset and checkpoint paths inside the script. The default
run writes to `runs/pose/yolov8s-pose-horse`.

Evaluate and benchmark:

```bash
python yolo_val.py
python yolo_benchmark.py        # ONNX latency, FPS, model size
python yolo_pr_comparison.py    # side-by-side PR curves
```

## Run the ROS 2 horse simulation

Requirements: ROS 2 Jazzy, Gazebo Harmonic, `turtlebot3_gazebo`, `cv_bridge`, OpenCV,
and Ultralytics.

```bash
cd ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Then use the provided multi-terminal scripts:

```bash
./run_terminal_1_sim.sh        # Gazebo horse arena + TurtleBot3 camera
./run_terminal_2_perception.sh # YOLO keypoint node
./run_terminal_3_rviz.sh       # RViz overlay
./run_terminal_4_pose_debug.sh # optional debug output
```

Or launch the packaged entry points directly:

```bash
ros2 launch horse_pose_sim sim_world.launch.py
ros2 launch horse_pose_sim perception.launch.py model_path:=/path/to/best.pt
ros2 launch horse_pose_sim full_stack.launch.py
```

## Notes

- `ros2_ws/README_ros2_horse_pose.md` contains the original step-by-step runbook,
  including Blender-based horse scale inspection.
- Several scripts contain absolute paths (`/home/roha/...`); replace them with your
  own dataset and run directories.
- Model weights are not committed. Download or train them, then pass `model_path`.

## Author

**Rohini Koli** — robotics, computer vision, and AI engineering.

- GitHub: [@Rohini341999](https://github.com/Rohini341999)

## License

The ROS 2 package declares Apache-2.0 in `ros2_ws/src/horse_pose_sim/package.xml`.
Add a repository-level `LICENSE` file before redistributing.

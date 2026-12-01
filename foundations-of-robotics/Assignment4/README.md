# Particle Filter Localization with ArUco Markers

A mobile robot estimates its planar pose (x, y, heading) by combining odometry with observations of landmarks in a known map.

## System design

1. Calibrate the camera and detect ArUco markers with subpixel corner refinement.
2. Estimate marker pose using OpenCV square-marker PnP.
3. Predict particle motion using odometry and Gaussian motion noise.
4. Update particle weights using range, bearing and facing measurements, with capped residuals to limit outlier influence.
5. Perform systematic resampling when effective sample size falls below the configured threshold.
6. Publish pose, covariance, map-to-odometry transforms and visualization data in ROS 2.

The supplied configuration uses 2,000 particles and a 5 m maximum detection range. Camera calibration used 24 images and yielded an RMS reprojection error of approximately 0.451 pixels.

## Experimental results

### Known initial pose

![Known-start trajectory and error plots](results/l1_known.png)

### Unknown initial pose

![Unknown-start trajectory and error plots](results/l1_unknown.png)

Both plots show the filter correcting accumulated odometry drift; the odometry-only final error is approximately 17.6 cm. The estimate varies over the trajectory and finishes near 2 cm in these recorded runs.

### Marker measurement errors

![Marker map errors by distance and time](results/l2_errors.png)

The marker error plots show increased spread at longer distances. Raw CSV recordings accompany all three figures in `results/`.

## Files and execution

- `particle_filter.py`: NumPy implementation of prediction, measurement likelihood and resampling.
- `aruco_detector.py`: camera-based marker detection and pose estimation.
- `localization_node.py`: ROS 2 integration and coordinate transforms.
- `camera_intrinsics.yaml`, `localization.yaml`: calibration and filter settings.
- [Launch commands](launch_commands.md): recorded commands for simulation and real hardware.

The course `aruco_localization`, `aruco_interfaces` and supporting robot packages are required. This folder contains selected source files rather than the complete installable workspace.

This is collaborative coursework; see the repository-level attribution.

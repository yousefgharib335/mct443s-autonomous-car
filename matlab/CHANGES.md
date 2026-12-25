# Changes from MCT443s_FINAL

1. **Car numbers.** Wheel radius 32.5 mm (was 34), wheel spacing 22.14 cm (was 22.46), car length 30.6 cm (was 25), width 25 cm (was 25.23) and camera view 56 degrees (was 85), to match the built car and the ROS 2 simulation. The camera is now placed 17.3 cm ahead of the car's center.
2. **Ultrasonic sensor.** Task 2 uses a simulated HC-SR04 by default, with the settings of the ROS 2 simulation. The LiDAR is still an option.
3. **Camera correction.** While the car follows a lane, the camera now corrects the estimated position and heading. Before, a constant IMU error of 0.5 degrees made the car leave the lane in Task 2.
4. **Lane changes no longer pause.** The scripts stopped the car whenever the camera lost the tape. With the real, narrower camera that happens in every lane change. The Simulink model did not have this fault.
5. **Encoder errors.** The wheel encoders now have realistic errors, the same sizes as in the ROS 2 simulation. The controller drives 8 cm past the line to cover them, as in ROS.
6. **Readable plots.** Saved plots stay light when the MATLAB desktop is dark.
7. **Notes.** The old notes said there was no Simulink model. There is one: `MCT443s_AMR_Final.slx`, built by `buildSimulinkModel.m`.
8. **Tests.** Added checks for the ultrasonic, the camera correction, IMU and encoder errors, and the LiDAR option.
9. **Video.** `recordVideo.m` makes a video of a saved run.
10. **EKF.** An Extended Kalman Filter now corrects the position by default, with the equations and noise numbers of the ROS 2 simulation. `p.poseEstimator = 'fixed'` brings the fixed camera gains back.
11. **Caster.** The front of the car is a ball caster, as in `caster cad for ros.iam`. It is drawn in the video. It does not change the motion, because the model has no caster physics.

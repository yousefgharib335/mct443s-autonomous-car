# Changes from MCT443s_FINAL

1. **Car numbers.** Wheel radius 32.5 mm (was 34), wheel spacing 22.14 cm (was 22.46), car length 30.6 cm (was 25), width 25 cm (was 25.23) and camera view 56 degrees (was 85), to match the built car and the ROS 2 simulation. The camera is now placed 17.3 cm ahead of the car's center.
2. **Ultrasonic sensor.** Task 2 uses a simulated HC-SR04 by default, with the settings of the ROS 2 simulation. The LiDAR is still an option.
3. **Camera correction.** While the car follows a lane, the camera now corrects the estimated position and heading. Before, a constant IMU error of 0.5 degrees made the car leave the lane in Task 2.
4. **Lane changes no longer pause.** The scripts stopped the car whenever the camera lost the tape. With the real, narrower camera that happens in every lane change. The Simulink model did not have this fault.
5. **Finish.** The controller drives 3 cm past the line to cover encoder error.
6. **Readable plots.** Saved plots stay light when the MATLAB desktop is dark.
7. **Notes.** The old notes said there was no Simulink model. There is one: `MCT443s_AMR_Final.slx`, built by `buildSimulinkModel.m`.
8. **Tests.** Added checks for the ultrasonic, the camera correction, IMU and encoder errors, and the LiDAR option.

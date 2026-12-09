# Troubleshooting

This section covers common problems with MoMo's software stack and how to solve them.

## Common Issues and Solutions

- **Issue**: MoMo does not respond to movement commands.
    - **Solution**: Check that the drives are ready. The speaker says *"Ich bin bereit"* and `journalctl -u momo-startup.service` shows `All four EPOS4 drives initialized in profile velocity mode`. Startup can take more than a minute because the controller waits for the CANopen bus. Also check that `can0` is up (`ip -details link show can0`).

    ---

- **Issue**: `device_container_node` aborts with `CanController: Operation not permitted`.
    - **Solution**: The binary lost its CAN capabilities, usually after a rebuild without the sudoers rule. Check with `getcap install/canopen_core/lib/canopen_core/device_container_node` and follow [Allow CAN Access Without Root](2_software_setup.md#allow-can-access-without-root).

    ---

- **Issue**: `device_container_node` cannot find a library such as `libcanopen_interfaces__rosidl_generator_c.so`.
    - **Solution**: Binaries with capabilities ignore `LD_LIBRARY_PATH`. Run the `ldconfig` step from [Installation](2_software_setup.md#allow-can-access-without-root) again, especially after adding a new package.

    ---

- **Issue**: `ros2 node list` or `ros2 topic echo` does not show MoMo's nodes.
    - **Solution**: Use the same `ROS_DOMAIN_ID` and `RMW_IMPLEMENTATION` as the services (see [Check the Status](3_startup_procedure.md#check-the-status)), and do not start nodes with `sudo`. Fast DDS does not share data between root and normal users.

    ---

- **Issue**: There is no motion capture pose (`/MoMo/MoMo/pose` is silent).
    - **Solution**: The Qualisys driver is activated only once at startup. If the motion capture PC was not reachable then (for example because Wi-Fi was not connected yet), the driver stays inactive. Check with `ros2 lifecycle get /mocap/qualisys_driver_node` and activate it with `ros2 lifecycle set /mocap/qualisys_driver_node activate`, or restart `momo-mocap-control.service`. Also check that the rigid body in Qualisys Track Manager is named exactly `MoMo`.

    ---

- **Issue**: Lidar data is missing.
    - **Solution**: Check that the lidars answer (`ping 192.168.1.17`, `ping 192.168.137.247`) and that no two network interfaces share a subnet (`ip -br addr`).

    ---

- **Issue**: How can I change MoMo's top speed or acceleration?
    - **Solution**: Edit `src/mecanum_maxon_control/config/controller.yaml`:
        - `max_motor_rpm` limits the motor speed. 3000 RPM is about 1.5 m/s. Never set it above 3170 RPM, the maximum profile velocity in the EPOS4 DCF files.
        - `max_wheel_acceleration` and `max_wheel_deceleration` set how fast the wheels speed up and slow down. Keep them consistent with the EPOS4 profile objects `0x6083` and `0x6084` in `config/maxon_mecanum_bus/bus.yml`.

        Then rebuild `mecanum_maxon_control` and restart. Test changes with the wheels off the floor first.

## Frequently Asked Questions (FAQs)

### General Questions

- **Question**: What version of Ubuntu and ROS should I use?
    - **Answer**: Ubuntu 24.04 with ROS 2 Jazzy. Older versions (Ubuntu 20.04/22.04 with ROS 1 Noetic and ROS 2 Humble) are only needed for the old two-computer setup on the `humble` and `noetic` branches.

    ---

- **Question**: Do I still need a second computer for the motors?
    - **Answer**: No. The Maxon EPOS4 drives are now controlled directly from ROS 2 with `ros2_canopen`. Everything runs on the Main PC. The Intel NUC, `ros1_bridge` and the SSH setup between the computers are no longer needed.

### Technical Questions

- **Question**: What types of sensors are compatible with MoMo?
    - **Answer**: MoMo is designed to be fully open source and configurable, so it supports a wide range of sensors mounted on top modules, such as 2D lidar, 3D lidar, depth cameras and stereo cameras.

### Deployment Questions

- **Question**: What is the battery life of MoMo?
    - **Answer**: It depends on usage and workload. Under heavy use, the battery typically lasts a full working day.

    ---

- **Question**: Is MoMo suitable for outdoor use?
    - **Answer**: MoMo is designed for indoor use and is not waterproof, so outdoor use is not recommended. If you use it outdoors, you do so at your own risk.

## Contact Support

If you encounter an issue that is not covered in this documentation or if you need further assistance, [open an issue](https://github.com/TUHH-ITL/MoMo/issues) in the GitHub repository. Please feel free to contact [markus.knitt@tuhh.de](mailto:markus.knitt@tuhh.de).

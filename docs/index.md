# Homepage

This is the official documentation of MoMo: An Open-Source Modular Mobile Robot Research Platform.  

<br>

<div style="text-align:center;">
<img src="assets/momo.png" alt="MoMo-Image" style="width:800px;">
</div>

MoMo is an innovative, open-source modular mobile robot designed for diverse research applications within indoor environments. Developed at the Institute of Technical Logistics at TUHH, Hamburg, Germany, MoMo empowers researchers to explore and innovate in fields such as localization, perception, manipulation and more.

## Key Features

- **Modularity**: Easily swap out top modules to shift between research applications like localization, perception, and manipulation.
- **ROS 2 native**: The complete software stack, including the Maxon EPOS4 motor control, runs on ROS 2 Jazzy on a single onboard computer. No ROS 1 bridge and no second control PC are needed.
- **Omnidirectional**: Four mecanum wheels driven by Maxon motors let MoMo drive forward, sideways and rotate at the same time.
- **Customizability**: Users can attach any sensor of their choice as a top module, allowing for a personalized research tool.

## Modular Concept

MoMo is designed with simplicity and accessibility in mind. It's easy to assemble using standard parts, and its open-source design allows for extensive customization and improvements. Different modules can be developed, such as a perception module equipped with lidar and cameras or a manipulation module featuring a robotic arm. See [Top Modules](5_top_modules.md) for the modules built so far.

<br>

<div style="text-align:center;">
<img src="assets/docking_photo.png" alt="MoMo-Image" style="width:700px;">
</div>

## Media Gallery

<div style="text-align: center;">

<img src="gifs/momo-gif.gif" alt="Exploded View of MoMo" />
<img src="gifs/momo-with-localization-module.gif" alt="Installing Perception Module" />
<img src="gifs/momo-different-modules.gif" alt="Module Swap Demonstration" />
<img src="gifs/momo-frame-assembly.gif" alt="Assembly of Base Frame" />

</div>

## What's New

The previous version of MoMo needed two computers: an Intel NUC ran the Maxon motors in ROS 1 Noetic, and the main PC ran ROS 2 Humble and talked to it through `ros1_bridge`. Since the EPOS4 drives are now controlled directly from ROS 2 through `ros2_canopen`, everything runs on the main PC:

- **One computer** instead of two: no NUC, no SSH setup between computers, no Ethernet link between them.
- **No ROS 1**: no `ros1_bridge`, no mixed sourcing of ROS 1 and ROS 2.
- **Automatic start**: systemd services bring up CAN, the motors, the lidars and the control stack at boot. No catmux sessions to start by hand.
- **New top module**: a manipulation module with a robotic arm.

The documentation describes the `jazzy` branch. The old two-PC setup remains available on the `humble` and `noetic` branches.

## Get Involved

MoMo is a community-driven project that thrives on your contributions! Here’s how you can get involved:

- **Build Your Own MoMo**: Follow our detailed documentation to build and customize your MoMo.
- **Contribute**: Enhance MoMo's capabilities by contributing to our [GitHub repository](https://github.com/TUHH-ITL/MoMo). Open pull requests or tackle existing issues.
- **Support and Queries**: If you encounter any issues or have suggestions, please [open an issue](https://github.com/TUHH-ITL/MoMo/issues) on our GitHub repository. For additional support or inquiries, you can also contact Markus at [markus.knitt@tuhh.de](mailto:markus.knitt@tuhh.de).

Join us in advancing the field of robotics through open-source collaboration and innovation!

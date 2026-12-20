## Setting Up Real Hardware

Jacob's Ladder runs on an NVIDIA Jetson companion computer with PX4 as the flight controller firmware. The real hardware uses an ARK Electronics Jetson platform, while most development and simulation is done in Docker.

### Hardware Requirements

The hardware listed in the project documentation includes:

- NVIDIA Jetson companion computer
- Pixhawk Cube Orange+
- ARKFlow optical flow sensor
- OAK-D Pro camera

The older setup used a USB-to-TTL converter. This was removed as part of the changes to the Jetson setup and is no longer a hardware requirement.

### Setting Up the Companion Computer

#### JetPack

The Jetson setup is based on JetPack 6.2, which uses Ubuntu 22.04 and CUDA 12.6. The original Orin Nano developer kit and its microSD card image are not the same as the ARK Electronics platform, so the developer kit instructions no longer belong in this guide.

#### Adding Our Packages

The simulation environment is Dockerized, but the Jetson uses a native Linux environment. The scripts in [`installation_scripts`](../installation_scripts) keep track of the packages needed outside the simulation container.

| Script | Purpose |
| --- | --- |
| `base_tools.sh` | Common development tools |
| `ros2_humble.sh` | ROS 2 Humble packages |
| `install_opencv.sh` | OpenCV dependencies |
| `drone_packages.sh` | Additional ROS 2 dependencies |
| `python_packages.sh` | Python environment and dependencies |

The `px4-ros2-interface-lib` submodule now points to a fork with the project's changes. The old `patch.diff` file is no longer needed.

The OpenCV included with the ARK JetPack image is not the same build used by Jacob's Ladder. The repository maintains its own OpenCV 4.10.0 build with CUDA and contrib support. The standard `opencv-python` wheel is intentionally left out of the Python dependencies because it conflicts with this build.

#### Additional Packages

The project also uses `tmux` for managing terminal sessions, `ros-humble-rosbag2-storage-mcap` for MCAP recordings, and `ros-humble-depthai-ros-v3` for DepthAI support.

### Flight Controller Firmware

The project uses PX4 v1.16.0 as its recommended baseline. Previous firmware builds are stored in `config/firmware`, along with other configuration artifacts. These builds are versioned separately from the companion computer software.

### Python Virtual Environment

There is now one Python virtual environment for the entire repository, rather than a separate environment for each package. It's managed by uv and lives in `.venv` at the root of Jacob_Ladder.

The project uses Python 3.10. Dependencies are listed in [`pyproject.toml`](../pyproject.toml), with their resolved versions stored in [`uv.lock`](../uv.lock).

The environment has access to system site packages so that ROS 2 and other system Python libraries remain available. The Python installation script also adds an activation snippet to `.bashrc`, so the environment is available in new terminals.

### CUDA

JetPack 6.2 provides the CUDA 12.6 baseline used by the repository. The Python dependencies for ARM64 are pinned to this version of the JetPack stack. CUDA 13.2, which was mentioned in the older guide, is not the version targeted by the current dependency configuration.

### Communication Flow

ROS 2 is used on the companion computer and PX4 runs on the flight controller. The project uses Micro XRCE-DDS as the bridge between the two software environments. QGroundControl communicates with PX4 using MAVLink and serves as the ground control interface.

The old USB-to-TTL wiring diagram and serial setup have been removed since they describe the previous hardware configuration.

## Setting Up Real Hardware

Jacob's Ladder uses an NVIDIA Jetson as the companion computer and PX4 as the flight controller firmware. The companion computer runs ROS 2 Humble. Most development and simulation is done in Docker, but the Jetson uses a native Linux installation.

### Hardware Requirements

- NVIDIA Jetson on an ARK Electronics platform
- Pixhawk Cube Orange+ (the controller listed in the original hardware documentation)
- ARKFlow optical flow sensor or another pose estimation source
- OAK-D Pro camera

The older setup used a USB-to-TTL converter. It was removed in commit `eace3d2` and is no longer a hardware requirement.

### Setting Up the Companion Computer

**Estimated setup time:** 5 minutes for gathering supplies.

For the initial Linux desktop setup, it helps to have:

- A second computer
- USB keyboard and mouse
- A monitor and a compatible display cable, if using a local desktop
- Internet access (Ethernet is preferable for large downloads)
- Storage appropriate for the installed Jetson image, with room for the repository and dependency builds

#### JetPack

The repository currently targets JetPack 6.2. This release is based on Ubuntu 22.04 and includes CUDA 12.6. The original version of this guide was written around the NVIDIA Orin Nano Super Developer Kit and its microSD image, rather than the ARK platform.

The Jetson module and carrier board determine which system image and storage options apply. The standard Orin Nano developer kit image is not necessarily the same as the ARK image.

On an existing Linux installation, the following commands are useful for checking which operating system and software versions are present:

```bash
uname -m
cat /etc/os-release
python3 --version
```

The architecture on the Jetson is `aarch64`, and the project uses Python 3.10. The CUDA version targeted by the Python dependencies is 12.6, not 13.2 as mentioned in the old guide.

#### Adding the Repository

The project is kept in the [Jacob_Ladder repository](https://github.com/CursedRock17/Jacob_Ladder). The native and Docker environments share as many dependencies as possible, although some of the hardware-specific packages are different.

The repository includes Git submodules. In particular, `px4-ros2-interface-lib` points to a fork containing the project's changes to the upstream library. The old `patch.diff` file is no longer part of the setup. See the [submodule notes in the README](../README.md#about-the-px4-ros2-interface-lib-submodule) for the background on this change.

#### Adding Our Packages

**Estimated setup time:** Around 2 hours, mostly spent building OpenCV.

The simulation environment is already Dockerized, so there is no need to create a second Docker environment for the Jetson. The native installation has its own set of scripts in [`installation_scripts`](../installation_scripts).

| Script               | What it does                                                                                             |
| -------------------- | -------------------------------------------------------------------------------------------------------- |
| `base_tools.sh`      | Installs common Linux development tools and Python prerequisites.                                        |
| `ros2_humble.sh`     | Installs ROS 2 Humble and development tools, including colcon and vcstool.                               |
| `python_packages.sh` | Creates the shared Python environment and syncs the dependencies with uv.                                |
| `install_opencv.sh`  | Builds the project's CUDA-enabled OpenCV from source.                                                    |
| `drone_packages.sh`  | Contains the remaining project-specific ROS 2 dependencies.                                              |
| `setup_system.py`    | Provides a resumable system setup workflow, so completed steps do not need to be repeated unnecessarily. |

The Python environment and OpenCV installation are related: the OpenCV script places its Python bindings in the repository's `.venv` directory. See the Python Virtual Environment section below for more information.

#### OpenCV on the Jetson

**Estimated setup time:** 60–120 minutes on an Orin NX, with about 10 GB of disk space needed for the build. Actual times depend on the hardware.

The OpenCV that ships with the ARK JetPack image is not the same as the one used by this repository. There are several OpenCV versions that may be present on the system:

| OpenCV installation            | Version                                       | CUDA support | Contrib modules       |
| ------------------------------ | --------------------------------------------- | ------------ | --------------------- |
| Ubuntu system packages         | 4.5.4d                                        | No           | No ArUco module       |
| ARK/JetPack packages           | 4.8.0                                         | No           | No ArUco module       |
| Standard `opencv-python` wheel | 4.9.0.80 in the image described in the README | No           | Not the project build |
| Project source build           | 4.10.0 by default                             | Yes          | Included              |

The project builds OpenCV from source because the default JetPack build does not have the CUDA and contrib modules used by the repository. The source build also provides Python bindings for the shared virtual environment.

There are a couple of things worth knowing about the different installations:

- The Ubuntu OpenCV packages are used by ROS packages such as `cv_bridge` and `image_geometry`. Removing them can remove those ROS packages as well.
- The standard `opencv-python` wheel is CPU-only and can shadow the CUDA-enabled build. This is why it is deliberately excluded from `pyproject.toml`, including the transitive dependency from `ultralytics`.
- Mixing OpenCV versions in the same process can cause compatibility issues. The repository includes `vision_opencv` so the ROS libraries can use a consistent OpenCV version.
- Older OpenCV releases can have trouble detecting the version of cuDNN included in JetPack 6.2. This does not mean that CUDA itself is missing.

The [OpenCV section of the README](../README.md#opencv-on-the-jetson) has more detail about the different versions, Python bindings, and build behavior.

#### Additional Packages

A few other packages are useful on the Jetson:

| Package                           | Purpose                                                                 |
| --------------------------------- | ----------------------------------------------------------------------- |
| `tmux`                            | Keeps terminal sessions organized and allows sessions to be reattached. |
| `ros-humble-rosbag2-storage-mcap` | Adds support for the MCAP format used by rosbag2.                       |
| `ros-humble-depthai-ros-v3`       | Provides ROS 2 integration for DepthAI cameras.                         |

#### Environment Setup

ROS 2 Humble is installed under `/opt/ros/humble`. The repository also has a workspace environment and a shared Python environment. The system environment and the workspace overlay are separate: the overlay contains the packages built from the repository.

The Python installation script adds an activation snippet to `~/.bashrc`, which makes the repository's virtual environment available in new Bash terminals. This replaces the older approach of managing an environment inside each individual Python package.

### Flight Controller Firmware

Jacob's Ladder uses PX4, with v1.16.0 as the recommended version in the README. The repository also contains previous firmware artifacts and configuration files in `config/firmware`.

PX4 firmware and the Jetson software are separate. The firmware runs on the flight controller, while the ROS 2 packages and Python libraries run on the Jetson. Updating the Python environment or the Jetson operating system does not update PX4 firmware.

The version in the README is a project baseline, rather than a record of the firmware currently installed on every vehicle.

### Python Virtual Environment

The project now uses one Python virtual environment for the entire repository. There is no need for a separate `venv` directory inside each Python package.

The environment is managed by uv, uses Python 3.10, and is stored in `.venv` at the root of Jacob_Ladder. The [`pyproject.toml`](../pyproject.toml) file defines the dependencies, and [`uv.lock`](../uv.lock) records their resolved versions.

The environment is created with system site packages enabled. This is important because ROS 2, `cv_bridge`, and some of the JetPack Python libraries are installed outside the virtual environment. A completely isolated Python environment would not be able to see those packages.

The Python installation script handles environment creation, dependency synchronization, and the shell activation snippet. The project includes PyTorch, torchvision, and ultralytics as part of its regular Python dependency set.

### CUDA

CUDA is included in the JetPack software stack. The current ARM64 PyTorch and torchvision dependencies in `pyproject.toml` target JetPack 6.2 and CUDA 12.6.

The repository also includes `jetson-cudss-bootstrap`, a small Python workspace package that handles loading the cuDSS runtime libraries required by its PyTorch wheels.

If you are comparing software versions, `nvcc --version` reports the version of the CUDA compiler when it is installed and available on your PATH. The compiler version, Python package version, and JetPack version are different pieces of information, so it helps to record them separately.

The OpenCV CUDA build and CUDA-enabled PyTorch are also separate. Having one does not necessarily mean that the other has CUDA support.

### Wiring

The USB-to-TTL converter shown in older versions of this guide is no longer used. The previous wiring diagram described that older hardware configuration and has been removed.

### Communication Flow

ROS 2 runs on the Jetson, and PX4 runs on the flight controller. Micro XRCE-DDS provides the bridge between the two software environments.

#### RC Handset and Ground Control

The RC handset and QGroundControl serve different purposes. The handset is the manual operator interface, while QGroundControl is the ground control application used to view information from PX4. QGroundControl communicates with PX4 using MAVLink, which is separate from the ROS 2 interface.

### Serial Port Setup

The companion computer's communication interface changed when the USB-to-TTL converter was removed. The serial configuration in the old guide applied to the previous hardware setup and should not be treated as the current wiring reference.

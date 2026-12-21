<div align="center">
  <h1>QRB ROS Transport</h1>
  <p align="center">
  </p>
  <p>QRB ROS Transport is designed for zero-copy transporting ROS messages on Qualcomm robotics platforms.</p>

  <a href="https://ubuntu.com/download/qualcomm-iot" target="_blank"><img src="https://img.shields.io/badge/Qualcomm%20Ubuntu-E95420?style=for-the-badge&logo=ubuntu&logoColor=white" alt="Qualcomm Ubuntu"></a>
  <a href="https://docs.ros.org/en/lyrical/" target="_blank"><img src="https://img.shields.io/badge/ROS%20Lyrical-1c428a?style=for-the-badge&logo=ros&logoColor=white" alt="Lyrical"></a>

</div>

> [!NOTE]
> This repository targets ROS 2 Lyrical.
> Building requires CMake 3.20+ and a compiler with C17 / C++20 support (the default on Lyrical).

---

## 👋 Overview

The [qrb_ros_transport](https://github.com/qualcomm-qrb-ros/qrb_ros_transport) is designed for zero-copy transporting ROS messages on Qualcomm robotics platforms.

It is implemented based on [REP 2007](https://ros.org/reps/rep-2007.html), which provides interfaces to define methods for serializing custom types and/or using those types in intra-process communication without conversion.

<div align="center">
  <img src="./docs/assets/architecture.png" alt="architecture">
</div>

<br>

The `qrb_ros_transport` sends image DMA buffer file descriptors (fd) between ROS nodes, rather than sending the image data itself.

Hardware accelerators, such as cameras, GPUs, and EVA, share image data zero-copy through mmap DMA buffers.

## 🔎 Table of contents
  * [Supported types](#-supported-types)
  * [Supported targets](#-supported-targets)
  * [Installation](#-installation)
  * [Usage](#-usage)
  * [Build from source](#-build-from-source)
  * [Contributing](#-contributing)
  * [Contributors](#%EF%B8%8F-contributors)
  * [License](#-license)

## ⚓ Supported types

| QRB ROS Transport Type          | ROS Interfaces          |
| :------------------------------- | :----------------------- |
| [qrb_ros::transport::type::Image](./qrb_ros_transport_image_type/include/qrb_ros_transport_image_type/image.hpp) | [sensor_msgs::msg::Image](https://github.com/ros2/common_interfaces/blob/rolling/sensor_msgs/msg/Image.msg) |
| [qrb_ros::transport::type::Imu](./qrb_ros_transport_imu_type/include/qrb_ros_transport_imu_type/imu.hpp) | [sensor_msgs::msg::Imu](https://github.com/ros2/common_interfaces/blob/rolling/sensor_msgs/msg/Imu.msg) |
| [qrb_ros::transport::type::PointCloud2](./qrb_ros_transport_point_cloud2_type/include/qrb_ros_transport_point_cloud2_type/point_cloud2.hpp) | [sensor_msgs::msg::PointCloud2](https://github.com/ros2/common_interfaces/blob/rolling/sensor_msgs/msg/PointCloud2.msg) |


## 🎯 Supported targets

<table >
  <tr>
    <th>Development Hardware</th>
    <td>Qualcomm Dragonwing™ IQ-9075 EVK</td>
  </tr>
  <tr>
    <th>Hardware Overview</th>
    <th><a href="https://www.qualcomm.com/products/internet-of-things/industrial-processors/iq9-series/iq-9075"><img src="https://s7d1.scene7.com/is/image/dmqualcommprod/dragonwing-IQ-9075-EVK?$QC_Responsive$&fmt=png-alpha" width="160"></a></th>
  </tr>
</table>

---

## ✨ Installation

> [!IMPORTANT]
> **PREREQUISITES**: The following steps need to be run on **Qualcomm Ubuntu** and **ROS Lyrical**.<br>
> Refer to [Install Ubuntu on Qualcomm IoT Platforms](https://ubuntu.com/download/qualcomm-iot) and [Install ROS Lyrical](https://docs.ros.org/en/lyrical/index.html) to set up your environment. <br>
> For Qualcomm Linux, please check out the [Qualcomm Intelligent Robotics Product SDK](https://docs.qualcomm.com/bundle/publicresource/topics/80-70018-265/introduction_1.html?vproduct=1601111740013072&version=1.4&facet=Qualcomm%20Intelligent%20Robotics%20Product%20(QIRP)%20SDK) documents.

Add Qualcomm IOT PPA for Ubuntu:

```bash
sudo add-apt-repository ppa:ubuntu-qcom-iot/qcom-ppa
sudo add-apt-repository ppa:ubuntu-qcom-iot/qirp
sudo apt update
```

Install Debian package:

```bash
sudo apt install ros-lyrical-qrb-ros-transport-*
```

## 🚀 Usage

This section shows how to use `qrb_ros_transport` in your projects, Here, we use `qrb_ros::transport::type::Image` as an example.

Add the dependencies in your `package.xml`:

```xml
<depend>qrb_ros_transport_image_type</depend>
```

Use `ament_cmake_auto` to find dependencies in your `CMakeLists.txt`:

```cmake
find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()
```

<details open><summary>Using adapted types in your ROS node</summary>

```c++
#include "qrb_ros_transport_image_type/image.hpp"

// Create message
auto msg = std::make_unique<qrb_ros::transport::type::Image>();
msg->header = std_msgs::msg::Header();
msg->width = width;
msg->height = height;
msg->encoding = "nv12";

// Allocate dmabuf for message
auto dmabuf = lib_mem_dmabuf::DmaBuffer::alloc(size, "/dev/dma_heap/system");
// ... set data to dmabuf
msg->dmabuf = dmabuf;

// Publish message
pub->publish(std::move(msg));
```
</details>

---

## 👨‍💻 Build from source

### Dependencies
Install dependencies `ros-dev-tools`:

```shell
sudo add-apt-repository ppa:ubuntu-qcom-iot/qcom-ppa
sudo add-apt-repository ppa:ubuntu-qcom-iot/qirp
sudo apt update

sudo apt install ros-dev-tools \
  ros-lyrical-lib-mem-dmabuf \
  ros-lyrical-pcl-conversions
```

### Build
Download the source code and build it with colcon

```bash
source /opt/ros/lyrical/setup.bash
git clone https://github.com/qualcomm-qrb-ros/qrb_ros_transport.git
colcon build
```

### Automated tests and manual examples

```bash
source install/setup.bash
colcon test --packages-select qrb_ros_transport_imu_type qrb_ros_transport_image_type \
  qrb_ros_transport_point_cloud2_type qrb_ros_transport_test --return-code-on-test-failure
colcon test-result --verbose
```

The IMU tests use synthetic data to check conversion of the header and all six sensor
axes, missing sensor data, and intra-process delivery with a five-second deadline.
Image utility tests check alignment and supported formats without a DMA heap.

The `imu_test_pub/sub` and `image_test_pub/sub` programs are manual examples, built
when `BUILD_TESTING` is enabled, rather than GTest cases. They intentionally keep
spinning and should be stopped with Ctrl+C. For example, run
`ros2 run qrb_ros_transport_imu_type qrb_ros_transport_imu_type_imu_test_sub`
and the corresponding `_pub` executable in separate terminals. Image examples
require `/dev/dma_heap/system`, an NV12 fixture at `/data/src.yuv`, and writable
`/data/dump`; automated CI does not validate this board-dependent DMA path.

## 🤝 Contributing

We love community contributions! Get started by reading our [CONTRIBUTING.md](CONTRIBUTING.md).<br>
Feel free to create an issue for bug report, feature requests or any discussion💡.

## ❤️ Contributors

Thanks to all our contributors who have helped make this project better!

<table>
  <tr>
    <td align="center"><a href="https://github.com/penww"><img src="https://avatars.githubusercontent.com/u/97950764?v=4" width="100" height="100" alt="penww"/><br /><sub><b>penww</b></sub></a></td>
    <td align="center"><a href="https://github.com/quic-zhanlin"><img src="https://avatars.githubusercontent.com/u/88314584?v=4" width="100" height="100" alt="quic-zhanlin"/><br /><sub><b>quic-zhanlin</b></sub></a></td>
    <td align="center"><a href="https://github.com/jiaxshi"><img src="https://avatars.githubusercontent.com/u/147487233?v=4" width="100" height="100" alt="jiaxshi"/><br /><sub><b>jiaxshi</b></sub></a></td>
    <td align="center"><a href="https://github.com/quic-zhaoyuan"><img src="https://avatars.githubusercontent.com/u/164289792?v=4" width="100" height="100" alt="quic-zhaoyuan"/><br /><sub><b>quic-zhaoyuan</b></sub></a></td>
  </tr>
</table>

## 📜 License

Project is licensed under the [BSD-3-Clause](https://spdx.org/licenses/BSD-3-Clause.html) License. See [LICENSE](./LICENSE) for the full license text.

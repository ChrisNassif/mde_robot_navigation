# Live RealSense D457 Mapping on the Jetson (ROS 2 + Nvblox + Foxglove)

These are the commands used to generate a live 3D map from the backup Intel RealSense D457 on Jetson and view the map in Foxglove Desktop on a separate laptop over Wi-Fi.

Start at [Run the mapping](#run-the-mapping-already-installed). The installation section afterwards is just so the installation steps were written down somewhere.

This is a stationary-camera, depth-only Nvblox test. It does not run cuVSLAM, estimate camera motion, launch Nav2, or use the final Orbbec Gemini 2 XL. You can move the camera during this test, however the result in Foxglove is that it will the environment will move around the camera, rather than the camera move through the environment. No accumulated map is created. Foxglove only shows a recreation of what the camera immediately sees.

## Tested setup

| Item | Configuration |
|---|---|
| Computer | NVIDIA Jetson Orin Nano Super (8 GB unified memory) |
| OS | Ubuntu 24.04, ARM64 |
| JetPack / L4T | 7.2.1 / R39.2.1 |
| ROS 2 | Jazzy |
| Isaac ROS / Nvblox | Isaac ROS release 4.6, installed from NVIDIA apt packages |
| Camera | Borrowed Intel RealSense D457; it may identify as a D455 in its current USB debug mode |
| RealSense SDK (`librealsense`) | v2.56.3, compiled with `--force_rsusb` |
| RealSense ROS wrapper | `realsense-ros` tag `r/4.56.3` |
| Camera settings | Depth only, 640 x 480 at 15 FPS; color/IR/point cloud disabled |
| Visualization | Foxglove Bridge on the Jetson; Foxglove Desktop on a laptop |
| Network | Both devices on the same reachable Wi-Fi network; WebSocket port `8765` |
| Isaac ROS workspace | `~/workspaces/isaac_ros-dev` (`$ISAAC_ROS_WS`) |

## Run the mapping

### 1. Connect everything

1. Plug the RealSense D457 directly into the Jetson with a USB 3.0 (or higher) data-capable USB cable
2. Ensure the Jetson and the Foxglove laptop are on the same WiFi network
3. Log into the Jetson. It can use either the graphical desktop, or the text console via tmux, or SSH
4. If using the text console, start `tmux`:

```bash
tmux new -As mapping
```

To get four terminals visible in a 2 x 2 grid:

- Press **Ctrl+B**, release the keys, then press **%** to split left/right.
- In the right pane, press **Ctrl+B**, then **"** to split top/bottom.
- Press **Ctrl+B**, then **Left Arrow** to select the large left pane, then **Ctrl+B**, then **"** to split it.
- Use **Ctrl+B**, then an arrow key to switch between panes. **Ctrl+B**, then **Z** zooms a pane; repeat to restore the grid.

**Important:** In each tmux pane that runs ROS commands, initialize the environment first:

```bash
isaac-ros activate
source "$ISAAC_ROS_WS/install/setup.bash"
```

The commands below use four window panes, one for each continuously running process. Leave each command running while starting the next pane.

### 2. Top-left pane: RealSense depth camera

```bash
isaac-ros activate
source "$ISAAC_ROS_WS/install/setup.bash"

ros2 launch realsense2_camera rs_launch.py \
  enable_depth:=true \
  enable_color:=false \
  enable_infra1:=false \
  enable_infra2:=false \
  pointcloud.enable:=false \
  depth_module.depth_profile:=640x480x15
```


### 3. Top-right pane: fixed camera transform

This tells Nvblox that the stationary camera is at the origin of the `odom` coordinate frame. The RealSense driver provides the camera's own optical-frame transforms.

```bash
isaac-ros activate
source "$ISAAC_ROS_WS/install/setup.bash"

ros2 run tf2_ros static_transform_publisher \
  --x 0 --y 0 --z 0 \
  --roll 0 --pitch 0 --yaw 0 \
  --frame-id odom \
  --child-frame-id camera_link
```


### 4. Bottom-left pane: Start Nvblox with relevant topics from the custom Python file

```bash
isaac-ros activate
source "$ISAAC_ROS_WS/install/setup.bash"

ros2 launch ~/nvblox_static_d457.launch.py
```

This is the custom launch file that Austen made, which starts Nvblox with the live RealSense depth topics.

If `~/nvblox_static_d457.launch.py` does not exist on the Jetson, you can use the file in the github repo at:

```text
ros_packages/robot_navigation_launch/robot_navigation_launch/nvblox_static_d457.launch.py
```

From the root directory of a local clone of this GitHub repository, copy it to the location used in the command above:

```bash
cp ros_packages/robot_navigation_launch/robot_navigation_launch/nvblox_static_d457.launch.py \
  ~/nvblox_static_d457.launch.py
```


### 5. Bottom-right pane: Foxglove Bridge

```bash
isaac-ros activate
source "$ISAAC_ROS_WS/install/setup.bash"

ros2 launch foxglove_bridge foxglove_bridge_launch.xml \
  address:=0.0.0.0 port:=8765
```

On the Jetson, get its IP address with:

```bash
hostname -I
```

On the operator laptop, open Foxglove Desktop and choose **Open connection → Foxglove WebSocket**. Enter:

```text
ws://<JETSON_IP>:8765
```

Replace `<JETSON_IP>` with the actual Jetson IP address.

In Foxglove on the operator laptop:

1. Open a 3D panel and set the fixed/display frame to **`odom`**.
2. Enable the Nvblox geometry topic, typically **`/nvblox_node/tsdf_layer`**
3. If the Nvblox voxel/mesh topic is not rendered, install/enable NVIDIA's **Nvblox Foxglove** extension in Foxglove Desktop.
4. Optionally show **`/nvblox_node/static_esdf_pointcloud`** to view the horizontal obstacle-distance slice. You can disable this or the 3D panel's grid to reduce clutter.

The actual 3D map should update continuously as long as all four processes remain running. The reconstruction will not have camera RGB colors because this test intentionally disables color input.



### 6. How to change the voxel resolution

Voxel size is the side length of a cube in meters. Smaller values give finer detail but usually need more GPU memory and processing time.

| `voxel_size` | Resolution |
|---|---|
| `0.10` | 10 cm |
| `0.05` | 5 cm (original working test) |
| `0.025` | 2.5 cm |
| `0.01` | 1 cm; much heavier on an 8 GB Jetson |

1. In the Nvblox pane only, press **Ctrl+C** to stop Nvblox. Leave the camera, static TF, and Foxglove Bridge running.
2. Edit the Python launch file:

   ```bash
   nano ~/nvblox_static_d457.launch.py
   ```

3. Find the `parameters=[base_config, {...}]` section, or the dictionary of Nvblox parameters, and change the **`voxel_size`** entry. For example:

   ```python
   parameters=[
       base_config,
       {
           'voxel_size': 0.10,  # 10 cm
           'global_frame': 'odom',
           # other parameters ...
       },
   ],
   ```


4. Save in Nano: **Ctrl+O**, Enter, **Ctrl+X**.
5. Restart Nvblox:

   ```bash
   ros2 launch ~/nvblox_static_d457.launch.py
   ```

6. From another terminal pane in the same Isaac ROS environment, you can confirm the runtime value:

   ```bash
   ros2 param get /nvblox_node voxel_size
   ```

   For a 10 cm configuration, it should report **`Double value is: 0.1`**. Also check Nvblox's startup message for **`voxel size 0.1`**.


## Optional: Run without a GUI

If you want to disable the desktop GUI to leave more RAM for mapping, run on the Jetson:

```bash
sudo systemctl set-default multi-user.target
sudo reboot
```

Log in at the local text console after reboot and use `tmux` as described above earlier. The GUI is not required for Foxglove Bridge. To restore the desktop:

```bash
sudo systemctl set-default graphical.target
sudo reboot
```

These commands change the default boot target until you reverse them. Rebooting stops the old tmux processes.

## Troubleshooting

| Problem | What to check |
|---|---|
| Foxglove shows no live map | Are the camera, TF, Nvblox, and Foxglove Bridge processes all running? Is Foxglove connected to the Jetson's current IP on port `8765`? |
| Camera fails to start or has no depth images | Run `lsusb -t`; check USB connection and bandwidth; confirm camera is in depth-only mode with `640x480x15`. |
| `/nvblox_node` is missing | Activate the proper ROS / Isaac ROS environment in the querying pane; check if Nvblox exited or crashed. |
| Nvblox reports `0.05` after changing the file | Stop old Nvblox processes; confirm the right Python file is being launched; use `ros2 param get` rather than judging by Foxglove cube appearance. |
| Map looks wrong when moving camera | Expected: this test uses a **fixed** transform, not cuVSLAM. Keep the camera stationary. |
| cuVSLAM or `infra2` not working | Not required for this depth-only pipeline. Stereo VSLAM was not part of the successful live mapping test. |
| Nvblox runs out of RAM at small voxels | Return to `0.05` or `0.10`; close unused workloads; monitor `tegrastats`. |
| Plane or colored grid obscures 3D scene | Hide Foxglove's Grid layer and/or the Nvblox ESDF point-cloud/marker topics. This does not change the underlying 3D map. |

## Full installation (one-time setup; not required to run on our already-configured Jetson)

The commands here document the versions and process used in the terminal history. They are specific to **Ubuntu 24.04 + ROS 2 Jazzy + Isaac ROS 4.6 on our Jetson**. Do not apply them blindly to a different JetPack or Ubuntu version. Installing NVIDIA/ROS dependencies may change existing OpenCV/JetPack packages; inspect apt's proposed changes before accepting them.


### Installation steps for the Intel RealSense SDK and ROS 2 camera driver



```text
RealSense ROS v4.56.3
Built with LibRealSense v2.56.3
Running with LibRealSense v2.56.3
```

First prepare the tools and RealSense udev permissions:

```bash
sudo apt-get update
sudo apt-get install -y curl wget git usbutils

wget -O /tmp/99-realsense-libusb.rules \
  https://raw.githubusercontent.com/realsenseai/librealsense/v2.56.3/config/99-realsense-libusb.rules

sudo install -m 644 /tmp/99-realsense-libusb.rules \
  /etc/udev/rules.d/99-realsense-libusb.rules

sudo udevadm control --reload-rules
sudo udevadm trigger
```

Download NVIDIA's installation scripts and build `librealsense`:

```bash
export LIBREALSENSE_VERSION=v2.56.3
export REALSENSE_ROS_VERSION=r/4.56.3

mkdir -p /tmp/realsense-setup
cd /tmp/realsense-setup

curl -fLO https://raw.githubusercontent.com/NVIDIA-ISAAC-ROS/isaac-ros-cli/release-4.6/docker/scripts/install-realsense-dependencies.sh
curl -fLO https://raw.githubusercontent.com/NVIDIA-ISAAC-ROS/isaac-ros-cli/release-4.6/docker/scripts/build-librealsense.sh

chmod +x *.sh
sudo ./install-realsense-dependencies.sh
./build-librealsense.sh -v "$LIBREALSENSE_VERSION" --force_rsusb
```

The Jetson already had the NVIDIA CUDA/JetPack tools from the platform setup. NVIDIA's full RealSense guide also lists `sudo apt-get install -y cuda-toolkit` as a prerequisite for a fresh environment.

Build and install the RealSense ROS packages as Debian packages:

```bash
source /opt/ros/jazzy/setup.bash
cd /tmp

git clone --depth 1 -b r/4.56.3 \
  https://github.com/realsenseai/realsense-ros.git

sudo apt-get install -y devscripts dh-make python3-bloom fakeroot

# Run 'sudo rosdep init' once on a fresh ROS installation, if not initialized.
rosdep update
rosdep install -y \
  --from-paths /tmp/realsense-ros \
  --skip-keys librealsense2 \
  --ignore-src
```

Install the message and description packages before the camera wrapper:

```bash
for pkg in realsense2_camera_msgs realsense2_description; do
  cd "/tmp/realsense-ros/$pkg"
  bloom-generate rosdebian
  fakeroot debian/rules binary
  cd /tmp/realsense-ros
  sudo apt-get install -y ./*.deb
  rm ./*.deb
done
```

Build the camera wrapper (the two `sed` commands match the workaround applied during our installation):

```bash
cd /tmp/realsense-ros/realsense2_camera
bloom-generate rosdebian

sed -i \
  's/dh_shlibdeps -/dh_shlibdeps --dpkg-shlibdeps-params=--ignore-missing-info -/g' \
  debian/rules

sed -i 's/ros-jazzy-librealsense2, //g' debian/control

fakeroot debian/rules binary
cd /tmp/realsense-ros
sudo apt-get install -y ./*.deb
```

Verify the RealSense packages are available:

```bash
command -v rs-enumerate-devices
rs-enumerate-devices
ros2 pkg prefix realsense2_camera
lsusb -t
```

A USB 3.0 (or higher) cable is preferable.


### References

- [Existing team installation instructions](things_to_install.md)
- [NVIDIA Isaac ROS 4.6 RealSense installation guide](https://nvidia-isaac-ros.github.io/v/release-4.6/getting_started/sensors/realsense_setup.html)
- [NVIDIA Isaac ROS 4.6 Nvblox documentation](https://nvidia-isaac-ros.github.io/v/release-4.6/repositories_and_packages/isaac_ros_nvblox/index.html)
- [Foxglove 3D panel documentation](https://docs.foxglove.dev/docs/visualization/panels/3d)

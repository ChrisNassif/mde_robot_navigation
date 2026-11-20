# Live RealSense D457 Mapping on the Jetson (ROS 2 + Nvblox + Foxglove)

These are the commands used to generate a **live 3D map from a borrowed Intel RealSense D457** on the team's NVIDIA Jetson Orin Nano Super and view the map in **Foxglove Desktop on a separate laptop over Wi-Fi**.

**If the Jetson is already configured, start at [Run the mapping](#run-the-mapping-already-installed).** The installation section is mainly for recovering or setting up another Jetson.

This is a **stationary-camera, depth-only Nvblox test**. It does **not** run cuVSLAM, estimate camera motion, launch Nav2, or use the final Orbbec Gemini 2 XL. The camera must **not move while mapping** because its position is supplied by a fixed transform. The Orbbec driver and final moving-robot pipeline have not yet been tested in this setup.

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

The initial Isaac ROS / Nvblox / recorded-camera-dataset installation is also recorded in [`things_to_install.md`](things_to_install.md). That guide covers a **different, rosbag-based demo**, not the live depth-only camera test below.

## Run the mapping (already installed)

### 1. Connect everything

1. Plug the RealSense D457 directly into the Jetson with a data-capable USB cable, preferably using USB 3.x. Keep the camera in one position throughout the test.
2. Ensure the Jetson and the Foxglove laptop can communicate over the network.
3. Log into the Jetson. It can use either the graphical desktop or the text console; SSH is **not required**.
4. If using the text console, start `tmux`:

```bash
tmux new -As mapping
```

To get four terminals visible in a 2 x 2 grid:

- Press **Ctrl+B**, release the keys, then press **%** to split left/right.
- In the right pane, press **Ctrl+B**, then **"** to split top/bottom.
- Press **Ctrl+B**, then **Left Arrow** to select the large left pane, then **Ctrl+B**, then **"** to split it.
- Use **Ctrl+B**, then an arrow key to switch between panes. **Ctrl+B**, then **Z** zooms a pane; repeat to restore the grid.

**Important:** In *each* tmux pane that runs ROS commands, initialize the environment first:

```bash
isaac-ros activate
source "$ISAAC_ROS_WS/install/setup.bash"
```

The commands below use **four panes**, one for each continuously running process. Leave each command running while starting the next pane.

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

Look for **`RealSense Node Is Up!`** in the startup output. The depth image topic in this setup is:

```text
/camera/camera/depth/image_rect_raw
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

**Do not move the camera** while this transform is being used. There is no live localization in this experiment.

### 4. Bottom-left pane: Nvblox mapping

```bash
isaac-ros activate
source "$ISAAC_ROS_WS/install/setup.bash"

ros2 launch ~/nvblox_static_d457.launch.py
```

This is the custom launch file that starts Nvblox with the live RealSense depth topics. It does **not** start the camera or TF publisher for you.

If `~/nvblox_static_d457.launch.py` does not exist on a different Jetson, use the companion file committed with this document at:

```text
ros_packages/robot_navigation_launch/robot_navigation_launch/nvblox_static_d457.launch.py
```

From the root directory of a local clone of this GitHub repository, copy it to the location used in the command above:

```bash
cp ros_packages/robot_navigation_launch/robot_navigation_launch/nvblox_static_d457.launch.py \
  ~/nvblox_static_d457.launch.py
```

**Note:** The repository copy is a reconstruction of the working launch configuration, not a byte-for-byte export of the original file on the Jetson. If the original file exists, **back it up and compare it** before replacing it. The existing Jetson file is the one that produced the successful live map.

By default, the provided copy requests **0.05 m (5 cm) voxels**, uses `odom` as the map frame, disables RGB integration, and disables radius-based map clearing.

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

On the **laptop**, open **Foxglove Desktop** and choose **Open connection → Foxglove WebSocket**. Enter:

```text
ws://<JETSON_IP>:8765
```

Replace `<JETSON_IP>` with the actual Jetson IP address. The Jetson does **not** need to run Foxglove Desktop; only Foxglove Bridge runs on the Jetson.

In Foxglove:

1. Open a **3D** panel and set the fixed/display frame to **`odom`**.
2. Enable the Nvblox geometry topic, typically **`/nvblox_node/tsdf_layer`** (or `/nvblox_node/mesh` if using its mesh display).
3. If the Nvblox voxel/mesh topic is not rendered, install/enable NVIDIA's **Nvblox Foxglove** extension in Foxglove Desktop.
4. Optionally show **`/nvblox_node/static_esdf_pointcloud`** to view the horizontal obstacle-distance slice. You can disable this or the 3D panel's grid to reduce clutter.

The actual 3D map should update continuously as long as all four processes remain running. The reconstruction will not have camera RGB colors because this test intentionally disables color input.

### 6. Check that the pipeline is running (optional)

Open an additional tmux window with **Ctrl+B**, then **C**, or temporarily stop at an unused prompt. First activate the same Isaac ROS environment:

```bash
isaac-ros activate
source "$ISAAC_ROS_WS/install/setup.bash"

ros2 node list
ros2 topic hz /camera/camera/depth/image_rect_raw
```

Other useful checks (run individually; `ros2 topic hz` keeps running until Ctrl+C):

```bash
ros2 param get /nvblox_node voxel_size
ros2 topic info -v /nvblox_node/tsdf_layer
ros2 topic list | grep nvblox
```

If you get **`Node not found`** despite Foxglove displaying data, check that the terminal is in the **correct Isaac ROS workspace/environment** and that Nvblox is still running. This happened during our setup when a terminal was in the wrong workspace.

## Change the voxel resolution

Voxel size is the side length of a cube in meters. Smaller values give finer detail but usually need more GPU memory and processing time.

| `voxel_size` | Resolution |
|---|---|
| `0.10` | 10 cm |
| `0.05` | 5 cm (original working test) |
| `0.025` | 2.5 cm |
| `0.01` | 1 cm; much heavier on an 8 GB Jetson |

1. In the **Nvblox pane only**, press **Ctrl+C** to stop Nvblox. Leave the camera, static TF, and Foxglove Bridge running.
2. Edit the Python launch file that you are **actually launching**:

   ```bash
   nano ~/nvblox_static_d457.launch.py
   ```

3. Find the `parameters=[base_config, {...}]` section, or the dictionary of Nvblox parameters, and find/add the **`voxel_size`** entry. For example:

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

   Put the override **after** the base YAML configuration so that it can override the default `0.05` value.

4. Save in Nano: **Ctrl+O**, Enter, **Ctrl+X**.
5. Restart Nvblox:

   ```bash
   ros2 launch ~/nvblox_static_d457.launch.py
   ```

6. From another pane in the **same Isaac ROS environment**, confirm the **runtime** value:

   ```bash
   ros2 param get /nvblox_node voxel_size
   ```

   For a 10 cm configuration, it should report **`Double value is: 0.1`**. Also check Nvblox's startup message for **`voxel size 0.1`**.

**A file containing `'voxel_size': 0.01` does not prove Nvblox is running with 1 cm voxels.** During later experimentation, the file was edited to `0.01` but the running node still reported `0.05`. The cause had not yet been fully resolved in our conversation. If the value stays `0.05`, check that the old Nvblox process has stopped, that the correct file is being launched, and that the override is applied. **Do not treat a resolution change as successful until `ros2 param get` confirms it.**

Each Nvblox restart starts a fresh map. Changing from 5 cm to 1 cm creates potentially **125 times as many voxels per equal, fully represented volume**, though actual GPU memory usage does not necessarily scale by exactly that factor.

To keep the GitHub copy up to date with any changes you make on the Jetson, copy the tested version back into the repository and commit it. Otherwise, editing `~/nvblox_static_d457.launch.py` only changes the Jetson's local copy.

## Optional: measure memory usage or run without a GUI

Nvblox shares the Jetson's unified system memory with the GPU. For memory experiments, run `tegrastats` in another tmux window:

```bash
tegrastats --interval 1000 --logfile ~/headless_005.log
```

Use different log filenames for different voxel sizes and compare runs with the same camera placement and duration. Stop monitoring with Ctrl+C.

If you want to disable the desktop to leave more RAM for mapping, run on the Jetson:

```bash
sudo systemctl set-default multi-user.target
sudo reboot
```

Log in at the **local text console** after reboot and use `tmux` as described above. The GUI is not required for Foxglove Bridge. To restore the desktop:

```bash
sudo systemctl set-default graphical.target
sudo reboot
```

These commands change the **default boot target** until you reverse them. Rebooting stops the old tmux processes. Check that your Wi-Fi or hotspot is available in text mode before relying on remote Foxglove access.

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

### A. Install ROS 2 Jazzy and create the Isaac ROS workspace

Start from a Jetson that already has a compatible NVIDIA JetPack/Ubuntu image:

```bash
sudo apt update
sudo apt install -y software-properties-common curl gnupg git wget
sudo add-apt-repository -y universe
```

Install the ROS apt repository (using the method recorded in the existing repository guide):

```bash
export ROS_APT_SOURCE_VERSION=$(curl -fsSL \
  https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
  | grep -F '"tag_name"' | awk -F '"' '{print $4}')

curl -fL -o /tmp/ros2-apt-source.deb \
  "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.noble_all.deb"

sudo dpkg -i /tmp/ros2-apt-source.deb
sudo apt update
sudo apt install -y ros-jazzy-desktop ros-dev-tools
```

Configure the workspace, checking `.bashrc` before adding duplicate lines:

```bash
mkdir -p ~/workspaces/isaac_ros-dev/src
export ISAAC_ROS_WS="$HOME/workspaces/isaac_ros-dev"
source /opt/ros/jazzy/setup.bash
```

The following two lines may be added **once** to `~/.bashrc` so future terminals have the same values:

```bash
export ISAAC_ROS_WS="$HOME/workspaces/isaac_ros-dev"
source /opt/ros/jazzy/setup.bash
```

### B. Install Isaac ROS CLI, Nvblox, cuVSLAM, and Foxglove Bridge

Add NVIDIA's Isaac ROS 4.6 apt repository:

```bash
curl -fsSL https://isaac.download.nvidia.com/isaac-ros/repos.key \
  | sudo gpg --dearmor -o /usr/share/keyrings/nvidia-isaac-ros.gpg

echo 'deb [signed-by=/usr/share/keyrings/nvidia-isaac-ros.gpg] https://isaac.download.nvidia.com/isaac-ros/release-4.6 noble-jetpack main' \
  | sudo tee /etc/apt/sources.list.d/nvidia-isaac-ros.list

sudo apt update
sudo apt install -y isaac-ros-cli
sudo isaac-ros init venv
```

Refresh your shell's group membership (`newgrp` starts a new shell), or log out and back in:

```bash
newgrp isaac-ros-cli
```

Install the mapping packages (cuVSLAM is installed for later development but **not used** by this depth-only test):

```bash
sudo apt-get install --allow-downgrades \
  ros-jazzy-isaac-ros-visual-slam \
  ros-jazzy-isaac-ros-nvblox
```

On the tested Jetson, this also installed Nvblox example bringup and Foxglove Bridge as dependencies. If they are not present on a fresh installation, install them explicitly:

```bash
sudo apt-get install -y ros-jazzy-nvblox-examples-bringup ros-jazzy-foxglove-bridge
```

**Installation issue encountered on our Jetson:** Initial installation failed because Ubuntu OpenCV packages conflicted with the NVIDIA `opencv-licenses` package. The following commands fixed **that specific install**, but they are **not universal setup steps**. Check the actual apt/dpkg errors before doing this on a different Jetson:

```bash
sudo dpkg --remove opencv-licenses
sudo apt-get --fix-broken install --allow-downgrades
```

The source setup notes in [`things_to_install.md`](things_to_install.md) also include the original CUDA keyring, optional rosdep setup, and recorded-dataset test.

### C. Install the Intel RealSense SDK and ROS 2 camera driver

This is the part that was added when the borrowed D457 arrived. NVIDIA's Isaac ROS 4.6 RealSense guide was followed, with the SDK built using the RSUSB backend. The versions installed and observed in camera logs were:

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

Build and install the RealSense ROS packages as Debian packages, as done in the history:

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

A USB 3.x link is preferable. During earlier testing, the D457 was running over USB 2.x and the infrared/stereo streams could not be enabled reliably. The **depth-only** launch above subsequently worked.

### D. Install tmux, the custom launch file, and the Foxglove client

On the Jetson:

```bash
sudo apt-get install -y tmux nano
```

Clone this team's repository on the Jetson (or copy the files onto it), then copy the companion Python launch file to the location used in the quick-start commands:

```bash
# Run this from the repository root. Back up any existing file first.
cp ros_packages/robot_navigation_launch/robot_navigation_launch/nvblox_static_d457.launch.py \
  ~/nvblox_static_d457.launch.py
```

The **Foxglove Desktop application** belongs on the operator laptop, not on the Jetson. Install Foxglove Desktop and NVIDIA's Nvblox Foxglove visualization extension there, then follow the [run instructions above](#run-the-mapping-already-installed).

## What is confirmed vs. still needs work

**Confirmed on the Jetson:** D457 depth images via RealSense ROS 4.56.3; fixed `odom -> camera_link` TF; Nvblox 3D reconstruction at the original 5 cm setting; live visualization on Foxglove over the network; command-line/tmux operation, including headless boot.

**Not yet validated as a full system:** a moving camera using cuVSLAM odometry; full color 3D mapping from this live-camera configuration; the team's final Orbbec Gemini 2 XL driver and sensor topics; Nav2 integration; persistent/exported live-map workflow. The reconstructed repository launch file and any smaller `voxel_size` changes should be tested and verified on the Jetson before being marked confirmed.

## References

- [Existing team installation instructions](things_to_install.md)
- [NVIDIA Isaac ROS 4.6 RealSense installation guide](https://nvidia-isaac-ros.github.io/v/release-4.6/getting_started/sensors/realsense_setup.html)
- [NVIDIA Isaac ROS 4.6 Nvblox documentation](https://nvidia-isaac-ros.github.io/v/release-4.6/repositories_and_packages/isaac_ros_nvblox/index.html)
- [Foxglove 3D panel documentation](https://docs.foxglove.dev/docs/visualization/panels/3d)

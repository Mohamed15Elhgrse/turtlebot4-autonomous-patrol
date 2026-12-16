# TurtleBot 4 Autonomous Patrol — CIE Department

An open-source, step-by-step project that turns a **TurtleBot 4 Standard** (ROS 2 **Jazzy**) into a
patrol robot that runs **on its own, with no laptop**: it drives a recorded route around a mapped
corridor, avoids people and obstacles, returns to its charger when the battery is low, recharges,
and goes out again — started and stopped with the buttons on the robot.

**Made by** Mohamed Emad ([g202521210@kfupm.edu.sa](mailto:g202521210@kfupm.edu.sa)) and
Ashraf Dessouky ([g202529430@kfupm.edu.sa](mailto:g202529430@kfupm.edu.sa)), under the supervision of
**Dr. Md. Shafiullah**, Lab Committee, Systems and Control Department.

**Project website:** https://mohamed15elhgrse.github.io/turtlebot4-autonomous-patrol/

**Videos of the robot:** on the [website](https://mohamed15elhgrse.github.io/turtlebot4-autonomous-patrol/#videos) (files in `docs/videos/`).

| What it does | How |
|---|---|
| Patrols an 8-point route in repeated rounds | Nav2 on the robot, route in `route.yaml` |
| Knows where it is on the department map | LIDAR map (SLAM) + AMCL localization, start pose = dock |
| Avoids people and obstacles | Nav2 costmaps from the LIDAR, waits and retries when blocked |
| Docks and charges by itself | Battery below 20 % → back to the dock; on the dock at ≤ 60 % → charge to full, then leave |
| One-button operation, no laptop | Hold **button 3** (2 s) = start, hold **button 4** (2 s) = stop and dock |
| Starts by itself after power-on | systemd services on the robot: clock sync → navigation → waits for button 3 |

---

## Contents

1. [Hardware and software](#1-hardware-and-software)
2. [Repository layout](#2-repository-layout)
3. [Step 1 — Install Ubuntu 24.04 on the laptop](#step-1--install-ubuntu-2404-on-the-laptop)
4. [Step 2 — Install ROS 2 Jazzy](#step-2--install-ros-2-jazzy)
5. [Step 3 — Install the TurtleBot 4 packages (and Gazebo for simulation)](#step-3--install-the-turtlebot-4-packages-and-gazebo-for-simulation)
6. [Step 4 — Try it in simulation (optional)](#step-4--try-it-in-simulation-optional)
7. [Step 5 — Set up the real robot and its Wi-Fi](#step-5--set-up-the-real-robot-and-its-wi-fi)
8. [Step 6 — Make the map of the building (SLAM)](#step-6--make-the-map-of-the-building-slam)
9. [Step 7 — Record the dock position and the patrol route](#step-7--record-the-dock-position-and-the-patrol-route)
10. [Step 8 — First version: navigation on the laptop](#step-8--first-version-navigation-on-the-laptop)
11. [Step 9 — Final version: laptop-free patrol on the robot](#step-9--final-version-laptop-free-patrol-on-the-robot)
12. [Daily use](#daily-use)
13. [Tuning](#tuning)
14. [Troubleshooting](#troubleshooting)
15. [What we learned (engineering notes)](#what-we-learned-engineering-notes)
16. [Team](#team)
17. [License](#license)

---

## 1. Hardware and software

| Item | Ours |
|---|---|
| Robot | TurtleBot 4 **Standard** (iRobot Create 3 base, Raspberry Pi 4, RPLIDAR A1, OAK-D camera, display with 4 buttons) |
| Create 3 firmware | `I.0.0` (Jazzy compatible) |
| Robot software | Ubuntu 24.04 + ROS 2 Jazzy (TurtleBot 4 Jazzy image) |
| Laptop | Ubuntu 24.04 + ROS 2 Jazzy (only needed for setup, mapping and monitoring) |
| Network | A 5 GHz Wi-Fi router (ours: `Quanser_UVS-5G`, no internet) |

The patrol only uses the **LIDAR**. The camera is switched off on the robot to save CPU.

## 2. Repository layout

| Path | What it is |
|---|---|
| `patrol_manager.py` | **The patrol** (buttons, battery rules, rounds, docking). Runs on the robot. |
| `run_route.py` | Navigation helpers (undock, go to points, find the dock, dock) + single-run patrol |
| `route.yaml` / `dock.yaml` | Patrol points / dock position on the map |
| `maps/cie_map.*` | The map: `.yaml` + `.pgm` for navigation, `.posegraph` + `.data` to extend it with SLAM |
| `nav2_laptop.yaml` | Nav2 settings tuned for this robot (no reversing, collision monitor, …) |
| `localization_laptop.yaml` | AMCL settings tuned for the long corridor |
| `bt_no_backup.xml` | Nav2 behaviour tree with recovery that never drives backwards |
| `robot/` | Everything that runs **on the robot** for the laptop-free patrol (see Step 9) |
| `record_route.py`, `set_dock.py`, `localize.py` | Tools: record route points / dock position by clicking in RViz, find the robot on the map |
| `connect_turtlebot.sh`, `laptop_ros_env.sh` | Laptop: find the robot on Wi-Fi and see its ROS topics |
| `start_nav_laptop.sh` | First version: localization + Nav2 on the laptop |
| `screen_watchdog.py`, `robot/health_monitor.sh`, `robot/batt_listen.py` | Diagnostics we used while debugging |
| `explore_and_return.py` | Early demo: wander without a map, return, dock |
| `docs/` | The project website (GitHub Pages); `docs/videos/` has the robot videos (silent, long patrols sped up) |
| `presentation/` | Slides from the 26 Oct 2026 progress meeting (laptop-based version at that time) |
| `legacy/` | Files from earlier stages, kept for reference (laptop hotspot, first on-robot attempt) |

All scripts find their files relative to their own folder, so the repository can live anywhere.

---

## Step 1 — Install Ubuntu 24.04 on the laptop

1. Download **Ubuntu 24.04 LTS Desktop** from https://ubuntu.com/download/desktop.
2. Write it to a USB stick (8 GB or more) with **balenaEtcher** or Ubuntu's *Startup Disk Creator*.
3. Boot the laptop from the USB stick (the boot-menu key is usually F12, F10 or Esc), choose
   *Install Ubuntu*, and follow the installer (normal installation, install third-party drivers).
4. After the first boot, update everything:
   ```bash
   sudo apt update && sudo apt upgrade -y
   sudo apt install -y git curl
   ```

> ROS 2 Jazzy is built for Ubuntu **24.04** (Noble). Other Ubuntu versions will not work with these steps.

## Step 2 — Install ROS 2 Jazzy

These are the official steps (https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html).

```bash
# locale with UTF-8
sudo apt install -y locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

# enable the Ubuntu universe repository
sudo apt install -y software-properties-common
sudo add-apt-repository -y universe

# add the ROS 2 apt source
export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F\" '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo $VERSION_CODENAME)_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb

# install ROS 2 Jazzy desktop (includes RViz)
sudo apt update && sudo apt upgrade -y
sudo apt install -y ros-jazzy-desktop ros-dev-tools
```

Test it:
```bash
source /opt/ros/jazzy/setup.bash
ros2 run demo_nodes_cpp talker      # Ctrl+C to stop
```

Optional: load ROS automatically in every terminal:
```bash
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
```

## Step 3 — Install the TurtleBot 4 packages (and Gazebo for simulation)

```bash
sudo apt install -y \
  ros-jazzy-turtlebot4-desktop \
  ros-jazzy-turtlebot4-navigation \
  ros-jazzy-turtlebot4-msgs \
  ros-jazzy-irobot-create-msgs \
  ros-jazzy-teleop-twist-keyboard \
  ros-jazzy-nav2-simple-commander \
  python3-numpy python3-yaml python3-scipy python3-pil
```

For **simulation** (optional), install the TurtleBot 4 simulator. It brings **Gazebo Harmonic**,
the Gazebo version used with ROS 2 Jazzy:
```bash
sudo apt install -y ros-jazzy-turtlebot4-simulator
```

Get this project:
```bash
cd ~
git clone https://github.com/Mohamed15Elhgrse/turtlebot4-autonomous-patrol.git
```

## Step 4 — Try it in simulation (optional)

Gazebo is a good place to learn the TurtleBot 4 tools (driving, SLAM, Nav2) before touching the
real robot. We used the real robot for everything in this project; this step is for practice.

```bash
source /opt/ros/jazzy/setup.bash
# simulated TurtleBot 4 with SLAM, Nav2 and RViz
ros2 launch turtlebot4_gz_bringup turtlebot4_gz.launch.py slam:=true nav2:=true rviz:=true
```
Drive it from a second terminal:
```bash
source /opt/ros/jazzy/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true
```
In RViz, use **2D Goal Pose** to send navigation goals. If the simulation looks frozen, press the
play button in Gazebo.

## Step 5 — Set up the real robot and its Wi-Fi

Official guide: https://turtlebot.github.io/turtlebot4-user-manual/setup/basic.html

1. **Charge and power on**: put the robot on its dock. Placing it on the dock turns it on.
2. **Connect to the robot's own access point**: a new robot creates a Wi-Fi network called
   `Turtlebot4` (password `Turtlebot4`). Join it with the laptop, then:
   ```bash
   ssh ubuntu@10.42.0.1          # default password: turtlebot4
   ```
3. **Put the robot on your router's Wi-Fi** (on the robot):
   ```bash
   turtlebot4-setup
   ```
   *Wi-Fi Setup* → Wi-Fi Mode **Client**, SSID = your router, password, Band **5GHz**,
   IP **DHCP** → *Save* → back → *Apply Settings*. The robot leaves its access point and joins
   your router. Its new IP address is shown on the robot's display.
   > In this menu use the arrow keys and Enter; Q or Esc goes back.
4. **Check the Create 3 base firmware** (Jazzy needs an `I.*` version): the robot forwards the
   base's web page to `http://<robot-ip>:8080`, where you can see and update the firmware
   (see the user manual link above).
5. **Laptop on the same Wi-Fi**, then use the helper script. First edit the two lines at its top:
   your Wi-Fi name and your robot's Wi-Fi MAC address (`ip link show wlan0` on the robot).
   ```bash
   cd ~/turtlebot4-autonomous-patrol
   bash connect_turtlebot.sh
   ```
6. **Passwordless SSH** (makes the next steps easier):
   ```bash
   ssh-keygen -t ed25519 -N "" -f ~/.ssh/id_ed25519
   ssh-copy-id ubuntu@<robot-ip>
   ```

> **Do not drive the Create 3 backwards**: it has no rear cliff sensors and locks its wheels after
> reversing. If the robot will not move, lift it and put it down again.

## Step 6 — Make the map of the building (SLAM)

The map in `maps/` covers about 70 m of the CIE main corridor and junction, made with the robot's
LIDAR. To make your own:

1. In each laptop terminal, first load ROS: `source /opt/ros/jazzy/setup.bash`, or, if your robot
   already uses Discovery Server mode from Step 9,
   `source ~/turtlebot4-autonomous-patrol/laptop_ros_env.sh <robot-ip>`
   (and stop the robot's patrol first: `ssh -t ubuntu@<robot-ip> sudo systemctl stop tb4-patrol`).
2. Start SLAM and RViz (two terminals):
   ```bash
   ros2 launch turtlebot4_navigation slam.launch.py
   ```
   ```bash
   ros2 launch turtlebot4_viz view_robot.launch.py
   ```
3. Undock and drive slowly through the whole area:
   ```bash
   ros2 action send_goal /undock irobot_create_msgs/action/Undock {}
   ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true
   ```
   Drive forwards only and slowly, and pass every corridor twice so the map closes its loops.
4. Save the map: the image for navigation **and** the SLAM pose graph (to extend it later):
   ```bash
   cd ~/turtlebot4-autonomous-patrol/maps
   ros2 run nav2_map_server map_saver_cli -f cie_map
   ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '$PWD/cie_map'}"
   ```
   This gives `cie_map.yaml` + `cie_map.pgm` and `cie_map.posegraph` + `cie_map.data`.

## Step 7 — Record the dock position and the patrol route

Both tools listen to **Publish Point** clicks in RViz. Localization must be running (Step 8 or 9).

**Dock position**, with the robot **on the dock**:
```bash
cd ~/turtlebot4-autonomous-patrol && python3 set_dock.py
```
In RViz click **Publish Point**, then click exactly where the dock is on the map. The script
refines the position with the LIDAR and writes `dock.yaml`.

**Patrol route**:
```bash
python3 record_route.py
```
Click **Publish Point**, then click the map, once per point, in the order the robot should visit
them. RViz turns the tool off after every click, so press Publish Point again each time.
`Ctrl+C` saves `route.yaml`.

Tips: put points in the middle of corridors and at junctions, not at the dock (the robot always
returns to the dock by itself).

## Step 8 — First version: navigation on the laptop

This is how the project started: the robot only ran its base software, and **localization and
Nav2 ran on the laptop** over Wi-Fi. It worked, but the laptop had to stay within Wi-Fi range of
the robot, which is why we moved everything onto the robot (Step 9).

```bash
bash start_nav_laptop.sh                       # robot on the dock; wait for "Managed nodes are active"
ros2 launch turtlebot4_viz view_navigation.launch.py
python3 run_route.py route.yaml 3              # 3 rounds, then dock
```

Our Nav2 changes for this robot (`nav2_laptop.yaml`, `bt_no_backup.xml`, `localization_laptop.yaml`):
- **No reversing** (controller `vx_min: 0`, velocity smoother, recovery without BackUp), because reversing locks the Create 3 wheels.
- **Waypoints don't need an exact heading** (`yaw_goal_tolerance 3.14`); `run_route.py` turns to face the dock itself before docking.
- **Localization trusts wheel odometry more** and ignores people in the scan, because the long corridor looks the same everywhere.

> This version was tested before the robot was switched to Discovery Server mode. To use it with
> a robot in that mode, first run `sudo systemctl disable --now tb4-patrol` on the robot and source
> `laptop_ros_env.sh` in every laptop terminal.

## Step 9 — Final version: laptop-free patrol on the robot

Everything runs on the robot's Raspberry Pi. Do these steps once, from the laptop, in this order,
with the robot **on the dock**.

### 9.1 Copy the project to the robot
```bash
cd ~/turtlebot4-autonomous-patrol
rsync -a --exclude presentation --exclude docs --exclude .git ./ ubuntu@<robot-ip>:turtlebot4/
```

### 9.2 Give the robot a clock that never goes backwards
The Raspberry Pi has **no clock battery**, and without internet it boots with an old date. The
Create 3 base keeps its own time and **stops sending data when its clock is pushed backwards**.
This saves the time every 5 minutes and at shutdown, and restores it at boot:
```bash
scp robot/setup_clock.sh ubuntu@<robot-ip>:~
ssh -t ubuntu@<robot-ip> "sudo bash ~/setup_clock.sh $(date +%s)"
```

### 9.3 Switch the robot to Discovery Server mode
With navigation on the robot, the Create 3 base discovered every Nav2 program over its USB link,
its CPU overloaded, and it stopped sending data. In **Discovery Server** mode the base only
learns about the programs it really exchanges data with.
```bash
ssh -t ubuntu@<robot-ip> "source /etc/turtlebot4/setup.bash && ros2 run turtlebot4_setup turtlebot4_setup"
```
*ROS Setup* → *Discovery Server* → **Enabled: True** (onboard server, port 11811, server ID 0,
no offboard server) → *Save* → back → *Apply Settings* → answer **Yes** to apply the settings to
the Create 3 (this reboots the base) → *Exit*.

### 9.4 Free CPU on the robot
```bash
ssh -t ubuntu@<robot-ip> "sudo bash ~/turtlebot4/robot/slim_robot.sh"
```
This turns off the diagnostics (about 24 % CPU) and the OAK-D camera (about 10 %), keeps the
LIDAR spinning on the dock (localization needs it before leaving), and makes the robot's ROS
programs talk over **UDP only** (Fast DDS shared memory stays broken after a program crashes).
**Run it again after every *Apply Settings* in `turtlebot4-setup`**, which rebuilds the robot's
startup. Undo: `sudo bash ~/turtlebot4/robot/slim_robot.sh --undo`.

### 9.5 Install the start-at-boot services
```bash
ssh -t ubuntu@<robot-ip> "sudo bash ~/turtlebot4/robot/install_patrol.sh"
```
This installs:
- **`tb4-timesync`**: at boot and every hour, compares the base's clock with the robot's and
  moves whichever one is **behind** forward (Nav2 needs them within a few seconds).
- **`tb4-patrol`** (`robot/patrol_robot.sh`): waits for base data → starts localization and Nav2
  in one light process (`robot/nav_robot.launch.py` + `robot/nav2_robot.yaml`) → checks the
  LIDAR → sets the start position to the dock → starts Nav2 → runs `patrol_manager.py`, which
  waits for **button 3**. A step that fails restarts the sequence cleanly after 20 s.

### 9.6 Power-cycle and test
Lift the robot off the dock, hold the base's power button 10–15 s until the light ring is off,
and put it back on the dock. After about **4 minutes**:
```bash
ssh ubuntu@<robot-ip> "journalctl -u tb4-patrol -b --no-pager | tail"
```
should end with `READY hold btn3`. Clear the corridor and hold **button 3** for 2 seconds.

---

## Daily use

| | |
|---|---|
| **Start** | Put the robot on the dock (turns it on), wait about 4 min, hold **button 3** for 2 s. |
| **Stop** | Hold **button 4** for 2 s: it drives back and docks, then waits for button 3. |
| **Urgent stop** | Lift the robot (the base disables the wheels). |
| **Power off** | Button 4 first (so it docks), then lift it off the dock and hold the base power button 10–15 s. |
| **Laptop** | Not needed. To watch from the laptop: `bash connect_turtlebot.sh`, then RViz in a terminal with `laptop_ros_env.sh` sourced. |

Battery rules (`patrol_manager.py`):
- patrols while the battery is **at least 20 %**; below 20 % it stops the current drive and docks;
- on the dock at **60 % or less** it stays until **full** (98 % or the charger reports full), then leaves by itself;
- on the dock above 60 % it leaves straight away when you press button 3;
- if it cannot find the dock (it searches ±3 m along the corridor) it beeps and shows `HELP: dock me`.

Pause the robot's start sequence without sudo: `ssh ubuntu@<robot-ip> touch ~/turtlebot4/PAUSE`
(delete the file to resume). Robot logs: `journalctl -u tb4-patrol -f` and
`~/turtlebot4/robot_logs/nav.log`.

## Tuning

| What | Where |
|---|---|
| Battery thresholds (20 % / 60 % / full) | `LOW_BATT`, `CHARGE_BELOW`, `FULL_BATT` in `patrol_manager.py` |
| Retries when blocked (6 × 10 s) | `RETRIES`, `RETRY_WAIT` in `run_route.py` |
| Speed (0.26 m/s), safety margin (0.45 m), controller | `nav2_laptop.yaml`; robot-only overrides in `robot/nav2_robot.yaml` |
| Route / dock | `route.yaml`, `dock.yaml` (Step 7) |

After changing files, copy them to the robot (Step 9.1) and power-cycle it, or restart the
sequence with `ssh ubuntu@<robot-ip> "pkill -TERM -f robot/patrol_robot.sh"` (it restarts in 20 s).

## Troubleshooting

| Problem | Fix |
|---|---|
| Button 3 does nothing | Wait about 4 min after power-on; `journalctl -u tb4-patrol -b` must end with `READY hold btn3`. On the dock at 60 % or less it charges first. |
| Log says `still no base data` | Full power cycle (off the dock, hold power 10–15 s, back on the dock). |
| After `sudo reboot` the base is unreachable (`usb0` has no carrier) | Full power cycle. Prefer power cycles over `sudo reboot`. |
| Base light ring **yellow**, no `/odom` | Base software stuck: full power cycle. |
| Robot hits obstacles | `nav.log` must show `Subscribed to Topics: scan` for both costmaps. Objects lower than about 19 cm (the LIDAR height), glass and thin legs are invisible to the LIDAR. |
| Laptop sees no robot topics | `source laptop_ros_env.sh <robot-ip>` in that terminal (Discovery Server mode). |
| Robot won't move at all | It reversed and locked its wheels: lift it and put it down. |
| Robot doesn't know where it is | Dock it and power-cycle (start position = dock), or `python3 localize.py <x> <y> <heading_deg> 2`. |
| "Dock" pressed (base button 1 / display menu) while already docked | Can crash the base bridge (`create3_republisher`); it restarts itself. Avoid it. |

## What we learned (engineering notes)

These cost us the most time; they may save you some.

1. **No clock battery + no internet = broken base.** The Raspberry Pi boots with an old date, and
   the Create 3 stops sending data when its clock goes backwards. Fix: save and restore the time
   (`setup_clock.sh`) and sync robot and base by moving the clock that is behind forward
   (`sync_clock_to_base.sh`).
2. **Nav2 on the Pi overloads the Create 3 base** through DDS discovery over the USB link.
   Fix: the official Discovery Server mode.
3. **Restarting the base software (`/api/restart-app`) nudges the wheels backwards**: repeated
   restarts pushed the robot off its dock. The final setup never restarts the base.
4. **Fast DDS shared memory breaks after a crash or `kill -9`**, and local programs then receive
   nothing until a reboot. Fix: UDP-only transport and gentle stop scripts.
5. **In Discovery Server mode a normal program cannot look up topic types**: `ros2 topic echo`
   needs the message type given explicitly (or `ROS_SUPER_CLIENT=True`).
6. **Composing Nav2 into one process**: the costmaps are sub-nodes and only read parameters that
   are passed to the whole process. Without that they ignored the LIDAR and the robot hit
   obstacles.
7. **Python and a 96 Hz topic**: `/hmi/buttons` is published about 100 times a second; waking
   Python for each message cost about 65 % CPU. Polling it 10 times a second costs about 11 %.
8. **The Create 3 odometry "sinks below the floor"** (−0.35 m after about 20 min of driving), so
   costmap height limits must not depend on it (`robot/nav2_robot.yaml`).
9. **The MPPI controller tuned on a laptop is too heavy for a Pi 4**: 10 Hz, 1000 samples and
   28 steps keep the same look-ahead at a fraction of the CPU.
10. **Repeated `/start_motor` calls can lock up the RPLIDAR driver**, so the LIDAR stays running on the dock.

## Team

| | |
|---|---|
| **Mohamed Emad** | [g202521210@kfupm.edu.sa](mailto:g202521210@kfupm.edu.sa) |
| **Ashraf Dessouky** | [g202529430@kfupm.edu.sa](mailto:g202529430@kfupm.edu.sa) |
| **Supervisor** | Dr. Md. Shafiullah, Lab Committee, Systems and Control Department |

## License

[MIT](LICENSE): free to use, change and share, with no warranty. Robot safety is your
responsibility: always supervise a patrol robot around people and stairs.

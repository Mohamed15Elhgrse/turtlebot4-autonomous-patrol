#!/bin/bash
# Run ON THE ROBOT with sudo: start the patrol by itself at every boot (no laptop needed).
# After boot the robot waits for button 3 (hold 2 s) to start the non-stop patrol.
# Usage: ssh -t ubuntu@<robot-ip> "sudo bash ~/turtlebot4/robot/install_patrol.sh"
# Undo:  sudo systemctl disable --now tb4-patrol     (e.g. to run navigation on the laptop again)
set -e
DIR=$(cd "$(dirname "$0")/.." && pwd)
cat > /etc/systemd/system/tb4-patrol.service <<EOF
[Unit]
Description=TurtleBot 4 patrol: Nav2 on the robot + patrol_manager (button 3 = start)
After=turtlebot4.service tb4-clock.service tb4-timesync.service
Wants=turtlebot4.service tb4-timesync.service

[Service]
User=ubuntu
Environment=HOME=/home/ubuntu
ExecStart=/bin/bash $DIR/robot/patrol_robot.sh
KillSignal=SIGINT
TimeoutStopSec=30
Restart=always
RestartSec=20

[Install]
WantedBy=multi-user.target
EOF
# robot and base clocks must agree for Nav2: check at boot (before the patrol) and every hour
cat > /etc/systemd/system/tb4-timesync.service <<EOF
[Unit]
Description=Bring the robot and Create 3 base clocks together (no internet on the robot)
After=turtlebot4.service discovery.service tb4-clock.service
Wants=turtlebot4.service

[Service]
Type=oneshot
ExecStart=/bin/bash $DIR/robot/sync_clock_to_base.sh
TimeoutStartSec=15min

[Install]
WantedBy=multi-user.target
EOF
cat > /etc/systemd/system/tb4-timesync.timer <<'EOF'
[Unit]
Description=Re-check the robot and base clocks every hour

[Timer]
OnUnitActiveSec=1h

[Install]
WantedBy=timers.target
EOF
chmod 600 /etc/netplan/*.yaml 2>/dev/null || true    # silences the netplan permission warning
systemctl daemon-reload
systemctl enable tb4-patrol.service tb4-timesync.service tb4-timesync.timer
echo "Installed. It starts at the next boot (or now: sudo systemctl start tb4-patrol)."
echo "Log: journalctl -u tb4-patrol -f"

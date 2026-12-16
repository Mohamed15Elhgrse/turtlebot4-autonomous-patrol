#!/bin/bash
# Runs as root (tb4-timesync.service, at boot before the patrol and then every hour).
# The robot has no internet and no clock battery, so its clock and the base clock drift apart
# (each reboot loses a little time). Nav2 needs them to agree within a few seconds.
# Rule: move whichever clock is BEHIND forward (moving a clock back breaks the base):
#   robot behind -> set the robot clock to the base time
#   base behind  -> let the base take the robot time (time-sync restart only, NOT restart-app,
#                   which nudges the wheels)
DIR=$(cd "$(dirname "$0")/.." && pwd)
offset() {    # base clock minus robot clock, in seconds (empty if the base sends no data)
  runuser -u ubuntu -- bash -c "source /etc/turtlebot4/setup.bash && python3 $DIR/robot/base_clock_offset.py" 2>/dev/null
}
for attempt in $(seq 40); do          # base data can take a few minutes after boot
  off=$(offset)
  [ -n "$off" ] && break
  sleep 15
done
[ -z "$off" ] && { echo "no base data - clocks not checked"; exit 0; }
echo "base clock - robot clock = $off s"
if awk "BEGIN {exit !($off > 0.5)}"; then
  date -s "@$(awk "BEGIN {printf \"%.3f\", $(date +%s.%N) + $off}")" > /dev/null
  /usr/local/sbin/tb4-clock save 2>/dev/null
  echo "robot clock moved forward by $off s"
elif awk "BEGIN {exit !($off < -0.5)}"; then
  curl -s -m 10 -X POST http://192.168.186.2/api/restart-ntpd > /dev/null
  sleep 30
  echo "base clock synced to the robot; now base - robot = $(offset) s"
fi

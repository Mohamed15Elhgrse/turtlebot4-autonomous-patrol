#!/bin/bash
# Run ON THE ROBOT with sudo. Keeps the robot clock sane WITHOUT the laptop or internet:
# the Raspberry Pi has no clock battery, so it boots at the image date (2024) and the
# Create 3 base breaks when its clock is pushed back. This saves the time every 5 min
# and at shutdown, and restores it at boot before chrony starts -> time never goes back.
#
# Usage (from the laptop, which has the right time):
#   scp robot/setup_clock.sh ubuntu@<robot-ip>:~
#   ssh -t ubuntu@<robot-ip> "sudo bash ~/setup_clock.sh $(date +%s)"
set -e
NOW=${1:?usage: sudo bash setup_clock.sh <unix-time from the laptop: \$(date +%s)>}
date -s "@$NOW"

cat > /usr/local/sbin/tb4-clock <<'EOF'
#!/bin/sh
# tb4-clock save|restore - remember the time across reboots (never moves the clock back)
F=/var/lib/tb4-clock
case "$1" in
  save)    date +%s > $F.tmp && mv $F.tmp $F ;;
  restore) [ -f $F ] && [ "$(cat $F)" -gt "$(date +%s)" ] && date -s "@$(cat $F)" || true ;;
esac
EOF
chmod 755 /usr/local/sbin/tb4-clock
/usr/local/sbin/tb4-clock save

cat > /etc/systemd/system/tb4-clock.service <<'EOF'
[Unit]
Description=Restore the clock saved at the last run (no RTC on the Pi)
DefaultDependencies=no
After=local-fs.target
Before=chrony.service sysinit.target shutdown.target
Conflicts=shutdown.target

[Service]
Type=oneshot
RemainAfterExit=yes
ExecStart=/usr/local/sbin/tb4-clock restore
ExecStop=/usr/local/sbin/tb4-clock save

[Install]
WantedBy=sysinit.target
EOF
cat > /etc/systemd/system/tb4-clock-save.service <<'EOF'
[Unit]
Description=Save the current time for tb4-clock

[Service]
Type=oneshot
ExecStart=/usr/local/sbin/tb4-clock save
EOF
cat > /etc/systemd/system/tb4-clock-save.timer <<'EOF'
[Unit]
Description=Save the current time every 5 minutes

[Timer]
OnBootSec=5min
OnUnitActiveSec=5min

[Install]
WantedBy=timers.target
EOF
systemctl daemon-reload
systemctl enable --now tb4-clock.service tb4-clock-save.timer

# the old laptop-hotspot time server (10.42.0.1) no longer exists
CONF=/etc/chrony/chrony.conf
cp -n $CONF $CONF.orig
sed -i '/^# TurtleBot: get time from the laptop/d; /^server .* iburst prefer minpoll 4 maxpoll 6$/d' $CONF
systemctl restart chrony

echo "Robot time now: $(date -u)"
systemctl is-enabled tb4-clock.service tb4-clock-save.timer

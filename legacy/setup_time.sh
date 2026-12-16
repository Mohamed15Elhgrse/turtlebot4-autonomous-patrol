#!/bin/bash
# Run ON THE ROBOT with sudo: take the time from the laptop at every startup.
# Usage: sudo bash setup_time.sh <laptop-ip>   (connect_turtlebot.sh prints the laptop's IP)
# Run it again if the laptop gets a different IP on the router.
set -e
LAPTOP=${1:?usage: sudo bash setup_time.sh <laptop-ip>}
CONF=/etc/chrony/chrony.conf
cp -n $CONF $CONF.orig
sed -i '/^# TurtleBot: get time from the laptop/d; /^server .* iburst prefer minpoll 4 maxpoll 6$/d' $CONF
printf '\n# TurtleBot: get time from the laptop\nserver %s iburst prefer minpoll 4 maxpoll 6\n' "$LAPTOP" >> $CONF
sed -i 's/^makestep 1 3$/makestep 1 -1/' $CONF
systemctl restart chrony
sleep 8
chronyc sources

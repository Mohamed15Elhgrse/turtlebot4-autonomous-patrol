#!/bin/bash
# Start localization + Nav2 on the robot with the CIE map.
# Their DDS traffic is kept OFF the USB link to the Create 3 base
# (the base's CPU overloads if it has to discover all the Nav2 nodes).
source /etc/turtlebot4/setup.bash
WIFI_IP=$(ip -4 -o addr show wlan0 | awk '{print $4}' | cut -d/ -f1)
cat > /home/ubuntu/maps/fastdds_nav.xml <<XML
<?xml version="1.0" encoding="UTF-8"?>
<dds xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
  <profiles>
    <transport_descriptors>
      <transport_descriptor>
        <transport_id>udp_no_usb</transport_id>
        <type>UDPv4</type>
        <interfaceWhiteList>
          <address>127.0.0.1</address>
          <address>${WIFI_IP}</address>
        </interfaceWhiteList>
      </transport_descriptor>
    </transport_descriptors>
    <participant profile_name="nav_no_usb" is_default_profile="true">
      <rtps>
        <userTransports><transport_id>udp_no_usb</transport_id></userTransports>
        <useBuiltinTransports>false</useBuiltinTransports>
      </rtps>
    </participant>
  </profiles>
</dds>
XML
export FASTRTPS_DEFAULT_PROFILES_FILE=/home/ubuntu/maps/fastdds_nav.xml
ros2 launch turtlebot4_navigation localization.launch.py map:=/home/ubuntu/maps/cie_map.yaml > /home/ubuntu/maps/localization.log 2>&1 &
sleep 10
ros2 launch turtlebot4_navigation nav2.launch.py > /home/ubuntu/maps/nav2.log 2>&1 &
wait

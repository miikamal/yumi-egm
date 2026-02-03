#!/bin/bash

# Network interface and IP settings
INTERFACE="enp0s31f6"
LOCAL_IP="192.168.125.2/24"
ROBOT_IP="192.168.125.1"

echo "=== Setting up network connection to robot ==="

# Require sudo
if [ "$EUID" -ne 0 ]; then
  echo "Please run as root (use: sudo $0)"
  exit 1
fi

# Flush any existing IPs on this interface to avoid conflicts
echo "Flushing existing IP addresses on $INTERFACE..."
ip addr flush dev $INTERFACE

# Bring the interface up
echo "Bringing up interface $INTERFACE..."
ip link set $INTERFACE up

# Assign ONLY the PC's IP address (not the robot's IP!)
echo "Assigning IP address $LOCAL_IP to $INTERFACE..."
ip addr add $LOCAL_IP dev $INTERFACE

# Verify the interface is configured correctly
ip addr show $INTERFACE | grep -q "192.168.125.2"
if [ $? -ne 0 ]; then
  echo "❌ Failed to configure $INTERFACE with $LOCAL_IP"
  exit 1
fi
echo "✅ Interface $INTERFACE configured with $LOCAL_IP"

# Show current configuration to verify no conflicts
echo ""
echo "Current IP configuration:"
ip addr show $INTERFACE | grep "inet "

# Ping the robot
echo ""
echo "Pinging robot at $ROBOT_IP..."
ping -c 3 $ROBOT_IP

if [ $? -eq 0 ]; then
  echo "✅ Successfully reached the robot at $ROBOT_IP!"
else
  echo "⚠️  Cannot ping robot at $ROBOT_IP (may still work for EGM)"
fi

echo ""
echo "=== Network setup complete ==="
echo "Your PC IP: 192.168.125.2"
echo "Robot IP: 192.168.125.1"

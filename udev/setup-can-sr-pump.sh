#!/bin/bash
# /usr/local/bin/setup-can-sr-pump.sh
# Called by udev when the CANable2 (SR pump CAN adapter) is connected.
# Brings up the SocketCAN interface can0 via slcand (SLCAN mode).

DEVICE=/dev/can_sr_pump
IFACE=can0

# Small delay to ensure the tty device is fully ready
sleep 1

# Kill any existing slcand for this interface
pkill -f "slcand.*${IFACE}" 2>/dev/null || true
ip link set ${IFACE} down 2>/dev/null || true

# Start slcand: -o (open device), -c (close on exit), -s6 (500 kbit/s CAN bitrate), -S 3000000 (serial port speed)
slcand -o -c -s6 -S 3000000 ${DEVICE} ${IFACE}

# Wait for slcand to initialise the interface before bringing it up
sleep 0.5

# Bring up the network interface
ip link set ${IFACE} up

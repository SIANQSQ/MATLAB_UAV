#!/usr/bin/env python3
"""Broadcast the LiDAR pose over a Linux Wi-Fi interface."""

import fcntl
import json
import math
import os
from pathlib import Path
import socket
import struct
import time

import rosgraph
import rospy
from geometry_msgs.msg import PoseStamped


POSE_TOPIC = "/mavros/vision_pose/pose"
SEND_INTERVAL = 1.0 / 20.0
POSE_TIMEOUT = 1.0
SIOCGIFFLAGS = 0x8913
SIOCGIFADDR = 0x8915
SIOCGIFBRDADDR = 0x8919
ACTIVE_BROADCAST_FLAGS = 0x1 | 0x2 | 0x40  # IFF_UP | IFF_BROADCAST | IFF_RUNNING
# Python 3.8 may not expose this Linux socket constant.
IP_PKTINFO = getattr(socket, "IP_PKTINFO", 8)


def encode_pose(pose, uav_id):
    p = pose.position
    q = pose.orientation
    if not all(map(math.isfinite, (p.x, p.y, p.z, q.x, q.y, q.z, q.w))):
        raise ValueError("non-finite pose")
    norm = math.hypot(q.x, q.y, q.z, q.w)
    if norm == 0.0 or not math.isfinite(norm):
        raise ValueError("invalid orientation quaternion")
    x, y, z, w = q.x / norm, q.y / norm, q.z / norm, q.w / norm
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return json.dumps(
        {"id": uav_id, "type": "uav", "x": p.x, "y": p.y, "z": p.z, "yaw": yaw},
        separators=(",", ":"),
        allow_nan=False,
    ).encode("utf-8")


def get_wifi_route(sock, requested_interface, port):
    routes = []
    for index, name in socket.if_nameindex():
        if requested_interface and name != requested_interface:
            continue
        device = Path("/sys/class/net") / name
        if not ((device / "phy80211").is_dir() or (device / "wireless").is_dir()):
            continue

        # Linux ifreq starts with IFNAMSIZ bytes, followed by a union.
        request = struct.pack("16s24x", os.fsencode(name))
        try:
            flags = fcntl.ioctl(sock.fileno(), SIOCGIFFLAGS, request)
            flags = struct.unpack_from("=H", flags, 16)[0]
            if flags & ACTIVE_BROADCAST_FLAGS != ACTIVE_BROADCAST_FLAGS:
                continue
            source = fcntl.ioctl(sock.fileno(), SIOCGIFADDR, request)[20:24]
            broadcast = fcntl.ioctl(sock.fileno(), SIOCGIFBRDADDR, request)[20:24]
        except OSError:
            continue
        if source == bytes(4) or broadcast in (bytes(4), source):
            continue

        # in_pktinfo tells the kernel the output interface for this datagram.
        packet_info = struct.pack("=I4s4s", index, source, bytes(4))
        destination = (socket.inet_ntoa(broadcast), port)
        routes.append((name, destination, [(socket.IPPROTO_IP, IP_PKTINFO, packet_info)]))

    if not routes:
        target = requested_interface or "auto"
        raise OSError("No active Wi-Fi IPv4 broadcast address (interface: {})".format(target))
    if len(routes) > 1:
        names = ", ".join(route[0] for route in routes)
        raise OSError("Multiple active Wi-Fi interfaces ({}); set ~wifi_interface".format(names))
    return routes[0]


def main():
    # roslaunch and this node start together. Wait for the parameter server
    # before init_node uploads the private command-line parameters.
    master_online = rosgraph.is_master_online()
    if not master_online:
        print(f"Waiting for ROS master at {rosgraph.get_master_uri()}", flush=True)
    while not master_online:
        time.sleep(0.2)
        master_online = rosgraph.is_master_online()

    rospy.init_node("uav_pose_broadcast")
    wifi_interface = str(rospy.get_param("~wifi_interface", ""))
    uav_id = str(rospy.get_param("~uav_id", "UAV_01"))
    port = rospy.get_param("~port", 5005)
    if type(port) is not int or not 1 <= port <= 65535:
        rospy.logfatal("~port must be an integer in [1, 65535]")
        return 2

    latest_pose = None

    def update_pose(message):
        nonlocal latest_pose
        try:
            latest_pose = (time.monotonic(), encode_pose(message.pose, uav_id))
        except ValueError as error:
            rospy.logwarn_throttle(5.0, "Ignoring invalid LiDAR pose: %s", error)

    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        rospy.Subscriber(POSE_TOPIC, PoseStamped, update_pose, queue_size=1)

        route = None
        next_wifi_check = 0.0
        next_tick = time.monotonic()
        while not rospy.is_shutdown():
            now = time.monotonic()
            if now >= next_wifi_check:
                next_wifi_check = now + 1.0
                try:
                    updated_route = get_wifi_route(sock, wifi_interface, port)
                    if updated_route != route:
                        name, (address, _), _ = updated_route
                        rospy.loginfo("Broadcasting LiDAR pose to %s:%d via %s at 20 Hz", address, port, name)
                    route = updated_route
                except OSError as error:
                    route = None
                    rospy.logwarn_throttle(5.0, "Wi-Fi pose broadcast waiting: %s", error)

            sample = latest_pose
            if route is not None and sample is not None and now - sample[0] <= POSE_TIMEOUT:
                _, destination, control = route
                try:
                    sock.sendmsg([sample[1]], control, socket.MSG_DONTROUTE, destination)
                except OSError as error:
                    route = None
                    rospy.logwarn_throttle(5.0, "Wi-Fi pose broadcast failed: %s", error)

            now = time.monotonic()
            next_tick += SEND_INTERVAL
            if next_tick <= now:
                next_tick = now + SEND_INTERVAL
            time.sleep(next_tick - now)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())


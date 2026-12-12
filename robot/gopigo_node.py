#!/usr/bin/env python3
"""
gopigo_node.py - ROS 2 node, runs inside the container.

Talks to gopigo_udp.py (which runs on the Pi and owns the GoPiGo3 board) over UDP and gives ROS:
    /odom                 nav_msgs/Odometry      robot position from the wheel encoders
    TF odom -> base_link                         the same as a transform (slam_toolbox needs it)
    /battery_voltage      std_msgs/Float32
    /lifted               std_msgs/Bool          robot picked up (gyro accelerometer)
    /attitude             geometry_msgs/Vector3  x = roll, y = pitch in degrees (for the dashboard)
    /range/ultrasonic     sensor_msgs/Range      low front ultrasonic sensor (if fitted)
    /range/distance       sensor_msgs/Range      low front laser distance sensor (if fitted)
and takes:
    /cmd_vel              geometry_msgs/Twist    linear.x (m/s) and angular.z (rad/s)

If gopigo_udp.py is not running, the node still publishes odom -> base_link (robot standing at 0,0),
so the lidar and SLAM can be tested with the robot standing still.
"""
import json
import math
import socket
import time

STATE_ADDR = ("127.0.0.1", 5005)      # we listen here for encoder data
CMD_ADDR = ("127.0.0.1", 5006)        # gopigo_udp.py listens here for wheel speeds
STATE_TIMEOUT_S = 0.3                 # no encoder state from gopigo_udp.py this long: odometry is not published
CMD_TIMEOUT_S = 0.3                   # stop if /cmd_vel has been silent this long (web_node sends at 10 Hz)


class DiffDrive:
    """Differential-drive maths: encoders -> pose, and (v, w) -> wheel speeds. No ROS in here."""

    def __init__(self, wheel_diameter_m=0.0665, track_m=0.115, turn_scale=1.0, dist_scale=1.0, max_dps=300.0,
                 left_scale=1.0, right_scale=1.0, use_gyro=True, gyro_scale=1.0):
        self.d = wheel_diameter_m
        self.track = track_m
        self.turn_scale = turn_scale
        self.dist_scale = dist_scale
        self.max_dps = max_dps
        self.left_scale = left_scale       # wheels are never exactly the same size: >1 = this wheel is bigger
        self.right_scale = right_scale
        self.x = self.y = self.th = 0.0
        self.v = self.w = 0.0
        self.last = None
        self.last_t = None
        self.use_gyro = use_gyro
        self.gyro_scale = gyro_scale      # corrects the gyro's own scale error (5-turn test)
        self.last_yaw = None
        self.source = "encoders"          # where the heading comes from: "gyro" or "encoders"

    def update(self, left_deg, right_deg, t, yaw=None):
        """yaw = gyro heading in radians (counter-clockwise), or None when there is no gyro."""
        if not self.use_gyro:
            yaw = None
        if self.last is None:
            self.last, self.last_t, self.last_yaw = (left_deg, right_deg), t, yaw
            return
        dl_deg, dr_deg = left_deg - self.last[0], right_deg - self.last[1]
        dt = t - self.last_t
        self.last, self.last_t = (left_deg, right_deg), t
        if abs(dl_deg) > 3000 or abs(dr_deg) > 3000:          # encoders were reset: skip this step
            return
        k = math.pi * self.d / 360.0 * self.dist_scale
        dl, dr = dl_deg * k * self.left_scale, dr_deg * k * self.right_scale
        dist = (dl + dr) / 2.0
        dth = (dr - dl) / self.track * self.turn_scale         # right wheel faster = turn left
        if yaw is not None and self.last_yaw is not None:
            dth = (yaw - self.last_yaw) * self.gyro_scale     # the gyro does not slip: use it for turning
            self.source = "gyro"
        else:
            self.source = "encoders"
        self.last_yaw = yaw
        self.x += dist * math.cos(self.th + dth / 2.0)
        self.y += dist * math.sin(self.th + dth / 2.0)
        self.th = math.atan2(math.sin(self.th + dth), math.cos(self.th + dth))
        if dt > 1e-3:
            a = 0.4                                            # light smoothing of the speeds
            self.v += a * (dist / dt - self.v)
            self.w += a * (dth / dt - self.w)

    def wheels(self, v, w):
        """Robot speed (m/s, rad/s) -> (left, right) wheel speed in degrees per second."""
        if not (math.isfinite(v) and math.isfinite(w)):
            return 0.0, 0.0
        half = w * self.track / self.turn_scale / 2.0
        to_dps = 360.0 / (math.pi * self.d * self.dist_scale)
        left, right = (v - half) * to_dps / self.left_scale, (v + half) * to_dps / self.right_scale
        m = max(abs(left), abs(right))
        if m > self.max_dps:
            left, right = left * self.max_dps / m, right * self.max_dps / m
        return left, right


def main():
    import rclpy
    from geometry_msgs.msg import TransformStamped, Twist, Vector3
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from sensor_msgs.msg import Range
    from std_msgs.msg import Bool, Float32
    from tf2_ros import TransformBroadcaster

    class GoPiGoNode(Node):
        def __init__(self):
            super().__init__("gopigo_node")
            p = self.declare_parameter
            self.drive = DiffDrive(
                wheel_diameter_m=p("wheel_diameter", 0.0665).value,
                track_m=p("track_width", 0.115).value,
                turn_scale=p("turn_scale", 1.0).value,
                dist_scale=p("dist_scale", 1.0).value,
                max_dps=p("max_dps", 300.0).value,
                left_scale=p("left_wheel_scale", 1.0).value,
                right_scale=p("right_wheel_scale", 1.0).value,
                use_gyro=p("use_gyro", True).value,
                gyro_scale=p("gyro_scale", 1.0).value)
            self.odom_frame = p("odom_frame", "odom").value
            self.base_frame = p("base_frame", "base_link").value

            self.rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.rx.bind(STATE_ADDR)
            self.rx.setblocking(False)
            self.tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

            self.odom_pub = self.create_publisher(Odometry, "odom", 20)
            self.volt_pub = self.create_publisher(Float32, "battery_voltage", 5)
            self.lift_pub = self.create_publisher(Bool, "lifted", 5)
            self.lifted = False
            self.att_pub = self.create_publisher(Vector3, "attitude", 5)   # x = roll, y = pitch (degrees)
            self.range_pub = {"us": self.create_publisher(Range, "range/ultrasonic", 5),
                              "tof": self.create_publisher(Range, "range/distance", 5)}
            self.range_t = 0.0
            self.attitude = None
            self.tf_pub = TransformBroadcaster(self)
            self.create_subscription(Twist, "cmd_vel", self.on_cmd, 10)

            self.cmd = (0.0, 0.0)
            self.cmd_t = 0.0
            self.was_moving = False
            self.last_state_t = 0.0
            self.warned = False
            self.last_volt = None
            self.heading_source = "encoders"

            self.create_timer(0.02, self.loop)         # encoders -> odom, 50 Hz
            self.create_timer(0.1, self.send_cmd)      # wheel speeds -> robot, 10 Hz
            self.create_timer(2.0, self.health)
            self.create_timer(0.2, self.send_attitude)
            self.get_logger().info(
                "gopigo_node ready (turn_scale=%.4f dist_scale=%.3f wheels L %.4f / R %.4f). "
                "Waiting for gopigo_udp.py ..."
                % (self.drive.turn_scale, self.drive.dist_scale, self.drive.left_scale, self.drive.right_scale))

        def on_cmd(self, msg):
            v, w = float(msg.linear.x), float(msg.angular.z)
            self.cmd = (v, w) if math.isfinite(v) and math.isfinite(w) else (0.0, 0.0)   # NaN/inf = stop
            self.cmd_t = time.time()

        def send_cmd(self):
            # no state from gopigo_udp.py lately (encoders failing, bridge gone): wheel odometry is frozen, so
            # driving on would be blind - stop until it reports again
            now = time.time()
            fresh = now - self.cmd_t < CMD_TIMEOUT_S and now - self.last_state_t < STATE_TIMEOUT_S
            v, w = self.cmd if fresh else (0.0, 0.0)
            if v != 0.0 or w != 0.0:
                left, right = self.drive.wheels(v, w)
                self.tx.sendto(json.dumps({"l": left, "r": right}).encode(), CMD_ADDR)
                self.was_moving = True
            elif self.was_moving:
                self.tx.sendto(json.dumps({"stop": 1}).encode(), CMD_ADDR)
                self.was_moving = False

        def loop(self):
            while True:
                try:
                    data, _ = self.rx.recvfrom(1024)
                except BlockingIOError:
                    break
                try:
                    st = json.loads(data.decode())
                    yaw = st.get("yaw")
                    self.drive.update(float(st["l"]), float(st["r"]), time.time(),
                                      None if yaw is None else float(yaw))
                    if self.drive.source != self.heading_source:
                        self.heading_source = self.drive.source
                        self.get_logger().info("Heading now from: %s" % self.heading_source)
                    self.last_state_t = time.time()
                    self.last_volt = st.get("volt")
                    if ("us" in st or "tof" in st) and time.time() - self.range_t > 0.1:
                        self.range_t = time.time()
                        self.publish_ranges(st)
                    if st.get("roll") is not None and st.get("pitch") is not None:
                        self.attitude = (float(st["roll"]), float(st["pitch"]))
                    lifted = bool(st.get("lifted", False))
                    if lifted != self.lifted:
                        self.lifted = lifted
                        self.lift_pub.publish(Bool(data=lifted))
                        self.get_logger().warn("Robot picked up" if lifted else "Robot put down")
                except Exception:
                    continue
            if time.time() - self.last_state_t < STATE_TIMEOUT_S:
                self.publish()                 # a frozen pose with a fresh time stamp would look like standing still

        def publish(self):
            d = self.drive
            now = self.get_clock().now().to_msg()
            qz, qw = math.sin(d.th / 2.0), math.cos(d.th / 2.0)

            t = TransformStamped()
            t.header.stamp = now
            t.header.frame_id = self.odom_frame
            t.child_frame_id = self.base_frame
            t.transform.translation.x = d.x
            t.transform.translation.y = d.y
            t.transform.rotation.z = qz
            t.transform.rotation.w = qw
            self.tf_pub.sendTransform(t)

            o = Odometry()
            o.header.stamp = now
            o.header.frame_id = self.odom_frame
            o.child_frame_id = self.base_frame
            o.pose.pose.position.x = d.x
            o.pose.pose.position.y = d.y
            o.pose.pose.orientation.z = qz
            o.pose.pose.orientation.w = qw
            o.twist.twist.linear.x = d.v
            o.twist.twist.angular.z = d.w
            self.odom_pub.publish(o)

        def publish_ranges(self, st):
            now = self.get_clock().now().to_msg()
            for key, frame, fov, rmin in (("us", "ultrasonic", 0.5, 0.03), ("tof", "distance_sensor", 0.44, 0.03)):
                if key not in st:
                    continue
                m = Range()
                m.header.stamp = now
                m.header.frame_id = frame
                m.radiation_type = Range.ULTRASOUND if key == "us" else Range.INFRARED
                m.field_of_view = fov
                m.min_range, m.max_range = rmin, 2.0
                v = st.get(key)
                m.range = float(v) / 1000.0 if v is not None else float("inf")    # inf = nothing in range
                self.range_pub[key].publish(m)

        def send_attitude(self):
            if self.attitude is not None and time.time() - self.last_state_t < 1.0:
                self.att_pub.publish(Vector3(x=self.attitude[0], y=self.attitude[1], z=0.0))

        def health(self):
            alive = time.time() - self.last_state_t < 1.0
            if alive and self.last_volt is not None:
                self.volt_pub.publish(Float32(data=float(self.last_volt)))
            if alive:
                self.lift_pub.publish(Bool(data=self.lifted))
            if alive and self.warned:
                self.get_logger().info("gopigo_udp.py is sending encoder data again.")
                self.warned = False
            elif not alive and not self.warned:
                self.get_logger().warn(
                    "No encoder data from gopigo_udp.py - the robot is treated as standing still. "
                    "Start it on the Pi: python3 gopigo_udp.py")
                self.warned = True

    rclpy.init()
    node = GoPiGoNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.tx.sendto(json.dumps({"stop": 1}).encode(), CMD_ADDR)
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

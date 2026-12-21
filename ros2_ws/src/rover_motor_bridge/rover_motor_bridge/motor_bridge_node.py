#!/usr/bin/env python3
"""
rover_motor_bridge: ONE ROS 2 node that talks to both Pico motor controllers.

Inputs
	/cmd_vel         geometry_msgs/Twist  normal drive command (teleop, Nav2)
	/cmd_vel_left    geometry_msgs/Twist  debug: left side only  (uses linear.x)
	/cmd_vel_right   geometry_msgs/Twist  debug: right side only (uses linear.x)

Outputs
	/odom                        nav_msgs/Odometry
	TF  odom -> base_link
	/motor_current_left|right    std_msgs/Float32
	/encoder_front_left|right    std_msgs/Int32
	/encoder_rear_left|right     std_msgs/Int32

LIMITATIONS: the Pico firmware only understands forward / backward / stop at a FIXED speed (0.5 duty).
	This node turns /cmd_vel into a direction for each side, it cannot change the speed. 
	Speed control needs a firmware change.

Sign conventions
	* The firmware already compensates for the mirrored right motor, so a
		"forward" byte makes BOTH sides drive the rover forward.
	* The right encoders count DOWN when driving forward, so right_sign = -1.
	* Positive angular.z = turn left (counter-clockwise).

ROVER MEASUREMENTS (the values themselves are the constants in the ROVER MEASUREMENTS block near 
	the top of this file, and everything else is calculated from them)

	Measured:
		wheelbase: 9.25 in = 0.235 m (front axle to rear axle, centers)
		track width: 13.5 in = 0.343 m (left wheel center to right wheel center)
		wheel diameter: 65 mm = 0.065 m (listing value; hand measurement about 64 mm)
			"1/14 Pre-glued Wheel & Tire, 12 mm hex, ARRMA Mojave"

	Motor: DFRobot FIT0403, 12 V DC, 90:1 metal gearbox, with encoder
		rated speed: 122 rpm (+/-10 %) at 12 V
		encoder: 16 counts per motor-shaft rev (one channel)
			all 4 edges of A and B are counted, so 64 counts per motor rev
		gear ratio: 90:1
		stall: 7 A, 38 kg.cm
			two motors share each side's driver and current sensor,
			so a stalled side reads about 14 A

	Derived:
		counts per wheel rev = 16 x 4 x 90 = 5760
			the datasheet table says about 5756; the difference is 0.07 %
		wheel circumference = pi x 0.065 = 0.2042 m
		counts_per_meter = 5760 / 0.2042 = about 28,200 (parameter)
		track_width = 0.343 m (parameter)
		max speed at 12 V = 122 rpm x 0.2042 / 60 = about 0.415 m/s
		speed at 0.5 duty: about 5300 counts/s per side was observed
			5300 / 28200 = about 0.19 m/s
		full turn in place: each side travels pi x 0.343 = 1.077 m

	Calibrating counts_per_meter (wheels on the ground):
		1. Mark the start, drive straight about 1 m, stop, measure the distance.
		2. Read the encoder counts for the run
			the average of front and rear on one side
		3. counts_per_meter = counts / meters
		4. Store the result in COUNTS_PER_METER_CAL
			needs repeating after any wheel or tire change

	Calibrating track_width:
		skid steer slips, so the effective value is larger than the measured 0.343 m
		1. Spin in place and compare the yaw reported by /odom with the true yaw
			one full marked circle gives a true yaw of 2*pi
		2. new track_width = old track_width x (yaw reported / true yaw)
		3. Store the result in TRACK_WIDTH_CAL_M

	Sign conventions for the counts:
		LEFT encoders count UP when driving forward, RIGHT counts DOWN
			(mirrored mounting), so left_sign = +1 and right_sign = -1

Example commands (wheels lifted off the ground)
	ros2 run rover_motor_bridge motor_bridge
	ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}"
	ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{angular: {z: 0.5}}"
	ros2 topic echo /odom --field pose.pose.position
"""

import math
import re
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32, Int32
from tf2_ros import TransformBroadcaster
import serial

# ===========================================================================
# ROVER MEASUREMENTS: the only block that changes with the hardware.
# Everything below it (counts per meter, max speed, ...) is calculated from
# these numbers. Parameters can still override them at launch with
# --ros-args -p name:=value (see the parameters in MotorBridge.__init__).
# ===========================================================================
INCH = 0.0254

# wheels and chassis (measured) -------------------------------------------
WHEEL_DIAMETER_MM = 65.0 # tire diameter; changes with the wheels
TRACK_WIDTH_IN = 13.5 # left wheel center to right wheel center
WHEELBASE_IN = 9.25 # front axle to rear axle (used later for the URDF)

# motor + encoder (DFRobot FIT0403) ---------------------------------------
ENCODER_CPR = 16 # encoder pulses per MOTOR-shaft rev, per channel
EDGES_PER_PULSE = 4 # rising + falling on A and B = 4x decoding
GEAR_RATIO = 90.0 # motor shaft revs per wheel rev
MOTOR_RPM_AT_12V = 122.0 # rated wheel rpm at 12 V (datasheet, +/-10 %)

# calibration results (None = not calibrated, use the calculated value) ---
# After driving a measured distance:  COUNTS_PER_METER_CAL = counts / meters
COUNTS_PER_METER_CAL = None
# After spinning in place:  new = TRACK_WIDTH_CAL_M * (yaw reported / true yaw)
TRACK_WIDTH_CAL_M = None

# derived (calculated from the values above) ------------------------------
WHEEL_CIRCUMFERENCE_M = math.pi * WHEEL_DIAMETER_MM / 1000.0
COUNTS_PER_WHEEL_REV = ENCODER_CPR * EDGES_PER_PULSE * GEAR_RATIO # 5760
COUNTS_PER_METER = COUNTS_PER_METER_CAL or (COUNTS_PER_WHEEL_REV / WHEEL_CIRCUMFERENCE_M)
TRACK_WIDTH_M = TRACK_WIDTH_CAL_M or TRACK_WIDTH_IN * INCH
WHEELBASE_M = WHEELBASE_IN * INCH
MAX_SPEED_MPS = MOTOR_RPM_AT_12V * WHEEL_CIRCUMFERENCE_M / 60.0

# Byte protocol (must match the firmware)
CMD_FORWARD = 0x01
CMD_BACKWARD = 0x02
CMD_STOP = 0x03

# "Current: 0.43 A | EncFront: 0 EncRear: 0"
TELEMETRY_RE = re.compile(r'Current:\s*(-?\d+(?:\.\d+)?)\s*A\s*\|\s*EncFront:\s*(-?\d+)\s*EncRear:\s*(-?\d+)')


# ---------------------------------------------------------------------------
# Helpers (no ROS)
# ---------------------------------------------------------------------------
def parse_telemetry(line):
	"""Return (amps, enc_front, enc_rear) or None if the line isn't telemetry."""
	m = TELEMETRY_RE.search(line)
	if not m:
		return None
	return float(m.group(1)), int(m.group(2)), int(m.group(3))


def wheel_speeds(v, w, track_width):
	"""Left and right wheel speeds (m/s) for body speed v (m/s), turn rate w (rad/s)."""
	half = w * track_width / 2.0
	return v - half, v + half


def speed_to_cmd(speed, deadband):
	"""Map a wheel speed to a firmware byte (direction only, fixed speed)."""
	if speed > deadband:
		return CMD_FORWARD
	if speed < -deadband:
		return CMD_BACKWARD
	return CMD_STOP


def integrate(x, y, th, d_left, d_right, track_width):
	"""Advance the pose by wheel travel distances (m). Returns x, y, th, d, dth."""
	d = (d_left + d_right) / 2.0
	dth = (d_right - d_left) / track_width
	x += d * math.cos(th + dth / 2.0)
	y += d * math.sin(th + dth / 2.0)
	th += dth
	return x, y, th, d, dth


# ---------------------------------------------------------------------------
# One side (one Pico)
# ---------------------------------------------------------------------------
class Side:
	def __init__(self, name):
		self.name = name
		self.ser = None
		self.thread = None
		self.cmd = CMD_STOP
		self.lock = threading.Lock() # guards the telemetry fields below
		self.current = 0.0
		self.front = None
		self.rear = None
		self.updated = False


class MotorBridge(Node):

	def __init__(self):
		super().__init__('motor_bridge')

		# parameters (settable on the command line or in a yaml file) -------------
		self.declare_parameter('left_port', '/dev/ttyAMA2')
		self.declare_parameter('right_port', '/dev/ttyAMA3')
		self.declare_parameter('baud', 115200)
		# Defaults come from the ROVER MEASUREMENTS block at the top of the file.
		# For skid-steer the effective track width is larger than the measured
		# one; it is calibrated by spinning in place.
		self.declare_parameter('track_width', TRACK_WIDTH_M) # m
		# counts per wheel rev / wheel circumference; calibrated with a 1 m drive.
		self.declare_parameter('counts_per_meter', COUNTS_PER_METER)
		self.declare_parameter('left_sign', 1.0)
		self.declare_parameter('right_sign', -1.0)
		self.declare_parameter('deadband', 0.02) # m/s below which a side stops
		self.declare_parameter('cmd_timeout', 0.5) # s without /cmd_vel -> stop
		self.declare_parameter('resend_period', 0.1) # s between byte resends
		self.declare_parameter('max_jump', 0.5) # m; bigger jump = Pico reset
		self.declare_parameter('odom_frame', 'odom')
		self.declare_parameter('base_frame', 'base_link')
		self.declare_parameter('publish_tf', True)

		p = self.get_parameter
		self.track = p('track_width').value
		self.cpm = p('counts_per_meter').value
		self.get_logger().info(
			'wheel %.1f mm | track %.3f m | %.0f counts/rev | %.0f counts/m | '
			'max %.2f m/s' % (WHEEL_DIAMETER_MM, self.track, COUNTS_PER_WHEEL_REV,
					self.cpm, MAX_SPEED_MPS))
		self.signs = {'left': p('left_sign').value, 'right': p('right_sign').value}
		self.deadband = p('deadband').value
		self.cmd_timeout = p('cmd_timeout').value
		self.max_jump = p('max_jump').value
		self.odom_frame = p('odom_frame').value
		self.base_frame = p('base_frame').value
		self.publish_tf = p('publish_tf').value

		self.sides = {'left': Side('left'), 'right': Side('right')}
		ports = {'left': p('left_port').value, 'right': p('right_port').value}
		baud = p('baud').value

		for name, side in self.sides.items():
			self.get_logger().info(f'Opening {ports[name]} for {name}...')
			side.ser = serial.Serial(ports[name], baud, timeout=0.1)

		# publishers --------------------------------------------------------------
		self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
		self.tf_broadcaster = TransformBroadcaster(self)
		self.pubs = {}
		for name in self.sides:
			self.pubs[name] = (self.create_publisher(Float32, f'motor_current_{name}', 10),
					self.create_publisher(Int32, f'encoder_front_{name}', 10),
					self.create_publisher(Int32, f'encoder_rear_{name}', 10),
					)

		# subscribers -------------------------------------------------------------
		self.create_subscription(Twist, 'cmd_vel', self.on_cmd_vel, 10)
		self.create_subscription(
			Twist, 'cmd_vel_left', lambda m: self.on_side_cmd('left', m), 10)
		self.create_subscription(
			Twist, 'cmd_vel_right', lambda m: self.on_side_cmd('right', m), 10)

		# state -------------------------------------------------------------------
		self.last_cmd_time = 0.0 # time.monotonic() of last command
		self.x = self.y = self.th = 0.0
		self.prev_pos = None # {'left': m, 'right': m}
		self.last_odom_time = None

		# reader threads, then timers ---------------------------------------------
		self.running = True
		for side in self.sides.values():
			side.thread = threading.Thread(
				target=self.reader, args=(side,), daemon=True)
			side.thread.start()

		self.create_timer(p('resend_period').value, self.send_commands)
		self.create_timer(0.02, self.poll) # publish telemetry + odometry at <= 50 Hz

		self.get_logger().info('motor_bridge ready')

	# commands ----------------------------------------------------------------
	def on_cmd_vel(self, msg):
		v, w = msg.linear.x, msg.angular.z
		left, right = wheel_speeds(v, w, self.track)
		self.sides['left'].cmd = speed_to_cmd(left, self.deadband)
		self.sides['right'].cmd = speed_to_cmd(right, self.deadband)
		self.last_cmd_time = time.monotonic()

	def on_side_cmd(self, name, msg):
		self.sides[name].cmd = speed_to_cmd(msg.linear.x, self.deadband)
		self.last_cmd_time = time.monotonic()

	def send_commands(self):
		"""Resend the current command often enough to satisfy the firmware watchdog."""
		if time.monotonic() - self.last_cmd_time > self.cmd_timeout:
			for side in self.sides.values():
				side.cmd = CMD_STOP
		for side in self.sides.values():
			self.write_byte(side, side.cmd)

	def write_byte(self, side, byte):
		try:
			side.ser.write(bytes([byte]))
		except (serial.SerialException, OSError) as e:
			self.get_logger().error(
				f'{side.name}: write failed: {e}', throttle_duration_sec=2.0)

	# telemetry ---------------------------------------------------------------
	def reader(self, side):
		"""Background thread: read lines from one Pico, store the latest values."""
		buf = b''
		while self.running:
			try:
				data = side.ser.read(256)
			except (serial.SerialException, OSError, TypeError):
				if self.running:
					self.get_logger().error(f'{side.name}: serial read failed, reader stopped')
				return
			if not data:
				continue
			buf += data
			while b'\n' in buf:
				line, buf = buf.split(b'\n', 1)
				parsed = parse_telemetry(line.decode('utf-8', errors='replace'))
				if parsed:
					with side.lock:
						side.current, side.front, side.rear = parsed
						side.updated = True

	def poll(self):
		any_update = False
		for name, side in self.sides.items():
			with side.lock:
				if not side.updated:
					continue
				side.updated = False
				cur, front, rear = side.current, side.front, side.rear
			any_update = True
			pc, pf, pr = self.pubs[name]
			pc.publish(Float32(data=float(cur)))
			pf.publish(Int32(data=int(front)))
			pr.publish(Int32(data=int(rear)))
		if any_update:
			self.update_odom()

	# odometry ----------------------------------------------------------------
	def side_position(self, name):
		"""Cumulative travel of one side in meters (front/rear encoders averaged)."""
		side = self.sides[name]
		with side.lock:
			front, rear = side.front, side.rear
		if front is None or rear is None:
			return None
		return self.signs[name] * ((front + rear) / 2.0) / self.cpm

	def update_odom(self):
		pos = {n: self.side_position(n) for n in self.sides}
		if pos['left'] is None or pos['right'] is None:
			return
		now = self.get_clock().now()
		if self.prev_pos is None:
			self.prev_pos, self.last_odom_time = pos, now
			return

		d_left = pos['left'] - self.prev_pos['left']
		d_right = pos['right'] - self.prev_pos['right']
		dt = (now - self.last_odom_time).nanoseconds * 1e-9
		self.prev_pos, self.last_odom_time = pos, now

		if abs(d_left) > self.max_jump or abs(d_right) > self.max_jump:
			self.get_logger().warn('Encoder jump too large (Pico reset?); skipping this odometry update')
			return
		if dt <= 0.0:
			return

		self.x, self.y, self.th, d, dth = integrate(
			self.x, self.y, self.th, d_left, d_right, self.track)
		self.publish_odom(now, d / dt, dth / dt)

	def publish_odom(self, now, vx, wz):
		stamp = now.to_msg()
		qz, qw = math.sin(self.th / 2.0), math.cos(self.th / 2.0)

		odom = Odometry()
		odom.header.stamp = stamp
		odom.header.frame_id = self.odom_frame
		odom.child_frame_id = self.base_frame
		odom.pose.pose.position.x = self.x
		odom.pose.pose.position.y = self.y
		odom.pose.pose.orientation.z = qz
		odom.pose.pose.orientation.w = qw
		odom.twist.twist.linear.x = vx
		odom.twist.twist.angular.z = wz
		# Rough covariances (skid-steer slips, yaw is the least trustworthy).
		pose_cov = [0.0] * 36
		twist_cov = [0.0] * 36
		for i, val in ((0, 0.05), (7, 0.05), (14, 1e6), (21, 1e6), (28, 1e6), (35, 0.2)):
			pose_cov[i] = val
		for i, val in ((0, 0.02), (7, 1e6), (14, 1e6), (21, 1e6), (28, 1e6), (35, 0.1)):
			twist_cov[i] = val
		odom.pose.covariance = pose_cov
		odom.twist.covariance = twist_cov
		self.odom_pub.publish(odom)

		if self.publish_tf:
			t = TransformStamped()
			t.header.stamp = stamp
			t.header.frame_id = self.odom_frame
			t.child_frame_id = self.base_frame
			t.transform.translation.x = self.x
			t.transform.translation.y = self.y
			t.transform.rotation.z = qz
			t.transform.rotation.w = qw
			self.tf_broadcaster.sendTransform(t)

	# shutdown ----------------------------------------------------------------
	def shutdown(self):
		"""Stop the motors, let the reader threads finish, close the ports."""
		self.running = False
		for side in self.sides.values():
			for _ in range(3):
				self.write_byte(side, CMD_STOP)
		time.sleep(0.05)
		for side in self.sides.values():
			if side.thread is not None:
				side.thread.join(timeout=0.5)
			try:
				side.ser.close()
			except (serial.SerialException, OSError):
				pass


def main(args=None):
	rclpy.init(args=args)
	node = MotorBridge()
	try:
		rclpy.spin(node)
	except (KeyboardInterrupt, ExternalShutdownException):
		pass
	finally:
		node.shutdown()
		node.destroy_node()
		if rclpy.ok():
			rclpy.shutdown()


if __name__ == '__main__':
	main()

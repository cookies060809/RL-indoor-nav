#!/usr/bin/env python3
"""Steer the Gazebo `moving_obstacle` model through /obstacle/cmd_vel.

Three measured properties of libgazebo_ros_planar_move.so on this build decide
the design:

* It reports the link's real pose on /obstacle/odom, which matches
  `gz model -m moving_obstacle -p` to a few centimetres, so the tracker closes
  the loop on a measurement instead of integrating its own commands.
* It does not follow angular speed: 0.8 rad/s produced 0.12 rad/s and 2.0 rad/s
  produced -0.37 rad/s. The model heading therefore stays at its spawn value of
  zero and every travel direction is reached by strafing, i.e. by filling
  linear.x/linear.y in the (fixed) body frame. The obstacle is a cylinder, so a
  constant heading costs nothing visually.
* Its linear speed carries a near-constant loss of about 0.10 m/s against
  ground truth, and contact friction is not the cause: a commanded 0.25 m/s
  travelled 0.147 m/s at mu 0 and 0.167 m/s at mu 0.6, and 0.42 m/s travelled
  0.316 m/s. The walker therefore learns the loss while cruising and adds it
  back, so the `speed` parameter is the speed the simulator actually produces
  rather than a request to the plugin.

Because body frame and Gazebo world frame coincide, /obstacle/pose is where the
simulator put the model rather than a dead-reckoning estimate. It is labelled
`map` because the course map frame sits within about 0.1 m of the world frame in
this world (measured by export_home_layout.py); treat that as an alignment
approximation, not ground truth.
"""
import math

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class MovingObstacle(Node):
    def __init__(self):
        super().__init__('moving_obstacle')

        def value(name, default):
            return self.declare_parameter(name, default).value

        self.mode = str(value('mode', 'cross'))
        self.speed = float(value('speed', 0.25))
        self.gain = float(value('gain', 1.5))
        self.dwell = float(value('dwell', 2.0))
        self.cycles = int(value('cycles', 2))
        self.arrive_tol = float(value('arrive_tol', 0.08))
        self.rate = float(value('rate', 20.0))
        self.radius = float(value('radius', 1.2))
        waypoints = str(value('waypoints', ''))
        points = [(-6.0, -0.5)]
        if waypoints:
            points = []
            for item in waypoints.split(';'):
                if item.strip():
                    x, y = item.split(',')
                    points.append((float(x), float(y)))
        self.points = points
        self.target = 1 % len(points)
        self.dwell_left = 0.0
        self.completed = 0
        self.phase = 0.0
        self.stopped = self.mode == 'hold' or len(points) < 2
        self.odom = None
        self.previous = None
        self.measured = None
        self.loss = 0.0
        self.uptime = 0.0
        self.log_every = float(value('log_every', 5.0))
        self.last_tick = self.get_clock().now()

        self.cmd_pub = self.create_publisher(Twist, '/obstacle/cmd_vel', 10)
        self.pose_pub = self.create_publisher(PoseStamped, '/obstacle/pose', 10)
        self.create_subscription(Odometry, '/obstacle/odom', self.on_odom, 10)
        self.create_timer(1.0 / self.rate, self.tick)
        self.get_logger().info(
            f'moving_obstacle mode={self.mode} points={self.points} speed={self.speed}')

    def on_odom(self, msg):
        self.odom = msg

    def _goal(self, dt):
        """Return the point to chase and whether waypoint dwelling applies."""
        if self.mode != 'circle':
            return self.points[self.target], False
        centre = (self.points[0][0], self.points[0][1] + self.radius)
        self.phase += self.speed / max(self.radius, 0.1) * dt
        return (centre[0] + self.radius * math.sin(self.phase),
                centre[1] - self.radius * math.cos(self.phase)), True

    def _command(self, dt):
        msg = Twist()
        if self.stopped or self.odom is None:
            return msg
        x = self.odom.pose.pose.position.x
        y = self.odom.pose.pose.position.y
        # Measured planar speed, low-passed: the plugin is honest about where the
        # model is, so this is the only way to know how fast it really goes.
        if self.previous is not None and dt > 0.0:
            step = math.hypot(x - self.previous[0], y - self.previous[1]) / dt
            self.measured = step if self.measured is None else 0.8 * self.measured + 0.2 * step
        self.previous = (x, y)
        (tx, ty), continuous = self._goal(dt)
        dx, dy = tx - x, ty - y
        distance = math.hypot(dx, dy)
        if distance <= self.arrive_tol and not continuous:
            self.dwell_left += dt
            if self.dwell_left >= self.dwell:
                self.dwell_left = 0.0
                self.completed += 1
                if self.cycles > 0 and self.completed >= self.cycles * (len(self.points) - 1):
                    self.stopped = True
                    self.get_logger().info('moving_obstacle finished its route')
                else:
                    self.target = (self.target + 1) % len(self.points)
            return msg
        desired = self.speed if continuous else min(self.gain * distance, self.speed)
        if self.measured is not None and desired >= self.speed:
            # Cruise only: learning the loss while converging would fold the
            # position error into a velocity estimate.
            self.loss = max(0.0, min(self.speed, self.loss + 0.6 * (self.speed - self.measured) * dt))
        magnitude = min(2.0 * self.speed, desired + self.loss)
        msg.linear.x = magnitude * dx / max(distance, 1e-6)
        msg.linear.y = magnitude * dy / max(distance, 1e-6)
        return msg

    def tick(self):
        now = self.get_clock().now()
        dt = max(0.0, min(0.5, (now - self.last_tick).nanoseconds / 1e9))
        self.last_tick = now
        cmd = self._command(dt)
        self.cmd_pub.publish(cmd)
        if self.odom is None:
            return
        stamp = PoseStamped()
        stamp.header.stamp = now.to_msg()
        stamp.header.frame_id = 'map'
        stamp.pose.position.x = self.odom.pose.pose.position.x
        stamp.pose.position.y = self.odom.pose.pose.position.y
        self.pose_pub.publish(stamp)
        self.uptime += dt
        if self.uptime >= self.log_every:
            self.uptime = 0.0
            self.get_logger().info(
                f'target={self.points[self.target]} '
                f'pose=({stamp.pose.position.x:.2f},{stamp.pose.position.y:.2f}) '
                f'measured={self.measured if self.measured is None else round(self.measured, 3)} '
                f'loss={self.loss:.3f} done={self.completed} cmd=({cmd.linear.x:.2f},{cmd.linear.y:.2f})')

    def halt(self):
        """Stop commanded motion before the node disappears; a SIGINT teardown
        invalidates the context, in which case the plugin's own command timeout
        is what parks the obstacle."""
        spins = 0
        while rclpy.ok() and spins < 20:
            self.cmd_pub.publish(Twist())
            rclpy.spin_once(self, timeout_sec=0.05)
            spins += 1


def main():
    rclpy.init()
    node = MovingObstacle()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.halt()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

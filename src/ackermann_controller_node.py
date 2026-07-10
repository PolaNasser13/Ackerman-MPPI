#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64MultiArray

STEER_X        = 0.34672
STEER_Y        = 0.2949
WHEEL_Y_OFFSET = 0.0782
WHEEL_R        = 0.09

L      = 2.0 * STEER_X
W      = 2.0 * (STEER_Y - WHEEL_Y_OFFSET)

CONTROL_HZ    = 20.0
VX_ACCEL      = 5.5
VX_DECEL      = 5.0
STEER_RATE    = math.radians(220.0)
CMD_TIMEOUT   = 0.5
VX_FLOOR      = 0.08
STEER_LP_ALPHA = 0.60
STEER_DEAD     = math.radians(0.6)
STEER_ZERO     = math.radians(0.4)


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class RateLimiter:
    def __init__(self, rate_up, rate_dn=None, v=0.0):
        self.rate_up = rate_up
        self.rate_dn = rate_dn if rate_dn is not None else rate_up
        self.v = v

    def step(self, target, dt):
        if target > self.v:
            max_d = self.rate_up * dt
        else:
            max_d = self.rate_dn * dt
        self.v += clamp(target - self.v, -max_d, max_d)
        if (target >= 0) != (self.v >= 0) and abs(self.v) > abs(target):
            self.v = target
        return self.v

    def reset(self, v=0.0):
        self.v = v


class AckermannNode(Node):

    def __init__(self):
        super().__init__('ackermann_controller_node')

        self.declare_parameter('wheel_base',    L)
        self.declare_parameter('track_width',   W)
        self.declare_parameter('wheel_radius',  WHEEL_R)
        self.declare_parameter('vx_max',        1.20)
        self.declare_parameter('vx_min',        -0.60)
        self.declare_parameter('wz_max',        1.80)
        self.declare_parameter('max_accel',     VX_ACCEL)
        self.declare_parameter('max_decel',     VX_DECEL)
        self.declare_parameter('max_steer_deg', 52.0)

        self.L    = self.get_parameter('wheel_base').value
        self.W    = self.get_parameter('track_width').value
        self.R    = self.get_parameter('wheel_radius').value
        self.vmax = self.get_parameter('vx_max').value
        self.vmin = self.get_parameter('vx_min').value
        self.wz_max = self.get_parameter('wz_max').value
        accel     = self.get_parameter('max_accel').value
        decel     = self.get_parameter('max_decel').value
        self.max_steer = math.radians(self.get_parameter('max_steer_deg').value)

        self.half_w = self.W / 2.0
        self.r_min  = self.L / math.tan(self.max_steer)

        self.dt = 1.0 / CONTROL_HZ

        self.cmd_vx        = 0.0
        self.cmd_wz        = 0.0
        self.last_cmd_t    = self.get_clock().now()
        self.filtered_steer = 0.0

        self.vx_lim = RateLimiter(accel, decel)
        self.st_lim = RateLimiter(STEER_RATE)

        self.steer_pub = self.create_publisher(
            Float64MultiArray, '/steeringController/commands', 10)
        self.wheel_pub = self.create_publisher(
            Float64MultiArray, '/wheelVelocityController/commands', 10)

        self.create_subscription(Twist, '/cmd_vel', self._cmd_cb, 10)
        self.create_timer(self.dt, self._control_loop)
        self.create_timer(0.1,    self._timeout_check)

        self.get_logger().info(
            f"Ackermann: L={self.L:.5f} W={self.W:.5f} "
            f"max_steer={math.degrees(self.max_steer):.1f}deg "
            f"R_min={self.r_min:.4f} Hz={CONTROL_HZ}"
        )

    def _cmd_cb(self, msg: Twist):
        if not all(math.isfinite(v) for v in (msg.linear.x, msg.angular.z)):
            return
        self.cmd_vx = clamp(msg.linear.x, self.vmin, self.vmax)
        self.cmd_wz = clamp(msg.angular.z, -self.wz_max, self.wz_max)
        self.last_cmd_t = self.get_clock().now()

    def _timeout_check(self):
        age = (self.get_clock().now() - self.last_cmd_t).nanoseconds * 1e-9
        if age > CMD_TIMEOUT:
            self.cmd_vx = 0.0
            self.cmd_wz = 0.0

    def _compute_raw_steer(self, vx, wz):
        if abs(wz) < 0.015:
            return 0.0
        v_eff = max(abs(vx), VX_FLOOR)
        if vx < 0.0:
            v_eff = -v_eff
        raw = math.atan(self.L * wz / v_eff)
        return clamp(raw, -self.max_steer, self.max_steer)

    def _smooth_steer(self, raw_steer):
        delta = raw_steer - self.filtered_steer

        if abs(delta) < STEER_DEAD:
            return self.filtered_steer

        # FIX (root cause of "oscillates in place for a long time, never
        # settles into a decision"): this branch used to return
        # self.filtered_steer * 0.75 whenever the target briefly flipped
        # sign with a small delta -- i.e. it actively pulled the steering
        # angle back toward zero instead of moving it toward the actual
        # new target. Every small pure-pursuit correction near a
        # zero-crossing (very common right at the goal_tol_angle_
        # deadband edge upstream) re-triggered this decay, so the
        # filtered steering angle kept getting yanked back before ever
        # reaching a new stable value -- a sustained limit cycle around
        # zero rather than a one-off debounce. Replaced with a genuine
        # low-pass step toward raw_steer (same behavior as the normal
        # case below) so a real, sustained direction change is tracked
        # instead of fought.
        return STEER_LP_ALPHA * raw_steer + (1.0 - STEER_LP_ALPHA) * self.filtered_steer

    def _ackermann_wheels(self, vx, steer):
        if abs(steer) < STEER_ZERO:
            om = vx / self.R
            return 0.0, 0.0, om, om, om, om

        sign = math.copysign(1.0, steer)
        Rc   = max(self.L / math.tan(abs(steer)), self.r_min * 0.95)

        Ri = max(Rc - self.half_w, 0.001)
        Ro = Rc + self.half_w

        d_in  = math.atan2(self.L, Ri)
        d_out = math.atan2(self.L, Ro)

        if steer > 0:
            d_FL, d_FR = sign * d_in,  sign * d_out
            r_FL, r_FR = math.hypot(self.L, Ri), math.hypot(self.L, Ro)
            r_RL, r_RR = Ri, Ro
        else:
            d_FL, d_FR = sign * d_out, sign * d_in
            r_FL, r_FR = math.hypot(self.L, Ro), math.hypot(self.L, Ri)
            r_RL, r_RR = Ro, Ri

        r_max  = max(r_FL, r_FR, r_RL, r_RR)
        vx_cap = self.vmax * Rc / r_max
        vx_use = clamp(vx, -vx_cap, vx_cap)

        k = vx_use / (self.R * Rc)
        return d_FL, d_FR, k * r_FL, k * r_FR, k * r_RL, k * r_RR

    def _control_loop(self):
        vx = self.vx_lim.step(self.cmd_vx, self.dt)
        wz = self.cmd_wz

        raw_steer = self._compute_raw_steer(vx, wz)
        smoothed  = self._smooth_steer(raw_steer)
        steer     = self.st_lim.step(smoothed, self.dt)
        self.filtered_steer = steer

        d_FL, d_FR, v_FL, v_FR, v_RL, v_RR = self._ackermann_wheels(vx, steer)

        sm = Float64MultiArray()
        sm.data = [d_FL, 0.0, d_FR, 0.0]
        self.steer_pub.publish(sm)

        wm = Float64MultiArray()
        wm.data = [v_FL, v_RL, v_FR, v_RR]
        self.wheel_pub.publish(wm)


def main(args=None):
    rclpy.init(args=args)
    node = AckermannNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
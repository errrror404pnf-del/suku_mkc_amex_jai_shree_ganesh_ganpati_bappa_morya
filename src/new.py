import rclpy
from rclpy.node import Node

import numpy as np
import casadi as ca
from geometry_msgs.msg import PoseStamped, Accel, Vector3
from nav_msgs.msg import Odometry

#from plankton_utils.time import time_in_float_sec_from_msg
from tf_transformations import quaternion_matrix


class MPCControllerNode(Node):
    def __init__(self):
        super().__init__('mpc_controller')

        self.dt = 0.1
        self.T = 2.0
        self.N = int(self.T / self.dt)

        self.gz = 9.81
        self.s_dim = 10  # [px, py, pz, qw, qx, qy, qz, vx, vy, vz]
        self.u_dim = 4   # [thrust, wx, wy, wz]

        self.goal_pose = np.zeros(7)  # [px, py, pz, qw, qx, qy, qz]
        self._init_mpc()

        self.sub_cmd_pose = self.create_subscription(PoseStamped, 'cmd_pose', self.cmd_pose_cb, 10)
        self.sub_odom = self.create_subscription(Odometry, 'rexrov/odom', self.odom_cb, 10)
        self.pub_cmd_accel = self.create_publisher(Accel, 'cmd_accel', 10)

    def cmd_pose_cb(self, msg):
        self.get_logger().info("Received pose message")
        p = msg.pose.position
        q = msg.pose.orientation
        self.goal_pose = np.array([p.x, p.y, p.z, q.w, q.x, q.y, q.z])

    # def odom_cb(self, msg):
    #     self.get_logger().info("Received odometry message")
    #     # Parse current state
    #     p = msg.pose.pose.position
    #     q = msg.pose.pose.orientation
    #     v = msg.twist.twist.linear
    #     q_array = np.array([q.w, q.x, q.y, q.z])

    #     state_now = np.array([
    #         p.x, p.y, p.z,
    #         q.w, q.x, q.y, q.z,
    #         v.x, v.y, v.z
    #     ])

    #     # Build reference input
    #     ref_traj = np.tile(np.concatenate([self.goal_pose, [0.0, 0.0, 0.0]]), self.N)
    #     ref_final = np.concatenate([self.goal_pose, [0.0, 0.0, 0.0]])
    #     ref_input = np.concatenate([state_now, ref_traj, ref_final])

    #     # Solve MPC
    #     u_opt, _ = self.solve_mpc(ref_input)

    #     # Rotate thrust (0, 0, thrust) to world frame
    #     R = quaternion_matrix(q_array)[0:3, 0:3]
    #     thrust_vector_body = np.array([0.0, 0.0, u_opt[0]])
    #     linear_accel_world = R @ thrust_vector_body

    #     # Format message
    #     cmd = Accel()
    #     cmd.linear = Vector3(
    #         x=linear_accel_world[0],
    #         y=linear_accel_world[1],
    #         z=linear_accel_world[2]
    #     )
    #     cmd.angular = Vector3(
    #         x=u_opt[1],
    #         y=u_opt[2],
    #         z=u_opt[3]
    #     )
    #     self.pub_cmd_accel.publish(cmd)

    def odom_cb(self, msg):
        self.get_logger().info("Received odometry message")
        # Parse current state
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        v = msg.twist.twist.linear
        q_array = np.array([q.w, q.x, q.y, q.z])

        state_now = np.array([
            p.x, p.y, p.z,
            q.w, q.x, q.y, q.z,
            v.x, v.y, v.z
        ])

        # --- ✅ FIXED: Build reference input with correct shape
        per_step_ref = np.concatenate([self.goal_pose, [0.0, 0.0, 0.0]])  # length 10
        per_step_full = np.concatenate([per_step_ref, np.zeros(3)])  # 10 + 3 = 13
        ref_traj = np.tile(per_step_full, self.N)  # shape = N * 13 = 260

        ref_final = per_step_ref  # only 10 = s_dim

        ref_input = np.concatenate([state_now, ref_traj, ref_final])  # Total = 10 + 260 + 10 = 280 ✅

        # Solve MPC
        u_opt, _ = self.solve_mpc(ref_input)

        # Rotate thrust (0, 0, thrust) to world frame
        R = quaternion_matrix(q_array)[0:3, 0:3]
        thrust_vector_body = np.array([0.0, 0.0, u_opt[0]])
        linear_accel_world = R @ thrust_vector_body

        # Format message
        cmd = Accel()
        cmd.linear = Vector3(
            x=linear_accel_world[0],
            y=linear_accel_world[1],
            z=linear_accel_world[2]
        )
        cmd.angular = Vector3(
            x=u_opt[1],
            y=u_opt[2],
            z=u_opt[3]
        )
        self.pub_cmd_accel.publish(cmd)


    def _init_mpc(self):
        px, py, pz = ca.SX.sym('px'), ca.SX.sym('py'), ca.SX.sym('pz')
        qw, qx, qy, qz = ca.SX.sym('qw'), ca.SX.sym('qx'), ca.SX.sym('qy'), ca.SX.sym('qz')
        vx, vy, vz = ca.SX.sym('vx'), ca.SX.sym('vy'), ca.SX.sym('vz')
        thrust, wx, wy, wz = ca.SX.sym('thrust'), ca.SX.sym('wx'), ca.SX.sym('wy'), ca.SX.sym('wz')

        x = ca.vertcat(px, py, pz, qw, qx, qy, qz, vx, vy, vz)
        u = ca.vertcat(thrust, wx, wy, wz)

        x_dot = ca.vertcat(
            vx, vy, vz,
            0.5 * (-wx*qx - wy*qy - wz*qz),
            0.5 * ( wx*qw + wz*qy - wy*qz),
            0.5 * ( wy*qw - wz*qx + wx*qz),
            0.5 * ( wz*qw + wy*qx - wx*qy),
            2 * (qw*qy + qx*qz) * thrust,
            2 * (qy*qz - qw*qx) * thrust,
            (qw*qw - qx*qx - qy*qy + qz*qz) * thrust - self.gz
        )

        f = ca.Function('f', [x, u], [x_dot])
        self.f = f

        def rk4_step(x0, u):
            M = 4
            DT = self.dt / M
            X = x0
            for _ in range(M):
                k1 = DT * f(X, u)
                k2 = DT * f(X + 0.5*k1, u)
                k3 = DT * f(X + 0.5*k2, u)
                k4 = DT * f(X + k3, u)
                X = X + (k1 + 2*k2 + 2*k3 + k4) / 6
            return X

        self.F = ca.Function('F', [x, u], [rk4_step(x, u)])
        self.Fmap = self.F.map(self.N, "openmp")

        self.Q = np.diag([1000]*3 + [0]*4 + [10]*3)
        self.R = np.diag([0.1]*4)
        self._build_solver()

    def _build_solver(self):
        X = ca.SX.sym("X", self.s_dim, self.N+1)
        U = ca.SX.sym("U", self.u_dim, self.N)
        P = ca.SX.sym("P", self.s_dim + self.N * (self.s_dim + 3) + self.s_dim)

        obj = 0
        g = []
        g += [X[:, 0] - P[0:self.s_dim]]

        for k in range(self.N):
            ref_k = P[self.s_dim + k*(self.s_dim+3): self.s_dim + (k+1)*(self.s_dim+3)-3]
            delta_x = X[:, k+1] - ref_k
            delta_u = U[:, k] - ca.vertcat(self.gz, 0, 0, 0)
            obj += ca.mtimes([delta_x.T, self.Q, delta_x]) + ca.mtimes([delta_u.T, self.R, delta_u])
            x_next = self.F(X[:, k], U[:, k])
            g += [x_next - X[:, k+1]]

        delta_final = X[:, self.N] - P[self.s_dim + self.N*(self.s_dim+3):]
        obj += ca.mtimes([delta_final.T, self.Q, delta_final])

        vars = []
        lbx, ubx, x0 = [], [], []
        for k in range(self.N):
            vars += [U[:, k]]
            lbx += [2.0, -6.0, -6.0, -6.0]
            ubx += [20.0, 6.0, 6.0, 6.0]
            x0 += [self.gz, 0.0, 0.0, 0.0]
            vars += [X[:, k+1]]
            lbx += [-ca.inf]*self.s_dim
            ubx += [ ca.inf]*self.s_dim
            x0 += [0.0]*self.s_dim

        vars = [X[:, 0]] + vars
        x0 = [0.0]*self.s_dim + x0
        lbx = [-ca.inf]*self.s_dim + lbx
        ubx = [ ca.inf]*self.s_dim + ubx

        prob = {'f': obj, 'x': ca.vertcat(*vars), 'p': P, 'g': ca.vertcat(*g)}
        opts = {'ipopt.print_level': 0, 'print_time': 0}
        self.solver = ca.nlpsol("solver", "ipopt", prob, opts)
        self.x0 = x0
        self.lbx = lbx
        self.ubx = ubx

    # def solve_mpc(self, p_input):
    #     sol = self.solver(x0=self.x0, lbx=self.lbx, ubx=self.ubx, p=p_input,
    #                       lbg=[0]*self.s_dim*self.N, ubg=[0]*self.s_dim*self.N)
    #     sol_u = sol['x'][self.s_dim:self.s_dim+self.u_dim]
    #     return np.array(sol_u.full()).flatten(), sol

    def solve_mpc(self, p_input):
        num_constraints = self.s_dim * self.N + self.s_dim  # 200 + 10 = 210
        sol = self.solver(
            x0=self.x0,
            lbx=self.lbx,
            ubx=self.ubx,
            p=p_input,
            lbg=[0.0] * num_constraints,
            ubg=[0.0] * num_constraints
        )
        sol_u = sol['x'][self.s_dim:self.s_dim + self.u_dim]
        return np.array(sol_u.full()).flatten(), sol


def main(args=None):
    rclpy.init(args=args)
    node = MPCControllerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
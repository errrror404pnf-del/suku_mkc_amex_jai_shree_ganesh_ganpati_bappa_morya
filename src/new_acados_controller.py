#!/usr/bin/env python3
import rclpy
from rclpy.node import Node

import numpy as np
import casadi as ca

# acados imports
import acados_template
from acados_template import AcadosOcp, AcadosOcpSolver, AcadosModel

from geometry_msgs.msg import PoseStamped, Accel, Vector3
from nav_msgs.msg import Odometry

from tf_transformations import quaternion_matrix

class MPCControllerNode(Node):
    def __init__(self):
        super().__init__('mpc_controller_acados')

        # ----------------------------------------------------------------------
        # 1) MPC parameters
        # ----------------------------------------------------------------------
        self.dt = 0.1                # discretization step
        self.T = 2.0                 # prediction horizon [s]
        self.N = int(self.T / self.dt)  # number of intervals

        # gravity
        self.gz = 9.81

        # state dimension: [px, py, pz, qw, qx, qy, qz, vx, vy, vz]  (10 states)
        self.s_dim = 10
        # control dimension: [thrust, wx, wy, wz]  (4 inputs)
        self.u_dim = 4

        # initial goal reference (7 elements: [px, py, pz, qw, qx, qy, qz])
        self.goal_pose = np.zeros(7)

        # weight matrices (same as before)
        self.Q = np.diag([1000.0]*3 + [0.0]*4 + [10.0]*3)   # shape (10,10)
        self.R = np.diag([0.1]*4)                         # shape (4,4)

        # build the acados OCP once
        self._build_acados_solver()

        # ----------------------------------------------------------------------
        # 2) ROS2 publishers / subscribers
        # ----------------------------------------------------------------------
        # subscribe to commanded pose (“cmd_pose”, type PoseStamped)
        self.sub_cmd_pose = self.create_subscription(
            PoseStamped, 'cmd_pose', self.cmd_pose_cb, 10
        )
        # subscribe to odometry (“rexrov/odom”, type Odometry)
        self.sub_odom = self.create_subscription(
            Odometry, 'rexrov/odom', self.odom_cb, 10
        )
        # publish computed acceleration (“cmd_accel”, type Accel)
        self.pub_cmd_accel = self.create_publisher(Accel, 'cmd_accel', 10)

    # ──────────────────────────────────────────────────────────────────────────
    # Callback: update goal_pose whenever a new PoseStamped arrives
    # ──────────────────────────────────────────────────────────────────────────
    def cmd_pose_cb(self, msg: PoseStamped):
        p = msg.pose.position
        q = msg.pose.orientation
        # goal_pose = [px, py, pz, qw, qx, qy, qz]
        self.goal_pose = np.array([p.x, p.y, p.z, q.w, q.x, q.y, q.z])
        self.get_logger().info(f"[cmd_pose_cb] new goal_pose = {self.goal_pose}")

    # ──────────────────────────────────────────────────────────────────────────
    # Callback: run MPC whenever a new Odometry arrives
    # ──────────────────────────────────────────────────────────────────────────
    def odom_cb(self, msg: Odometry):
        # parse current state from odometry
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        v = msg.twist.twist.linear
        q_array = np.array([q.w, q.x, q.y, q.z])

        # state vector: [px, py, pz, qw, qx, qy, qz, vx, vy, vz]
        state_now = np.array([
            p.x, p.y, p.z,
            q.w, q.x, q.y, q.z,
            v.x, v.y, v.z
        ])

        # build the reference trajectory for all N stages + terminal stage
        #  - per-step reference (10 state + 3 zeros to match stage ref length):
        #      [px,py,pz,qw,qx,qy,qz, 0,0,0,   0,0,0]
        #    (the last three zeros correspond to “no reference” on the inputs)
        per_step_state_ref = np.concatenate([self.goal_pose, [0.0, 0.0, 0.0]])
        zero_input_ref = np.zeros(3)
        per_step_full_ref = np.concatenate([per_step_state_ref, zero_input_ref])
        # shape = (13,)
        # replicate for each of the N stages:
        # ref_traj has shape (N, 13) after tiling
        ref_traj = np.tile(per_step_full_ref, (self.N, 1))

        # terminal cost only needs state reference (10,)
        terminal_ref = per_step_state_ref.copy()

        # call acados solver
        u_opt = self.solve_mpc_acados(state_now, ref_traj, terminal_ref)

        # convert body‐thrust to world‐frame linear acceleration
        R_mat = quaternion_matrix(q_array)[0:3, 0:3]
        thrust_body = np.array([0.0, 0.0, u_opt[0]])
        linear_accel_world = R_mat @ thrust_body

        # publish Accel message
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

    # ──────────────────────────────────────────────────────────────────────────
    # Build the acados OCP solver
    # ──────────────────────────────────────────────────────────────────────────
    def _build_acados_solver(self):
        """
        Defines the CasADi symbolic model and generates an acados solver 
        (using acados_template). The solver is stored as self.acados_solver.
        """

        # 1) --- Define CasADi symbols for states & inputs
        px = ca.SX.sym('px')
        py = ca.SX.sym('py')
        pz = ca.SX.sym('pz')
        qw = ca.SX.sym('qw')
        qx = ca.SX.sym('qx')
        qy = ca.SX.sym('qy')
        qz = ca.SX.sym('qz')
        vx = ca.SX.sym('vx')
        vy = ca.SX.sym('vy')
        vz = ca.SX.sym('vz')
        x = ca.vertcat(px, py, pz, qw, qx, qy, qz, vx, vy, vz)

        thrust = ca.SX.sym('thrust')
        wx = ca.SX.sym('wx')
        wy = ca.SX.sym('wy')
        wz = ca.SX.sym('wz')
        u = ca.vertcat(thrust, wx, wy, wz)

        # 2) --- Define continuous‐time dynamics x_dot = f(x,u)
        x_dot = ca.vertcat(
            vx, 
            vy, 
            vz,
            0.5 * (-wx*qx - wy*qy - wz*qz),
            0.5 * ( wx*qw + wz*qy - wy*qz),
            0.5 * ( wy*qw - wz*qx + wx*qz),
            0.5 * ( wz*qw + wy*qx - wx*qy),
            2 * (qw*qy + qx*qz) * thrust,
            2 * (qy*qz - qw*qx) * thrust,
            (qw*qw - qx*qx - qy*qy + qz*qz) * thrust - self.gz
        )
        f_expl = ca.Function('f_expl', [x, u], [x_dot])

        # 3) --- Create an acados model
        model = AcadosModel()
        model.name = 'quadrotor_mpc'
        model.x = x
        model.u = u
        model.f_expl_expr = f_expl(x, u)

        # 4) --- Create the OCP object
        ocp = AcadosOcp()
        ocp.model = model

        # 5) --- Set horizon and dimensions
        ocp.dims.N = self.N
        ocp.dims.nx = self.s_dim
        ocp.dims.nu = self.u_dim

        # 6) --- Pick a cost type (linear least squares). We stack [x; u] at each stage.
        # stage cost:  y = [x; u],  y_ref = [x_ref; u_ref]
        ocp.cost.cost_type = 'LINEAR_LS'
        ocp.cost.W = np.block([
            [self.Q,                 np.zeros((self.s_dim, self.u_dim))],
            [np.zeros((self.u_dim, self.s_dim)),      self.R      ]
        ])
        ocp.cost.Vx = np.eye(self.s_dim)    # pick x components in y
        ocp.cost.Vu = np.eye(self.u_dim)    # pick u components in y
        ocp.cost.Vx = ca.DM.eye(self.s_dim) # see acados_template docs
        ocp.cost.Vu = ca.DM.eye(self.u_dim)

        # final cost: only depends on x_N
        ocp.cost.cost_type_e = 'LINEAR_LS'
        ocp.cost.W_e = self.Q
        ocp.cost.Vx_e = ca.DM.eye(self.s_dim)

        # 7) --- Set input constraints (bounds on u): 2.0 ≤ thrust ≤ 20.0,  -6 ≤ wx,wy,wz ≤ 6
        uc_min = np.array([2.0, -6.0, -6.0, -6.0])
        uc_max = np.array([20.0, 6.0, 6.0, 6.0])
        ocp.constraints.lbu = uc_min
        ocp.constraints.ubu = uc_max
        ocp.constraints.idxbu = np.arange(self.u_dim)  # apply to all 4 controls

        # no state constraints (leave default)

        # 8) --- Initial state constraint: x_0 = x0 (a parameter we will set each solve)
        ocp.constraints.x0 = ca.DM.zeros(self.s_dim)

        # 9) --- Configure solver options (SQP, qp solver, etc.)
        ocp.solver_options.tf = self.N * self.dt
        ocp.solver_options.qp_solver = 'FULL_CONDENSING_QPOASES'
        ocp.solver_options.hessian_approx = 'GAUSS_NEWTON'
        ocp.solver_options.integrator_type = 'ERK'      # explicit RK integrator
        ocp.solver_options.nlp_solver_type = 'SQP'

        # 10) --- Create the acados solver
        self.acados_solver = AcadosOcpSolver(ocp, json_file = f"{ocp.model.name}_acados_ocp.json")

        # Pre‐allocate storage for "y_ref" at each stage (size = N stage + 1 terminal stage)
        #   each stage has length ny = nx + nu = 10 + 4 = 14
        #   terminal stage has ny_e = nx = 10
        self.ny = self.s_dim + self.u_dim
        self.ny_e = self.s_dim

        # Note: we'll dynamically update “y_ref” at each MPC call

    # ──────────────────────────────────────────────────────────────────────────
    # Solve MPC using acados
    # ──────────────────────────────────────────────────────────────────────────
    def solve_mpc_acados(self, x0: np.ndarray, ref_traj: np.ndarray, ref_terminal: np.ndarray):
        """
        x0:                 current state, shape (10,)
        ref_traj:           array of shape (N, 13), where each row = [x_ref (10), u_ref (3)]
                             (u_ref is typically [gz, 0,0,0] except we set the zero‐input offsets below)
        ref_terminal:       array of shape (10,) for the terminal state reference

        Returns u_opt (np.ndarray, shape (4,)).
        """
        # 1) set initial state
        self.acados_solver.set(0, 'x0', x0)

        # 2) set y_ref for each stage k = 0…N-1
        #    acados expects y_ref(k) of length ny = nx+nu = 14
        #    but our ref_traj rows are length 13 = [x_ref(10), zero_input_ref(3)].
        #    We want u_ref = [gz, 0, 0, 0] so that δu = u - [gz,0,0,0].
        #    Hence each full y_ref(k) = [ x_ref(10),  gz, 0, 0, 0 ]  (14 entries).
        for k in range(self.N):
            x_ref_k = ref_traj[k, 0:self.s_dim]  # first 10 entries
            # set u_ref_k = [gz, 0, 0, 0]:
            u_ref_k = np.array([ self.gz, 0.0, 0.0, 0.0 ])
            y_ref_k = np.concatenate([x_ref_k, u_ref_k])
            self.acados_solver.set(k, 'yref', y_ref_k)

        # 3) set terminal reference y_ref_e (length = nx = 10)
        self.acados_solver.set(self.N, 'yref', ref_terminal)

        # 4) solve the OCP
        status = self.acados_solver.solve()
        if status != 0:
            self.get_logger().warn(f"[acados] solver returned status {status}")

        # 5) get the optimal control at stage k=0
        u_opt = self.acados_solver.get(0, 'u')
        return u_opt

def main(args=None):
    rclpy.init(args=args)
    node = MPCControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

import os

import numpy as np

import genesis as gs

import socket
import json

HOST = "0.0.0.0"   # Listen on all network interfaces
PORT = 12345
class FrankaController:
    def __init__(self):
        ########################## init ##########################
        gs.init(backend=gs.metal)

        ########################## create a scene ##########################
        scene = gs.Scene(
            viewer_options=gs.options.ViewerOptions(
                camera_pos=(0, -3.5, 2.5),
                camera_lookat=(0.0, 0.0, 0.5),
                camera_fov=30,
                max_FPS=60,
            ),
            sim_options=gs.options.SimOptions(
                dt=0.01,
            ),
            show_viewer=True,
        )

        ########################## entities ##########################
        plane = scene.add_entity(
            gs.morphs.Plane(),
        )
        wall = scene.add_entity(
            gs.morphs.Box(
                size=(0.1, 2.0, 2.0),
                pos=(0.6, 0.0, 1.0),
            ),
        )
        franka = scene.add_entity(
            gs.morphs.MJCF(
                file="xml/franka_emika_panda/panda.xml",
                pos=(0.65, 0.0, 1.0),
                euler=(0.0, 90.0, 0.0),
            ),
        )
        ########################## build ##########################
        scene.build()

        joints_name = (
            "joint1",
            "joint2",
            "joint3",
            "joint4",
            "joint5",
            "joint6",
            "joint7",
            "finger_joint1",
            "finger_joint2",
        )
        motors_dof_idx = [franka.get_joint(name).dofs_idx_local[0] for name in joints_name]

        ############ Optional: set control gains ############
        # set positional gains
        franka.set_dofs_kp(
            kp=np.array([4500, 4500, 3500, 3500, 2000, 2000, 2000, 100, 100]),
            dofs_idx_local=motors_dof_idx,
        )
        # set velocity gains
        franka.set_dofs_kv(
            kv=np.array([450, 450, 350, 350, 200, 200, 200, 10, 10]),
            dofs_idx_local=motors_dof_idx,
        )
        # set force range for safety
        franka.set_dofs_force_range(
            lower=np.array([-87, -87, -87, -87, -12, -12, -12, -100, -100]),
            upper=np.array([87, 87, 87, 87, 12, 12, 12, 100, 100]),
            dofs_idx_local=motors_dof_idx,
        )
        self.franka = franka
        self.motors_dof_idx = motors_dof_idx
        self.scene = scene

    def move(self, message):   
        payload = json.loads(message)
        target_positions = np.array(payload["q"], dtype=float)
        target_positions = np.append(target_positions, [0.04, 0.04])
        self.franka.set_dofs_position(
            target_positions,
            dofs_idx_local=self.motors_dof_idx,
        )
        self.scene.step()

    def control_loop(self):   
        # horizon = 1250 if "PYTEST_VERSION" not in os.environ else 5
        horizon = 1250 if "PYTEST_VERSION" not in os.environ else 5
        for i in range(horizon):
            if i == 0:
                self.franka.control_dofs_position(
                    np.array([1, 1, 0, 0, 0, 0, 0, 0.04, 0.04]),
                    self.motors_dof_idx,
                )
            elif i == 500:
                self.franka.control_dofs_position(
                    np.array([-1, 0.8, 1, -2, 1, 0.5, -0.5, 0.04, 0.04]),
                    self.motors_dof_idx,
                )
            elif i == 1000:
                self.franka.control_dofs_position(
                    np.array([0, 0, 0, 0, 0, 0, 0, 0, 0]),
                    self.motors_dof_idx,
                )

            self.scene.step()

# Hard reset
# for i in range(150):
#     if i < 50:
#         franka.set_dofs_position(np.array([1, 1, 0, 0, 0, 0, 0, 0.04, 0.04]), motors_dof_idx)
#     elif i < 100:
#         franka.set_dofs_position(np.array([-1, 0.8, 1, -2, 1, 0.5, -0.5, 0.04, 0.04]), motors_dof_idx)
#     else:
#         franka.set_dofs_position(np.array([0, 0, 0, 0, 0, 0, 0, 0, 0]), motors_dof_idx)

#     scene.step()

# PD control
# horizon = 1250 if "PYTEST_VERSION" not in os.environ else 5

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind((HOST, PORT))
franka= FrankaController()
print(f"UDP server listening on {HOST}:{PORT}")

franka.control_loop()
# while True:
#     data, addr = sock.recvfrom(65535)  # Buffer size
    
#     try:
#         message = data.decode("utf-8")
#         franka.move(message)

#     except UnicodeDecodeError:
#         message = data  # Show raw bytes if not UTF-8

#     print(f"Received from {addr}: {message}")

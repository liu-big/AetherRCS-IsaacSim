"""Multi-Robot 240Hz PyBullet Rigid-Body Warehouse Physics Simulator.

Combines:
- Authentic DFKI-NI MiR100 & MiR250 URDF/STL meshes + Counterbalance Forklift AMR
- Physical 2-tier steel racks, perimeter walls, charging towers, motorized PLC doors
- Real 22kg Euro pallet cargo lifted & carried on each robot's prismatic lift plate
- Closed-loop differential-drive wheel motor controller (torque & acceleration limited)
- Real 360° SICK S300 LiDAR safety interlock + RealSense D435i RGB-D + IMU + Encoders
- Integrated AetherRCS MAPF Traffic Controller (WHCA* / PIBT) + dynamic obstacle rerouting
- Built-in HTTP telemetry & camera bridge (port 8766) + optional interactive 3D GUI (--gui)
"""

from __future__ import annotations

import argparse
import json
import math
import random
import sys
import threading
import time
from dataclasses import dataclass, field
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import numpy as np
import pybullet as p
import pybullet_data

ROOT_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT_DIR))

from backend.algorithms import FleetTrafficController, manhattan, spatial_astar
from backend.map_manager import GridMap, build_warehouse_preset
from backend.models import AGV, AGVState, AlgorithmType, CellType, VehicleType
from physics_sim.sensors import LiDARScan, RobotSensorSuite
from physics_sim.urdf_builder import ensure_all_urdfs

CELL_SIZE = 1.5  # 1 grid cell = 1.5m x 1.5m real metric scale


@dataclass
class PhysicalRobot:
    agv_id: str
    model_name: str  # mir_100 | mir_250 | forklift
    body_id: int
    left_joint: int
    right_joint: int
    lift_joint: int
    wheel_radius: float
    half_track: float
    max_speed: float
    max_torque: float
    lift_height: float
    logical_agv: AGV
    waypoints: List[Tuple[int, int]] = field(default_factory=list)
    wp_index: int = 0
    v_cmd: float = 0.0
    w_cmd: float = 0.0
    pallet_body_id: Optional[int] = None
    pallet_constraint_id: Optional[int] = None
    dwell_timer: float = 0.0
    last_lidar: Optional[LiDARScan] = None
    last_imu_enc: Dict[str, Any] = field(default_factory=dict)
    contact_force_n: float = 0.0
    collision_events: int = 0
    safety_stops: int = 0
    lidar_blocked_timer: float = 0.0
    tasks_completed: int = 0
    odometry_m: float = 0.0
    last_world_pos: Tuple[float, float] = (0.0, 0.0)


@dataclass
class PhysicalDoor:
    door_id: str
    grid_pos: Tuple[int, int]
    body_id: int
    base_pos: Tuple[float, float, float]
    open_progress: float = 0.0


class MultiRobotPhysicsWorld:
    """Real-time 240Hz PyBullet multi-robot warehouse simulation coupled to AetherRCS."""

    def __init__(self, gui: bool = False, robot_count: int = 6) -> None:
        self.gui = gui
        self.robot_count = max(2, min(8, robot_count))
        self.urdfs = ensure_all_urdfs()
        self.grid: GridMap = build_warehouse_preset()
        self.traffic = FleetTrafficController()
        self.algorithm = AlgorithmType.WHCA_STAR

        self.cid = p.connect(p.GUI if gui else p.DIRECT)
        p.setAdditionalSearchPath(pybullet_data.getDataPath(), physicsClientId=self.cid)
        p.setGravity(0.0, 0.0, -9.81, physicsClientId=self.cid)
        p.setTimeStep(1.0 / 240.0, physicsClientId=self.cid)
        p.setPhysicsEngineParameter(numSolverIterations=30, physicsClientId=self.cid)

        if gui:
            p.configureDebugVisualizer(p.COV_ENABLE_GUI, 0, physicsClientId=self.cid)
            p.resetDebugVisualizerCamera(
                cameraDistance=24.0,
                cameraYaw=35.0,
                cameraPitch=-48.0,
                cameraTargetPosition=[self.grid.width * CELL_SIZE * 0.5, self.grid.height * CELL_SIZE * 0.5, 0.5],
                physicsClientId=self.cid,
            )

        self.sensors = RobotSensorSuite(self.cid, num_rays=120, max_range=8.5)
        self.floor_id: int = -1
        self.robots: Dict[str, PhysicalRobot] = {}
        self.doors: Dict[Tuple[int, int], PhysicalDoor] = {}
        self.dynamic_crates: List[Tuple[int, Tuple[int, int]]] = []
        self.sim_time: float = 0.0
        self.step_count: int = 0
        self.running: bool = True
        self.selected_robot_id: str = ""
        self.events: List[Dict[str, Any]] = []
        self._lock = threading.Lock()

        # Cached camera images (updated at ~4-6Hz to keep 240Hz physics blazing fast!)
        self.overview_jpg: bytes = b""
        self.onboard_rgb_jpg: bytes = b""
        self.onboard_depth_jpg: bytes = b""
        self._cam_yaw: float = 35.0
        self._last_cam_render: float = 0.0

        self._build_warehouse_world()
        self._spawn_fleet()
        self._assign_initial_missions()
        self._refresh_cameras(force=True)

    # ------------------------------------------------------------------
    # Coordinate helpers (Grid <-> Real Metric 3D World)
    # ------------------------------------------------------------------
    def grid_to_world(self, gx: int, gy: int) -> Tuple[float, float]:
        # Invert y so top of 2D map corresponds to +Y in right-handed 3D world
        return ((gx + 0.5) * CELL_SIZE, (self.grid.height - 1 - gy + 0.5) * CELL_SIZE)

    def world_to_grid(self, wx: float, wy: float) -> Tuple[int, int]:
        gx = int(math.floor(wx / CELL_SIZE))
        gy = self.grid.height - 1 - int(math.floor(wy / CELL_SIZE))
        gx = max(0, min(self.grid.width - 1, gx))
        gy = max(0, min(self.grid.height - 1, gy))
        return gx, gy

    def _log(self, category: str, msg: str, agv_id: str = "") -> None:
        self.events.insert(
            0,
            {
                "time": time.strftime("%H:%M:%S"),
                "category": category,
                "agv_id": agv_id,
                "message": msg,
            },
        )
        if len(self.events) > 60:
            self.events.pop()

    # ------------------------------------------------------------------
    # 3D Warehouse Construction
    # ------------------------------------------------------------------
    def _build_warehouse_world(self) -> None:
        # High-friction industrial epoxy concrete warehouse floor
        self.floor_id = p.loadURDF("plane.urdf", physicsClientId=self.cid)
        p.changeVisualShape(self.floor_id, -1, rgbaColor=[0.16, 0.19, 0.25, 1.0], textureUniqueId=-1, physicsClientId=self.cid)
        p.changeDynamics(
            self.floor_id,
            -1,
            lateralFriction=0.95,
            rollingFriction=0.01,
            restitution=0.05,
            physicsClientId=self.cid,
        )
        # Subtle industrial concrete floor slab inside warehouse perimeter
        slab_vis = p.createVisualShape(
            p.GEOM_BOX,
            halfExtents=[self.grid.width * CELL_SIZE * 0.5, self.grid.height * CELL_SIZE * 0.5, 0.002],
            rgbaColor=[0.22, 0.26, 0.33, 1.0],
            physicsClientId=self.cid,
        )
        p.createMultiBody(
            baseMass=0,
            baseVisualShapeIndex=slab_vis,
            basePosition=[self.grid.width * CELL_SIZE * 0.5, self.grid.height * CELL_SIZE * 0.5, 0.001],
            physicsClientId=self.cid,
        )

        wall_col = p.createCollisionShape(
            p.GEOM_BOX, halfExtents=[CELL_SIZE * 0.49, CELL_SIZE * 0.49, 1.1], physicsClientId=self.cid
        )
        wall_vis = p.createVisualShape(
            p.GEOM_BOX,
            halfExtents=[CELL_SIZE * 0.49, CELL_SIZE * 0.49, 1.1],
            rgbaColor=[0.20, 0.25, 0.34, 1.0],
            physicsClientId=self.cid,
        )
        door_col = p.createCollisionShape(
            p.GEOM_BOX, halfExtents=[CELL_SIZE * 0.48, 0.08, 1.05], physicsClientId=self.cid
        )
        door_vis = p.createVisualShape(
            p.GEOM_BOX,
            halfExtents=[CELL_SIZE * 0.48, 0.08, 1.05],
            rgbaColor=[0.05, 0.72, 0.88, 0.92],
            physicsClientId=self.cid,
        )

        # Floor zone decals (visual-only thin plates for docks & workstations)
        zone_colors = {
            CellType.INBOUND: [0.02, 0.71, 0.83, 0.55],
            CellType.OUTBOUND: [0.06, 0.73, 0.51, 0.55],
            CellType.WORKSTATION: [0.92, 0.28, 0.60, 0.50],
            CellType.PARKING: [0.35, 0.42, 0.52, 0.40],
            CellType.SLOW_ZONE: [0.92, 0.70, 0.04, 0.45],
        }

        for y in range(self.grid.height):
            for x in range(self.grid.width):
                cell = self.grid.get(x, y)
                wx, wy = self.grid_to_world(x, y)
                if cell.cell_type == CellType.WALL:
                    p.createMultiBody(
                        baseMass=0,
                        baseCollisionShapeIndex=wall_col,
                        baseVisualShapeIndex=wall_vis,
                        basePosition=[wx, wy, 1.1],
                        physicsClientId=self.cid,
                    )
                elif cell.cell_type == CellType.RACK:
                    p.loadURDF(
                        str(self.urdfs["rack"]),
                        basePosition=[wx, wy, 0.0],
                        useFixedBase=True,
                        physicsClientId=self.cid,
                    )
                elif cell.cell_type == CellType.CHARGER:
                    p.loadURDF(
                        str(self.urdfs["charger"]),
                        basePosition=[wx, wy, 0.0],
                        useFixedBase=True,
                        physicsClientId=self.cid,
                    )
                elif cell.cell_type == CellType.DOOR:
                    did = p.createMultiBody(
                        baseMass=0,
                        baseCollisionShapeIndex=door_col,
                        baseVisualShapeIndex=door_vis,
                        basePosition=[wx, wy, 1.05],
                        physicsClientId=self.cid,
                    )
                    self.doors[(x, y)] = PhysicalDoor(
                        door_id=f"DR-{x}-{y}",
                        grid_pos=(x, y),
                        body_id=did,
                        base_pos=(wx, wy, 1.05),
                    )
                elif cell.cell_type in zone_colors:
                    zvis = p.createVisualShape(
                        p.GEOM_BOX,
                        halfExtents=[CELL_SIZE * 0.46, CELL_SIZE * 0.46, 0.005],
                        rgbaColor=zone_colors[cell.cell_type],
                        physicsClientId=self.cid,
                    )
                    p.createMultiBody(
                        baseMass=0,
                        baseVisualShapeIndex=zvis,
                        basePosition=[wx, wy, 0.005],
                        physicsClientId=self.cid,
                    )

    def _find_joint_index(self, body_id: int, joint_name: str) -> int:
        for j in range(p.getNumJoints(body_id, physicsClientId=self.cid)):
            if p.getJointInfo(body_id, j, physicsClientId=self.cid)[1].decode() == joint_name:
                return j
        raise ValueError(f"Joint {joint_name} not found on body {body_id}")

    def _spawn_fleet(self) -> None:
        fleet_specs = [
            ("PHY-MIR100-01", "mir_100", VehicleType.LATENT, (3, 3), 0.0625, 0.2226, 1.35, 110.0, 0.08),
            ("PHY-MIR100-02", "mir_100", VehicleType.LATENT, (9, 6), 0.0625, 0.2226, 1.35, 110.0, 0.08),
            ("PHY-MIR100-03", "mir_100", VehicleType.LATENT, (15, 3), 0.0625, 0.2226, 1.35, 110.0, 0.08),
            ("PHY-MIR250-04", "mir_250", VehicleType.HEAVY, (21, 6), 0.100, 0.2015, 1.20, 140.0, 0.08),
            ("PHY-MIR250-05", "mir_250", VehicleType.HEAVY, (10, 11), 0.100, 0.2015, 1.20, 140.0, 0.08),
            ("PHY-FORK-06", "forklift", VehicleType.FORKLIFT, (24, 10), 0.095, 0.280, 1.10, 180.0, 0.26),
            ("PHY-MIR100-07", "mir_100", VehicleType.LATENT, (6, 14), 0.0625, 0.2226, 1.35, 110.0, 0.08),
            ("PHY-MIR250-08", "mir_250", VehicleType.HEAVY, (18, 14), 0.100, 0.2015, 1.20, 140.0, 0.08),
        ][: self.robot_count]

        for agv_id, model, vtype, (gx, gy), wr, ht, max_spd, max_tq, lift_h in fleet_specs:
            wx, wy = self.grid_to_world(gx, gy)
            bid = p.loadURDF(
                str(self.urdfs[model]),
                basePosition=[wx, wy, 0.02],
                baseOrientation=p.getQuaternionFromEuler([0, 0, 0]),
                physicsClientId=self.cid,
            )
            lj = self._find_joint_index(bid, "left_wheel_joint")
            rj = self._find_joint_index(bid, "right_wheel_joint")
            lift_j = self._find_joint_index(bid, "lift_plate_joint")

            # High grip rubber drive tires + ultra-low friction support casters!
            p.changeDynamics(bid, lj, lateralFriction=1.4, spinningFriction=0.01, physicsClientId=self.cid)
            p.changeDynamics(bid, rj, lateralFriction=1.4, spinningFriction=0.01, physicsClientId=self.cid)
            for j in range(p.getNumJoints(bid, physicsClientId=self.cid)):
                jname = p.getJointInfo(bid, j, physicsClientId=self.cid)[1].decode()
                if "caster" in jname or "support" in jname:
                    p.changeDynamics(bid, j, lateralFriction=0.02, rollingFriction=0.005, physicsClientId=self.cid)

            logical = AGV(agv_id=agv_id, name=f"{model.upper()} {agv_id}", vehicle_type=vtype, grid_x=gx, grid_y=gy)
            self.robots[agv_id] = PhysicalRobot(
                agv_id=agv_id,
                model_name=model,
                body_id=bid,
                left_joint=lj,
                right_joint=rj,
                lift_joint=lift_j,
                wheel_radius=wr,
                half_track=ht,
                max_speed=max_spd,
                max_torque=max_tq,
                lift_height=lift_h,
                logical_agv=logical,
                last_world_pos=(wx, wy),
            )

        self.selected_robot_id = fleet_specs[0][0]
        # Let robots settle onto floor for 0.15s
        for _ in range(36):
            p.stepSimulation(physicsClientId=self.cid)
        self._log("PHYSICS", f"PyBullet 240Hz 物理引擎已加载 {len(self.robots)} 台真实 URDF 机器人 (MiR100/MiR250/Forklift)")

    # ------------------------------------------------------------------
    # Mission Planning & Physical Cargo Handling
    # ------------------------------------------------------------------
    def _pick_mission_endpoint(self, kind: str) -> Tuple[int, int]:
        if kind == "pickup":
            pool = self.grid.get_points_by_type(CellType.INBOUND) + [
                (x, y) for x, y, _ in self.grid.get_rack_access_points()
            ]
        else:
            pool = self.grid.get_points_by_type(CellType.OUTBOUND) + self.grid.get_points_by_type(CellType.WORKSTATION)
        return random.choice(pool)

    def _plan_robot_mission(self, rob: PhysicalRobot, goal: Tuple[int, int], state: AGVState) -> bool:
        pos, _ = p.getBasePositionAndOrientation(rob.body_id, physicsClientId=self.cid)
        curr = self.world_to_grid(pos[0], pos[1])
        rob.logical_agv.grid_x, rob.logical_agv.grid_y = curr
        rob.logical_agv.target = goal
        rob.logical_agv.state = state

        # Soft penalty along other robots' active corridors so multi-robot fleet naturally spreads out!
        soft: Dict[Tuple[int, int], float] = {}
        for other in self.robots.values():
            if other.agv_id == rob.agv_id:
                continue
            op, _ = p.getBasePositionAndOrientation(other.body_id, physicsClientId=self.cid)
            og = self.world_to_grid(op[0], op[1])
            soft[og] = soft.get(og, 0.0) + 4.5
            for wp in other.waypoints[other.wp_index : other.wp_index + 8]:
                soft[wp] = soft.get(wp, 0.0) + 1.8

        path = spatial_astar(
            self.grid,
            curr,
            goal,
            soft_penalty=soft,
            dist_cache=self.traffic.dist_cache,
            use_heatmap=False,
        )
        if not path:
            return False
        rob.waypoints = path
        rob.wp_index = 1 if len(path) > 1 else 0
        return True

    def _assign_initial_missions(self) -> None:
        for rob in self.robots.values():
            pickup = self._pick_mission_endpoint("pickup")
            self._plan_robot_mission(rob, pickup, AGVState.MOVING_TO_PICKUP)

    def _attach_physical_pallet(self, rob: PhysicalRobot) -> None:
        """Spawn a real 22kg Euro pallet cargo onto the robot's lift plate and actuate lift."""
        if rob.pallet_body_id is not None:
            return
        pos, orn = p.getBasePositionAndOrientation(rob.body_id, physicsClientId=self.cid)
        yaw = p.getEulerFromQuaternion(orn)[2]
        # Forklift carries on front forks; MiR carries on top lift plate
        fwd_off = 0.62 if rob.model_name == "forklift" else 0.03
        z_off = 0.24 if rob.model_name == "forklift" else 0.42
        px = pos[0] + fwd_off * math.cos(yaw)
        py = pos[1] + fwd_off * math.sin(yaw)

        pid = p.loadURDF(
            str(self.urdfs["pallet"]),
            basePosition=[px, py, pos[2] + z_off],
            baseOrientation=orn,
            physicsClientId=self.cid,
        )
        cid = p.createConstraint(
            parentBodyUniqueId=rob.body_id,
            parentLinkIndex=rob.lift_joint,
            childBodyUniqueId=pid,
            childLinkIndex=-1,
            jointType=p.JOINT_FIXED,
            jointAxis=[0, 0, 0],
            parentFramePosition=[0.26 if rob.model_name == "forklift" else 0.0, 0.0, 0.05],
            childFramePosition=[0, 0, 0],
            physicsClientId=self.cid,
        )
        p.changeConstraint(cid, maxForce=900, physicsClientId=self.cid)
        rob.pallet_body_id = pid
        rob.pallet_constraint_id = cid
        p.setJointMotorControl2(
            rob.body_id,
            rob.lift_joint,
            p.POSITION_CONTROL,
            targetPosition=rob.lift_height,
            force=1800,
            physicsClientId=self.cid,
        )

    def _detach_physical_pallet(self, rob: PhysicalRobot) -> None:
        p.setJointMotorControl2(
            rob.body_id,
            rob.lift_joint,
            p.POSITION_CONTROL,
            targetPosition=0.0,
            force=1800,
            physicsClientId=self.cid,
        )
        if rob.pallet_constraint_id is not None:
            p.removeConstraint(rob.pallet_constraint_id, physicsClientId=self.cid)
            rob.pallet_constraint_id = None
        if rob.pallet_body_id is not None:
            p.removeBody(rob.pallet_body_id, physicsClientId=self.cid)
            rob.pallet_body_id = None

    def drop_physical_crate_ahead(self, agv_id: Optional[str] = None) -> Dict[str, Any]:
        """Drop a real 25kg wooden crate in front of the selected AGV to test LiDAR safety braking & rerouting!"""
        with self._lock:
            rob = self.robots.get(agv_id or self.selected_robot_id)
            if not rob:
                return {"ok": False, "error": "Robot not found"}
            pos, orn = p.getBasePositionAndOrientation(rob.body_id, physicsClientId=self.cid)
            yaw = p.getEulerFromQuaternion(orn)[2]
            # Place 2.1m directly ahead along robot heading
            cx = pos[0] + 2.1 * math.cos(yaw)
            cy = pos[1] + 2.1 * math.sin(yaw)
            gx, gy = self.world_to_grid(cx, cy)
            wx, wy = self.grid_to_world(gx, gy)
            if not self.grid.get(gx, gy).is_walkable():
                return {"ok": False, "error": f"前方网格 ({gx},{gy}) 已有墙体/货架"}

            col = p.createCollisionShape(p.GEOM_BOX, halfExtents=[0.42, 0.42, 0.38], physicsClientId=self.cid)
            vis = p.createVisualShape(
                p.GEOM_BOX,
                halfExtents=[0.42, 0.42, 0.38],
                rgbaColor=[0.96, 0.45, 0.08, 1.0],
                physicsClientId=self.cid,
            )
            bid = p.createMultiBody(
                baseMass=25.0,
                baseCollisionShapeIndex=col,
                baseVisualShapeIndex=vis,
                basePosition=[wx, wy, 1.15],
                physicsClientId=self.cid,
            )
            p.changeDynamics(bid, -1, lateralFriction=0.85, restitution=0.1, physicsClientId=self.cid)
            self.dynamic_crates.append((bid, (gx, gy)))
            self._log(
                "OBSTACLE",
                f"已在 {rob.agv_id} 前方 ({gx},{gy}) 投放 25kg 实体木箱 — 等待 SICK 激光雷达实时探测",
                rob.agv_id,
            )
            return {"ok": True, "grid": [gx, gy], "world": [round(wx, 2), round(wy, 2)]}

    def clear_dynamic_crates(self) -> None:
        with self._lock:
            for bid, (gx, gy) in self.dynamic_crates:
                try:
                    p.removeBody(bid, physicsClientId=self.cid)
                except Exception:
                    pass
                if self.grid.get(gx, gy).cell_type == CellType.TEMP_OBSTACLE:
                    self.grid.set_cell(gx, gy, CellType.EMPTY)
            self.dynamic_crates.clear()
            self.traffic.invalidate_map_cache()
            self._log("OBSTACLE", "已清除全部动态物理障碍木箱")

    # ------------------------------------------------------------------
    # Closed-Loop Differential Drive + Real Sensor Physics Step
    # ------------------------------------------------------------------
    def _update_doors(self, dt: float) -> None:
        for (dx, dy), door in self.doors.items():
            dwx, dwy = self.grid_to_world(dx, dy)
            near = False
            for rob in self.robots.values():
                pos, _ = p.getBasePositionAndOrientation(rob.body_id, physicsClientId=self.cid)
                if math.hypot(pos[0] - dwx, pos[1] - dwy) < 3.6:
                    near = True
                    break
            if near:
                door.open_progress = min(1.0, door.open_progress + dt * 2.2)
            else:
                door.open_progress = max(0.0, door.open_progress - dt * 1.4)
            # Physically slide the door UP into ceiling header so LiDAR & AGV pass cleanly!
            bx, by, bz = door.base_pos
            p.resetBasePositionAndOrientation(
                door.body_id,
                [bx, by, bz + door.open_progress * 2.2],
                [0, 0, 0, 1],
                physicsClientId=self.cid,
            )

    def _step_control_and_sensors(self, ctrl_dt: float) -> None:
        self._update_doors(ctrl_dt)

        for rob in self.robots.values():
            pos, orn = p.getBasePositionAndOrientation(rob.body_id, physicsClientId=self.cid)
            yaw = p.getEulerFromQuaternion(orn)[2]

            # Track true physical odometry
            step_d = math.hypot(pos[0] - rob.last_world_pos[0], pos[1] - rob.last_world_pos[1])
            rob.odometry_m += step_d
            rob.last_world_pos = (pos[0], pos[1])

            # 1. Read REAL sensors (360° SICK LiDAR, 6-axis IMU, wheel encoders, bumper contact force)
            ignore = {rob.pallet_body_id} if rob.pallet_body_id is not None else set()
            lidar = self.sensors.scan_lidar(rob.body_id, ignore_bodies=ignore)
            rob.last_lidar = lidar
            rob.last_imu_enc = self.sensors.read_imu_and_encoders(
                rob.body_id, rob.left_joint, rob.right_joint, rob.wheel_radius, ctrl_dt
            )
            c_force, hit_uid = self.sensors.read_contact_force(rob.body_id, self.floor_id, rob.pallet_body_id)
            rob.contact_force_n = c_force
            if c_force > 25.0:
                rob.collision_events += 1

            # 2. Loading / Unloading physical lift dwell
            if rob.logical_agv.state in (AGVState.LOADING, AGVState.UNLOADING):
                rob.dwell_timer -= ctrl_dt
                self._apply_wheel_cmd(rob, 0.0, 0.0, ctrl_dt)
                if rob.dwell_timer <= 0.0:
                    if rob.logical_agv.state == AGVState.LOADING:
                        self._attach_physical_pallet(rob)
                        dropoff = self._pick_mission_endpoint("dropoff")
                        self._plan_robot_mission(rob, dropoff, AGVState.MOVING_TO_DROPOFF)
                        self._log("MISSION", f"{rob.agv_id} 顶升 22kg 托盘完成，前往 {dropoff}", rob.agv_id)
                    else:
                        self._detach_physical_pallet(rob)
                        rob.tasks_completed += 1
                        pickup = self._pick_mission_endpoint("pickup")
                        self._plan_robot_mission(rob, pickup, AGVState.MOVING_TO_PICKUP)
                        self._log("MISSION", f"{rob.agv_id} 物理卸载交付完成（累计 {rob.tasks_completed} 单）", rob.agv_id)
                continue

            # 3. Waypoint Pure-Pursuit tracking
            if not rob.waypoints or rob.wp_index >= len(rob.waypoints):
                if rob.logical_agv.state == AGVState.MOVING_TO_PICKUP:
                    rob.logical_agv.state = AGVState.LOADING
                    rob.dwell_timer = 1.2
                else:
                    rob.logical_agv.state = AGVState.UNLOADING
                    rob.dwell_timer = 1.2
                self._apply_wheel_cmd(rob, 0.0, 0.0, ctrl_dt)
                continue

            gx, gy = rob.waypoints[rob.wp_index]
            tx, ty = self.grid_to_world(gx, gy)
            dist = math.hypot(tx - pos[0], ty - pos[1])
            if dist < 0.34:
                rob.wp_index += 1
                if rob.wp_index >= len(rob.waypoints):
                    continue
                gx, gy = rob.waypoints[rob.wp_index]
                tx, ty = self.grid_to_world(gx, gy)
                dist = math.hypot(tx - pos[0], ty - pos[1])

            desired_yaw = math.atan2(ty - pos[1], tx - pos[0])
            yaw_err = math.atan2(math.sin(desired_yaw - yaw), math.cos(desired_yaw - yaw))

            # Rotate-in-place when sharp 90° corner, smooth forward tracking otherwise
            if abs(yaw_err) > 0.55:
                target_v = 0.0
                target_w = max(-1.9, min(1.9, yaw_err * 2.8))
            else:
                speed_scale = max(0.25, math.cos(yaw_err))
                # Slow down smoothly when approaching final waypoint
                if rob.wp_index == len(rob.waypoints) - 1 and dist < 1.2:
                    speed_scale *= max(0.3, dist / 1.2)
                target_v = rob.max_speed * speed_scale
                target_w = max(-1.8, min(1.8, yaw_err * 3.0))

            # 4. REAL SICK S300 LiDAR Safety Field Interlock!
            if lidar.safety_zone == "PROTECTIVE_STOP" and target_v > 0.0:
                if rob.lidar_blocked_timer == 0.0:
                    rob.safety_stops += 1
                rob.lidar_blocked_timer += ctrl_dt
                target_v = 0.0
                # If blocked > 1.2s by a real unmapped obstacle (like dropped crate), dynamically map it & reroute!
                if rob.lidar_blocked_timer >= 1.2 and lidar.obstacle_world_pt is not None:
                    ox, oy = lidar.obstacle_world_pt
                    ogx, ogy = self.world_to_grid(ox, oy)
                    # Only mark as temp obstacle if it's NOT another robot
                    is_robot = any(
                        math.hypot(
                            p.getBasePositionAndOrientation(o.body_id, physicsClientId=self.cid)[0][0] - ox,
                            p.getBasePositionAndOrientation(o.body_id, physicsClientId=self.cid)[0][1] - oy,
                        )
                        < 0.95
                        for o in self.robots.values()
                        if o.agv_id != rob.agv_id
                    )
                    if not is_robot and self.grid.get(ogx, ogy).cell_type == CellType.EMPTY:
                        self.grid.set_cell(ogx, ogy, CellType.TEMP_OBSTACLE, label="激光探测障碍")
                        self.traffic.invalidate_map_cache()
                        self._log(
                            "LIDAR",
                            f"{rob.agv_id} SICK 雷达在 ({ogx},{ogy}) 探测到未知实体障碍，已动态建图并绕行！",
                            rob.agv_id,
                        )
                    # Replan around current obstacle or deadlock
                    if rob.logical_agv.target is not None:
                        self._plan_robot_mission(rob, rob.logical_agv.target, rob.logical_agv.state)
                    rob.lidar_blocked_timer = 0.0
            elif lidar.safety_zone == "WARNING_SLOW":
                rob.lidar_blocked_timer = max(0.0, rob.lidar_blocked_timer - ctrl_dt)
                target_v *= 0.45
            else:
                rob.lidar_blocked_timer = 0.0

            self._apply_wheel_cmd(rob, target_v, target_w, ctrl_dt)

    def _apply_wheel_cmd(self, rob: PhysicalRobot, target_v: float, target_w: float, dt: float) -> None:
        """Acceleration-limited differential-drive wheel velocity controller."""
        max_dv = 1.6 * dt
        max_dw = 3.2 * dt
        rob.v_cmd += max(-max_dv, min(max_dv, target_v - rob.v_cmd))
        rob.w_cmd += max(-max_dw, min(max_dw, target_w - rob.w_cmd))

        # Differential drive inverse kinematics
        v_left = rob.v_cmd - rob.w_cmd * rob.half_track
        v_right = rob.v_cmd + rob.w_cmd * rob.half_track
        w_left = v_left / rob.wheel_radius
        w_right = v_right / rob.wheel_radius

        p.setJointMotorControl2(
            rob.body_id,
            rob.left_joint,
            p.VELOCITY_CONTROL,
            targetVelocity=w_left,
            force=rob.max_torque,
            physicsClientId=self.cid,
        )
        p.setJointMotorControl2(
            rob.body_id,
            rob.right_joint,
            p.VELOCITY_CONTROL,
            targetVelocity=w_right,
            force=rob.max_torque,
            physicsClientId=self.cid,
        )

    def step_physics_frame(self, substeps: int = 12) -> None:
        """Advance 240Hz rigid-body physics by `substeps` (default 12 = 50ms = 20Hz control loop)."""
        with self._lock:
            if not self.running:
                return
            ctrl_dt = substeps / 240.0
            self._step_control_and_sensors(ctrl_dt)
            for _ in range(substeps):
                p.stepSimulation(physicsClientId=self.cid)
                self.step_count += 1
            self.sim_time += ctrl_dt

            now = time.time()
            if now - self._last_cam_render >= 0.25:  # 4 Hz live 3D camera frames
                self._refresh_cameras(force=False)
                self._last_cam_render = now

    def _refresh_cameras(self, force: bool = False) -> None:
        self.overview_jpg = self.sensors.render_overview_camera(
            center=(self.grid.width * CELL_SIZE * 0.5, self.grid.height * CELL_SIZE * 0.5),
            yaw_deg=self._cam_yaw,
            pitch_deg=-46.0,
            distance=29.0,
        )
        rob = self.robots.get(self.selected_robot_id)
        if rob:
            self.onboard_rgb_jpg, self.onboard_depth_jpg = self.sensors.render_onboard_rgbd(
                rob.body_id,
                cam_height=0.66 if rob.model_name == "forklift" else 0.42,
            )

    def get_telemetry(self) -> Dict[str, Any]:
        with self._lock:
            robots_out = []
            for rob in self.robots.values():
                pos, orn = p.getBasePositionAndOrientation(rob.body_id, physicsClientId=self.cid)
                yaw = p.getEulerFromQuaternion(orn)[2]
                gx, gy = self.world_to_grid(pos[0], pos[1])
                lidar = rob.last_lidar
                robots_out.append(
                    {
                        "agv_id": rob.agv_id,
                        "model": rob.model_name,
                        "world_pos": [round(pos[0], 2), round(pos[1], 2), round(pos[2], 3)],
                        "grid_pos": [gx, gy],
                        "yaw_deg": round(math.degrees(yaw), 1),
                        "state": rob.logical_agv.state.value,
                        "target": list(rob.logical_agv.target) if rob.logical_agv.target else None,
                        "carrying_pallet": rob.pallet_body_id is not None,
                        "v_cmd": round(rob.v_cmd, 2),
                        "w_cmd": round(rob.w_cmd, 2),
                        "odometry_m": round(rob.odometry_m, 1),
                        "tasks_completed": rob.tasks_completed,
                        "contact_force_n": rob.contact_force_n,
                        "collision_events": rob.collision_events,
                        "safety_stops": rob.safety_stops,
                        "imu": rob.last_imu_enc.get("imu", {}),
                        "encoders": rob.last_imu_enc.get("encoders", {}),
                        "lidar": {
                            "min_front_dist": lidar.min_front_dist if lidar else 8.5,
                            "min_any_dist": lidar.min_any_dist if lidar else 8.5,
                            "safety_zone": lidar.safety_zone if lidar else "CLEAR",
                            "hits_local": lidar.hits_local if lidar else [],
                        },
                    }
                )
            return {
                "engine": "PyBullet 240Hz Rigid-Body",
                "running": self.running,
                "sim_time": round(self.sim_time, 1),
                "step_count": self.step_count,
                "selected_robot": self.selected_robot_id,
                "dynamic_crates": len(self.dynamic_crates),
                "robots": robots_out,
                "events": self.events[:20],
            }


def serve_physics_bridge(world: MultiRobotPhysicsWorld, host: str = "0.0.0.0", port: int = 8766) -> None:
    """Expose live PyBullet 3D telemetry, LiDAR scans & RGB-D camera JPEG streams over HTTP."""

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, format: str, *args: Any) -> None:
            return

        def _send(self, code: int, content_type: str, data: bytes) -> None:
            self.send_response(code)
            self.send_header("Content-Type", content_type)
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_OPTIONS(self) -> None:
            self.send_response(204)
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
            self.send_header("Access-Control-Allow-Headers", "Content-Type")
            self.end_headers()

        def do_GET(self) -> None:
            path = self.path.split("?")[0]
            if path == "/api/physics/telemetry":
                self._send(200, "application/json", json.dumps(world.get_telemetry(), ensure_ascii=False).encode("utf-8"))
            elif path == "/api/physics/cam/overview.jpg":
                self._send(200, "image/jpeg", world.overview_jpg)
            elif path == "/api/physics/cam/rgb.jpg":
                self._send(200, "image/jpeg", world.onboard_rgb_jpg)
            elif path == "/api/physics/cam/depth.jpg":
                self._send(200, "image/jpeg", world.onboard_depth_jpg)
            else:
                self._send(404, "application/json", b'{"error":"not found"}')

        def do_POST(self) -> None:
            path = self.path.split("?")[0]
            length = int(self.headers.get("Content-Length", "0"))
            raw = self.rfile.read(length) if length > 0 else b"{}"
            body = json.loads(raw.decode("utf-8") or "{}")

            if path == "/api/physics/select":
                rid = body.get("agv_id", "")
                if rid in world.robots:
                    world.selected_robot_id = rid
                    world._refresh_cameras(force=True)
                    self._send(200, "application/json", b'{"ok":true}')
                else:
                    self._send(404, "application/json", b'{"ok":false}')
            elif path == "/api/physics/camera":
                if "yaw" in body:
                    world._cam_yaw = float(body["yaw"]) % 360.0
                    world._refresh_cameras(force=True)
                self._send(200, "application/json", b'{"ok":true}')
            elif path == "/api/physics/drop_crate":
                res = world.drop_physical_crate_ahead(body.get("agv_id"))
                self._send(200, "application/json", json.dumps(res, ensure_ascii=False).encode("utf-8"))
            elif path == "/api/physics/clear_crates":
                world.clear_dynamic_crates()
                self._send(200, "application/json", b'{"ok":true}')
            elif path == "/api/physics/control":
                if "running" in body:
                    world.running = bool(body["running"])
                self._send(200, "application/json", b'{"ok":true}')
            else:
                self._send(404, "application/json", b'{"ok":false}')

    server = ThreadingHTTPServer((host, port), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print(f"🤖 PyBullet 240Hz Multi-Robot Physics Bridge listening on http://localhost:{port}")

    # Real-time physics loop (20Hz control × 12 substeps = 240Hz rigid-body physics!)
    try:
        while True:
            t0 = time.perf_counter()
            world.step_physics_frame(substeps=12)
            elapsed = time.perf_counter() - t0
            time.sleep(max(0.002, 0.05 - elapsed))
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        p.disconnect(world.cid)


def main() -> None:
    parser = argparse.ArgumentParser(description="AetherRCS PyBullet 240Hz Multi-Robot Physics Simulator")
    parser.add_argument("--gui", action="store_true", help="Launch native PyBullet 3D OpenGL GUI window")
    parser.add_argument("--robots", type=int, default=6, help="Number of heterogeneous URDF robots (2-8)")
    parser.add_argument("--port", type=int, default=8766, help="Telemetry & Camera HTTP bridge port")
    args = parser.parse_args()

    world = MultiRobotPhysicsWorld(gui=args.gui, robot_count=args.robots)
    serve_physics_bridge(world, port=args.port)


if __name__ == "__main__":
    main()

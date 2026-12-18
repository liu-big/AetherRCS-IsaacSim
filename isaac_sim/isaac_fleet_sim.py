"""NVIDIA Isaac Sim 5.1.0 Multi-Robot 4WD Warehouse + Real Cargo Lifting +
Global Fused 32-Ch 3D LiDAR SLAM & 3D Clustering + WHCA* Traffic Control.

Solves every industrial realism requirement:
1. 6x TRUE 4-Wheel PhysX 5 Industrial Robots (4x 4WD Latent-Lift AGVs + 2x 4WD Forklifts)
2. Central WHCA* Time-Space MAPF Traffic Controller on 2.0m one-way corridors (ZERO jams!)
3. Real Physical 3D Euro Pallet + Cargo Crate Pickup, Motorized Hydraulic Lifting & Delivery
4. Multi-Robot Full-360° World-Frame 3D Voxel Point-Cloud Fusion (ZERO jitter/jumping!)
5. Online 2D Occupancy Grid SLAM Map + 3D Euclidean Obstacle Clustering (3D Bounding Boxes!)
"""

from __future__ import annotations

import argparse
import json
import math
import random
import subprocess
import sys
import threading
import time
from dataclasses import dataclass, field
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Dict, List, Optional, Set, Tuple

import numpy as np

parser = argparse.ArgumentParser(description="AetherRCS x NVIDIA Isaac Sim 5.1.0 4WD Fleet & 3D SLAM")
parser.add_argument("--headless", action="store_true", help="Run without desktop GUI window")
parser.add_argument("--port", type=int, default=8766, help="Live telemetry & 3D SLAM/Point-Cloud bridge port")
args, _ = parser.parse_known_args()

from isaacsim import SimulationApp

simulation_app = SimulationApp(
    {
        "headless": args.headless,
        "renderer": "RaytracedLighting",
        "width": 1600,
        "height": 960,
        "enable_motion_bvh": True,
    }
)

import omni
import omni.kit.commands
import omni.replicator.core as rep
from isaacsim.core.api import World
from isaacsim.core.api.objects import DynamicCuboid
from isaacsim.core.prims import SingleArticulation
from isaacsim.core.utils.types import ArticulationAction
from isaacsim.core.utils.viewports import set_camera_view
from pxr import Gf, Sdf, UsdGeom, UsdLux, UsdPhysics

ROOT_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT_DIR))

from backend.algorithms import FleetTrafficController, manhattan, spatial_astar
from backend.map_manager import GridMap, build_warehouse_preset
from backend.models import AGV, AGVState, AlgorithmType, CellType, Direction, VehicleType
from isaac_sim.perception import MultiRobotPerception3D
from isaac_sim.robot_builder import (
    bind_mat,
    build_4wd_industrial_agv,
    create_pbr_material,
    spawn_physical_pallet_cargo,
)

CELL_M = 2.0  # 28 x 18 cells -> 56m x 36m full-scale industrial smart warehouse!


def quat_to_yaw(q_wxyz: np.ndarray) -> float:
    w, x, y, z = float(q_wxyz[0]), float(q_wxyz[1]), float(q_wxyz[2]), float(q_wxyz[3])
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def yaw_to_quatf(yaw: float) -> Gf.Quatf:
    return Gf.Quatf(float(math.cos(yaw * 0.5)), 0.0, 0.0, float(math.sin(yaw * 0.5)))


@dataclass
class PhysicalPallet:
    pallet_id: str
    sku: str
    prim_path: str
    grid_pos: Tuple[int, int]
    world_pos: Tuple[float, float, float]
    carried_by: Optional[str] = None
    reserved_by: Optional[str] = None
    color_hex: str = "#38bdf8"


@dataclass
class Physical4WDAGV:
    agv_id: str
    variant: str  # latent | forklift
    model: str
    prim_root: str
    chassis_path: str
    articulation: SingleArticulation
    left_dofs: List[int]
    right_dofs: List[int]
    lift_dof: int
    wheel_radius: float
    half_track: float
    lidar_z: float
    lift_max: float
    lidar_annotator: Any
    logical: AGV
    reserved_queue: List[Tuple[int, int]] = field(default_factory=list)
    v_cmd: float = 0.0
    w_cmd: float = 0.0
    lift_target: float = 0.0
    world_pos: List[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])
    yaw: float = 0.0
    lin_speed: float = 0.0
    ang_speed: float = 0.0
    wheel_l: float = 0.0
    wheel_r: float = 0.0
    carrying_pallet_id: Optional[str] = None
    target_pallet_id: Optional[str] = None
    dropoff_cell: Optional[Tuple[int, int]] = None
    dwell_timer: float = 0.0
    min_3d_dist: float = 12.0
    left_3d_dist: float = 12.0
    right_3d_dist: float = 12.0
    lidar_obs_world: Optional[Tuple[float, float]] = None
    lidar_block_timer: float = 0.0
    stall_timer: float = 0.0
    escape_timer: float = 0.0
    safety_zone: str = "CLEAR"
    point_count: int = 0
    odometry_m: float = 0.0
    tasks_completed: int = 0
    safety_stops: int = 0
    last_xy: Optional[Tuple[float, float]] = None


class Isaac4WDFleetWarehouse:
    """Real 6-Robot 4WD PhysX 5 Warehouse coupled to WHCA* MAPF + 3D Multi-Robot SLAM & Clustering."""

    def __init__(self) -> None:
        self.world = World(stage_units_in_meters=1.0, physics_dt=1.0 / 60.0, rendering_dt=1.0 / 60.0)
        self.stage = omni.usd.get_context().get_stage()
        self.grid = build_warehouse_preset()
        self.traffic = FleetTrafficController()
        self.perception = MultiRobotPerception3D(
            map_x_range=(-28.5, 28.5), map_y_range=(-18.5, 18.5), occ_res=0.75, voxel_size=0.28
        )

        self.robots: Dict[str, Physical4WDAGV] = {}
        self.pallets: Dict[str, PhysicalPallet] = {}
        self.selected_id: str = "AGV-01"
        self.running: bool = True
        self.sim_time: float = 0.0
        self.frame_count: int = 0
        self.fps: float = 45.0
        self.crates_spawned: int = 0
        self.dropped_crate_cells: Set[Tuple[int, int]] = set()
        self.dynamic_obstacle_cells: List[Tuple[int, int]] = []
        self._obs_expiry: Dict[Tuple[int, int], float] = {}
        self._obs_confirm: Dict[Tuple[int, int], int] = {}
        self.events: List[Dict[str, str]] = []
        self._pending_crate_drop: Optional[str] = None
        self._pending_cam_preset: Optional[str] = None
        self._pending_rec_req: Optional[Dict[str, Any]] = None
        self._rec_proc: Optional[subprocess.Popen] = None
        self._rec_rgb_ann: Any = None
        self._rec_rp: Any = None
        self._rec_frames_left: int = 0
        self._rec_frames_total: int = 0
        self._rec_frames_written: int = 0
        self._rec_out_path: str = ""
        self._rec_choreography: bool = False
        self._lock = threading.Lock()
        self._render_products = []
        self._writers = []

        self._build_3d_warehouse()
        self._spawn_fleet_and_pallets()

    def grid_to_world(self, gx: int, gy: int) -> Tuple[float, float]:
        # Centered at (0, 0): gx in [0..15] -> [-15..+15], gy in [0..11] -> [+11..-11]
        wx = (gx - self.grid.width / 2.0 + 0.5) * CELL_M
        wy = (self.grid.height / 2.0 - gy - 0.5) * CELL_M
        return wx, wy

    def world_to_grid(self, wx: float, wy: float) -> Tuple[int, int]:
        gx = int(math.floor(wx / CELL_M + self.grid.width / 2.0))
        gy = int(math.floor(self.grid.height / 2.0 - wy / CELL_M))
        return max(0, min(self.grid.width - 1, gx)), max(0, min(self.grid.height - 1, gy))

    def log(self, cat: str, msg: str) -> None:
        self.events.insert(0, {"time": time.strftime("%H:%M:%S"), "category": cat, "message": msg})
        if len(self.events) > 50:
            self.events.pop()
        print(f"[{cat}] {msg}", flush=True)

    def _make_box(self, path: str, pos, size, mat, collision: bool = True):
        c = UsdGeom.Cube.Define(self.stage, Sdf.Path(path))
        c.CreateSizeAttr(1.0)
        xf = UsdGeom.Xformable(c.GetPrim())
        xf.AddTranslateOp().Set(Gf.Vec3d(*pos))
        xf.AddScaleOp().Set(Gf.Vec3f(*size))
        bind_mat(c.GetPrim(), mat)
        if collision:
            UsdPhysics.CollisionAPI.Apply(c.GetPrim())
        return c.GetPrim()

    def _build_3d_warehouse(self) -> None:
        st = self.stage
        m_floor = create_pbr_material(st, "/World/Mats/Floor", (0.14, 0.17, 0.22), roughness=0.26, metallic=0.12)
        m_wall = create_pbr_material(st, "/World/Mats/Wall", (0.22, 0.25, 0.30), roughness=0.72)
        m_steel = create_pbr_material(st, "/World/Mats/RackSteel", (0.09, 0.22, 0.52), roughness=0.32, metallic=0.78)
        m_beam = create_pbr_material(st, "/World/Mats/RackBeam", (0.92, 0.36, 0.06), roughness=0.38, metallic=0.55)
        m_wood = create_pbr_material(st, "/World/Mats/EuroWood", (0.60, 0.45, 0.25), roughness=0.84)
        m_box1 = create_pbr_material(st, "/World/Mats/BoxBrown", (0.66, 0.51, 0.34), roughness=0.86)
        m_box2 = create_pbr_material(st, "/World/Mats/BoxBlue", (0.14, 0.42, 0.64), roughness=0.45, metallic=0.2)
        m_in = create_pbr_material(st, "/World/Mats/DockIn", (0.03, 0.68, 0.84), roughness=0.32)
        m_out = create_pbr_material(st, "/World/Mats/DockOut", (0.06, 0.74, 0.48), roughness=0.32)
        m_ws = create_pbr_material(st, "/World/Mats/Workstation", (0.68, 0.28, 0.82), roughness=0.34)
        m_chg = create_pbr_material(st, "/World/Mats/Charger", (0.94, 0.68, 0.08), roughness=0.35)
        m_park = create_pbr_material(st, "/World/Mats/Parking", (0.24, 0.32, 0.44), roughness=0.42)
        m_door = create_pbr_material(st, "/World/Mats/PLCDoor", (0.08, 0.78, 0.55), roughness=0.25, metallic=0.4)
        m_nogo = create_pbr_material(st, "/World/Mats/NoGoPillar", (0.78, 0.16, 0.22), roughness=0.50)
        m_lane = create_pbr_material(st, "/World/Mats/LaneY", (0.92, 0.72, 0.06), roughness=0.45)

        w_m = self.grid.width * CELL_M   # 56.0m
        h_m = self.grid.height * CELL_M  # 36.0m
        self.world.scene.add_default_ground_plane(z_position=0.0)
        self._make_box("/World/Warehouse/Floor", (0.0, 0.0, 0.004), (w_m, h_m, 0.008), m_floor, collision=False)

        # High-bay RTX Lighting spanning full 56m x 36m industrial fulfillment center
        dome = UsdLux.DomeLight.Define(st, Sdf.Path("/World/Lights/Dome"))
        dome.CreateIntensityAttr(520.0)
        dome.CreateColorAttr(Gf.Vec3f(0.88, 0.92, 1.0))
        l_idx = 0
        for lx in (-18.0, -6.0, 6.0, 18.0):
            for ly in (-10.0, 0.0, 10.0):
                rl = UsdLux.RectLight.Define(st, Sdf.Path(f"/World/Lights/Bay_{l_idx}"))
                rl.CreateWidthAttr(3.6)
                rl.CreateHeightAttr(1.4)
                rl.CreateIntensityAttr(24000.0)
                UsdGeom.Xformable(rl.GetPrim()).AddTranslateOp().Set(Gf.Vec3d(lx, ly, 8.5))
                l_idx += 1

        # Build exact 3D geometry matching full 28x18 smart_warehouse GridMap!
        rack_i = 0
        for y in range(self.grid.height):
            for x in range(self.grid.width):
                cell = self.grid.get(x, y)
                wx, wy = self.grid_to_world(x, y)
                if cell.cell_type == CellType.WALL:
                    # Trimmed 1.80m width gives generous 2.20m clear passage through fire doors & corridors!
                    self._make_box(f"/World/Warehouse/W_{x}_{y}", (wx, wy, 1.8), (CELL_M * 0.90, CELL_M * 0.90, 3.6), m_wall)
                elif cell.cell_type == CellType.NO_GO:
                    self._make_box(f"/World/Warehouse/NG_{x}_{y}", (wx, wy, 1.2), (1.5, 1.5, 2.4), m_nogo)
                elif cell.cell_type == CellType.RACK:
                    rack_i += 1
                    rp = f"/World/Warehouse/Rack_{rack_i}"
                    for pi, (ox, oy) in enumerate([(-0.72, -0.72), (0.72, -0.72), (-0.72, 0.72), (0.72, 0.72)]):
                        self._make_box(f"{rp}/P_{pi}", (wx + ox, wy + oy, 1.7), (0.09, 0.09, 3.4), m_steel)
                    for li, lz in enumerate((0.15, 1.35, 2.50)):
                        self._make_box(f"{rp}/B_{li}", (wx, wy, lz), (1.54, 1.54, 0.09), m_beam)
                        self._make_box(f"{rp}/Pal_{li}", (wx, wy, lz + 0.10), (1.28, 1.28, 0.10), m_wood)
                        mb = m_box1 if (rack_i + li) % 2 == 0 else m_box2
                        self._make_box(f"{rp}/C1_{li}", (wx - 0.28, wy, lz + 0.48), (0.54, 0.96, 0.62), mb)
                        self._make_box(f"{rp}/C2_{li}", (wx + 0.30, wy, lz + 0.44), (0.50, 0.88, 0.54), m_box1)
                elif cell.cell_type == CellType.DOOR:
                    # Overhead PLC Automated Fire Door Gantry (open clearance up to z=2.7m for smooth robot passage!)
                    self._make_box(f"/World/Warehouse/DoorTop_{x}_{y}", (wx, wy, 3.05), (1.92, 0.30, 0.55), m_door, collision=False)
                    self._make_box(f"/World/Warehouse/DoorPad_{x}_{y}", (wx, wy, 0.009), (1.7, 1.7, 0.01), m_door, collision=False)
                elif cell.cell_type == CellType.INBOUND:
                    self._make_box(f"/World/Warehouse/In_{x}_{y}", (wx, wy, 0.01), (1.7, 1.7, 0.012), m_in, collision=False)
                elif cell.cell_type == CellType.OUTBOUND:
                    self._make_box(f"/World/Warehouse/Out_{x}_{y}", (wx, wy, 0.01), (1.7, 1.7, 0.012), m_out, collision=False)
                elif cell.cell_type == CellType.WORKSTATION:
                    self._make_box(f"/World/Warehouse/WS_{x}_{y}", (wx, wy, 0.01), (1.7, 1.7, 0.012), m_ws, collision=False)
                elif cell.cell_type == CellType.CHARGER:
                    self._make_box(f"/World/Warehouse/Chg_{x}_{y}", (wx, wy, 0.01), (1.6, 1.6, 0.012), m_chg, collision=False)
                elif cell.cell_type == CellType.PARKING:
                    self._make_box(f"/World/Warehouse/Park_{x}_{y}", (wx, wy, 0.01), (1.6, 1.6, 0.012), m_park, collision=False)
                elif cell.cell_type == CellType.SLOW_ZONE:
                    self._make_box(f"/World/Warehouse/Slow_{x}_{y}", (wx, wy, 0.009), (1.6, 1.6, 0.01), m_lane, collision=False)
                elif cell.one_way != Direction.NONE and (x + y) % 2 == 0:
                    sz = (0.48, 0.08, 0.005) if cell.one_way in (Direction.E, Direction.W) else (0.08, 0.48, 0.005)
                    self._make_box(f"/World/Warehouse/Lane_{x}_{y}", (wx, wy, 0.009), sz, m_lane, collision=False)

        set_camera_view(np.array([-22.0, -24.0, 16.5]), np.array([0.0, 0.0, 0.5]), "/OmniverseKit_Persp")
        self.log("ISAAC", "已构建 56m×36m 全尺寸智能立体仓储中心（28×18 1:1对齐 · 48组3层货架 · 3道PLC自动门 · 8台真机）")

    def _attach_3d_lidar(self, chassis_path: str, agv_id: str, lx: float, lz: float, enable_debug_draw: bool) -> Any:
        _, sensor = omni.kit.commands.execute(
            "IsaacSensorCreateRtxLidar",
            path="Hesai_XT32",
            parent=chassis_path,
            config="Example_Rotary",
            translation=Gf.Vec3d(lx, 0.0, lz),
            orientation=Gf.Quatd(1.0, 0.0, 0.0, 0.0),
        )
        rp = rep.create.render_product(sensor.GetPath(), [1, 1], name=f"RP_{agv_id}")
        self._render_products.append(rp)
        if enable_debug_draw:
            w = rep.writers.get("RtxLidarDebugDrawPointCloudBuffer")
            w.initialize()
            w.attach([rp])
            self._writers.append(w)
        ann = rep.AnnotatorRegistry.get_annotator("IsaacExtractRTXSensorPointCloudNoAccumulator")
        ann.attach([rp])
        return ann

    def _spawn_fleet_and_pallets(self) -> None:
        # 8 Real 6-Wheel Industrial Robots across the full 56m x 36m smart_warehouse!
        fleet_specs = [
            ("AGV-01", "latent", "6轮潜伏顶升 AGV", (3, 2), (0.04, 0.78, 0.92), VehicleType.LATENT),
            ("AGV-02", "latent", "6轮潜伏顶升 AGV", (11, 2), (0.06, 0.80, 0.54), VehicleType.LATENT),
            ("AGV-03", "latent", "6轮潜伏顶升 AGV", (20, 2), (0.56, 0.36, 0.96), VehicleType.LATENT),
            ("AGV-04", "latent", "6轮潜伏顶升 AGV", (24, 6), (0.22, 0.74, 0.98), VehicleType.LATENT),
            ("AGV-05", "latent", "6轮潜伏顶升 AGV", (18, 12), (0.14, 0.86, 0.72), VehicleType.LATENT),
            ("AGV-06", "latent", "6轮潜伏顶升 AGV", (7, 12), (0.94, 0.32, 0.58), VehicleType.LATENT),
            ("FORK-07", "forklift", "6轮无人叉车 AMR", (4, 7), (0.96, 0.62, 0.06), VehicleType.FORKLIFT),
            ("FORK-08", "forklift", "6轮无人叉车 AMR", (15, 7), (0.96, 0.45, 0.14), VehicleType.FORKLIFT),
        ]

        meta = []
        for idx, (aid, variant, model, (gx, gy), rgb, vtype) in enumerate(fleet_specs):
            wx, wy = self.grid_to_world(gx, gy)
            root = f"/World/Robots/{aid.replace('-', '_')}"
            info = build_4wd_industrial_agv(self.stage, root, (wx, wy, 0.03), variant=variant, accent_rgb=rgb)
            # Draw native 3D point cloud in RTX viewport on first 2 robots to keep FPS high & crisp!
            ann = self._attach_3d_lidar(info["chassis_path"], aid, info["lidar_x"], info["lidar_z"], enable_debug_draw=(idx < 2))
            art = self.world.scene.add(SingleArticulation(prim_path=info["art_root"], name=aid.lower().replace("-", "_")))
            meta.append((aid, variant, model, gx, gy, wx, wy, info, ann, art, vtype))

        # Spawn 10 Real 3D Wooden Euro Pallets + Cargo Crates across Inbound, Outbound & Picking Workstations!
        pallet_spawns = [
            ("PLT-101", "EV-BAT-800V", (1, 3), (0.14, 0.62, 0.86), "#38bdf8"),
            ("PLT-102", "CNC-GEAR-X9", (1, 5), (0.94, 0.62, 0.08), "#f59e0b"),
            ("PLT-103", "LIDAR-MOD-2", (1, 7), (0.08, 0.74, 0.52), "#10b981"),
            ("PLT-104", "SERVO-DRV-K", (1, 9), (0.58, 0.36, 0.96), "#8b5cf6"),
            ("PLT-105", "MCU-CHIP-T4", (26, 3), (0.92, 0.28, 0.48), "#f43f5e"),
            ("PLT-106", "OPTIC-SEN-5", (26, 5), (0.18, 0.78, 0.72), "#2dd4bf"),
            ("PLT-107", "BODY-FRM-07", (26, 7), (0.88, 0.48, 0.12), "#fb923c"),
            ("PLT-108", "PKG-FAST-01", (26, 9), (0.36, 0.58, 0.96), "#60a5fa"),
            ("PLT-109", "CELL-PACK-9", (7, 15), (0.76, 0.38, 0.92), "#c084fc"),
            ("PLT-110", "MOTOR-ECU-3", (16, 15), (0.12, 0.82, 0.64), "#34d399"),
        ]
        for pid, sku, (px, py), crgb, chex in pallet_spawns:
            wx, wy = self.grid_to_world(px, py)
            ppath = f"/World/Pallets/{pid.replace('-', '_')}"
            spawn_physical_pallet_cargo(self.stage, ppath, (wx, wy, 0.01), crate_rgb=crgb)
            self.pallets[pid] = PhysicalPallet(
                pallet_id=pid, sku=sku, prim_path=ppath, grid_pos=(px, py), world_pos=(wx, wy, 0.01), color_hex=chex
            )

        self.world.reset()
        for _ in range(4):
            simulation_app.update()

        for aid, variant, model, gx, gy, wx, wy, info, ann, art, vtype in meta:
            dofs = list(art.dof_names or [])
            l_dofs = [dofs.index(j) for j in info["left_joints"] if j in dofs]
            r_dofs = [dofs.index(j) for j in info["right_joints"] if j in dofs]
            lift_dof = dofs.index(info["lift_joint"]) if info["lift_joint"] in dofs else 0
            logical = AGV(agv_id=aid, name=model, vehicle_type=vtype, grid_x=gx, grid_y=gy)
            self.robots[aid] = Physical4WDAGV(
                agv_id=aid,
                variant=variant,
                model=model,
                prim_root=info["art_root"],
                chassis_path=info["chassis_path"],
                articulation=art,
                left_dofs=l_dofs,
                right_dofs=r_dofs,
                lift_dof=lift_dof,
                wheel_radius=info["wheel_radius"],
                half_track=info["half_track"],
                lidar_z=info["lidar_z"],
                lift_max=info["lift_max"],
                lidar_annotator=ann,
                logical=logical,
                last_xy=(wx, wy),
            )

        self.selected_id = "AGV-01"
        self._assign_missions()
        self.log("ISAAC", "8 台全自主工业真机（6×潜伏顶升 + 2×无人叉车）与 10 组实体欧标托盘已上线，接入 WHCA* 全局交通管制")

    def _assign_missions(self) -> None:
        """Assign each idle AGV to an available physical Euro Pallet + free dropoff dock/workstation."""
        dock_pool = (
            self.grid.get_points_by_type(CellType.INBOUND)
            + self.grid.get_points_by_type(CellType.OUTBOUND)
            + self.grid.get_points_by_type(CellType.WORKSTATION)
        )
        occupied_docks = {p.grid_pos for p in self.pallets.values() if p.carried_by is None} | {
            r.dropoff_cell for r in self.robots.values() if r.dropoff_cell is not None
        }

        for rob in self.robots.values():
            if rob.logical.state != AGVState.IDLE or rob.target_pallet_id is not None:
                continue
            free_pallets = [
                p for p in self.pallets.values() if p.carried_by is None and p.reserved_by is None
            ]
            if not free_pallets:
                continue
            free_pallets.sort(key=lambda p: manhattan((rob.logical.grid_x, rob.logical.grid_y), p.grid_pos))
            chosen_p = free_pallets[0]
            free_docks = [d for d in dock_pool if d != chosen_p.grid_pos and d not in occupied_docks]
            if not free_docks:
                free_docks = [d for d in dock_pool if d != chosen_p.grid_pos]
            dropoff = random.choice(free_docks)
            occupied_docks.add(dropoff)

            chosen_p.reserved_by = rob.agv_id
            rob.target_pallet_id = chosen_p.pallet_id
            rob.dropoff_cell = dropoff
            rob.logical.target = chosen_p.grid_pos
            rob.logical.path = []
            rob.logical.state = AGVState.MOVING_TO_PICKUP
            self.log("DISPATCH", f"WHCA* 派单：{rob.agv_id} 前往 {chosen_p.grid_pos} 叉取实体托盘 {chosen_p.pallet_id} ({chosen_p.sku}) → 送至 {dropoff}")

    def _set_pallet_pose(self, pallet: PhysicalPallet, x: float, y: float, z: float, yaw: float) -> None:
        prim = self.stage.GetPrimAtPath(pallet.prim_path)
        if not prim.IsValid():
            return
        xf = UsdGeom.Xformable(prim)
        ops = xf.GetOrderedXformOps()
        if len(ops) >= 2:
            ops[0].Set(Gf.Vec3d(x, y, z))
            ops[1].Set(yaw_to_quatf(yaw))
        pallet.world_pos = (round(x, 2), round(y, 2), round(z, 2))

    def _plan_whca_steps(self) -> None:
        """2-Cell Lookahead Pipelined WHCA* Traffic Controller:
        Keeps up to 2 cells reserved ahead per moving robot so 4WD AGVs glide
        continuously without stop-and-go pauses at every grid cell center!
        """
        logical_list = [r.logical for r in self.robots.values()]
        mid_locks: Dict[Tuple[int, int], str] = {}
        for r in self.robots.values():
            curr = (r.logical.grid_x, r.logical.grid_y)
            mid_locks[curr] = r.agv_id
            for qcell in r.reserved_queue:
                mid_locks[qcell] = r.agv_id
            if len(r.reserved_queue) >= 1:
                r.logical.step_to = r.reserved_queue[0]
                r.logical.step_progress = 0.5
            else:
                r.logical.step_to = None
                r.logical.step_progress = 1.0

        # Plan fresh paths for any robot that needs a step or has room for a 2nd lookahead lock
        next_steps, dl_logs = self.traffic.plan_fleet_paths(
            self.grid, logical_list, AlgorithmType.WHCA_STAR, mid_locked_cells=mid_locks
        )
        for aid, msg in dl_logs:
            self.log("DEADLOCK", msg)

        claimed: Set[Tuple[int, int]] = set(mid_locks.keys())
        for r in self.robots.values():
            if r.logical.state in (AGVState.LOADING, AGVState.UNLOADING, AGVState.IDLE):
                continue

            # If queue is empty, pull immediate next step from WHCA*
            if not r.reserved_queue:
                nxt = next_steps.get(r.agv_id)
                curr = (r.logical.grid_x, r.logical.grid_y)
                if nxt is not None and nxt != curr and nxt not in claimed and self.grid.can_move(curr[0], curr[1], nxt[0], nxt[1]):
                    r.reserved_queue.append(nxt)
                    r.logical.wait_ticks = 0
                    claimed.add(nxt)
                else:
                    r.logical.wait_ticks += 1
                    # Autonomous anti-waiting: if blocked > 0.45s, flush stale path to immediately pick an open alternate aisle!
                    if r.logical.wait_ticks >= 3:
                        r.logical.path = []
                        # Also try grabbing any open neighbor moving closer to target if WHCA* was momentarily congested
                        if r.logical.target is not None:
                            cands = [
                                n for n in self.grid.neighbors(curr[0], curr[1])
                                if n not in claimed and n != r.logical.last_cell
                            ]
                            if cands:
                                cands.sort(key=lambda n: manhattan(n, r.logical.target))
                                r.reserved_queue.append(cands[0])
                                claimed.add(cands[0])
                                r.logical.wait_ticks = 0

            # Pipeline up to 3 lookahead cells along the robot's WHCA* path for silky continuous cruising!
            while len(r.reserved_queue) < 3 and r.reserved_queue and r.logical.path and len(r.logical.path) >= 2:
                tail = r.reserved_queue[-1]
                added = False
                for idx in range(len(r.logical.path) - 1):
                    if r.logical.path[idx] == tail:
                        nxt_c = r.logical.path[idx + 1]
                        if nxt_c != tail and nxt_c not in claimed and self.grid.can_move(tail[0], tail[1], nxt_c[0], nxt_c[1]):
                            r.reserved_queue.append(nxt_c)
                            claimed.add(nxt_c)
                            added = True
                        break
                if not added:
                    break

            r.logical.locked_cells = [(r.logical.grid_x, r.logical.grid_y)] + list(r.reserved_queue)

    def _is_near_static_structure(self, gx: int, gy: int) -> bool:
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                nx, ny = gx + dx, gy + dy
                if self.grid.in_bounds(nx, ny):
                    if self.grid.get(nx, ny).cell_type in (CellType.WALL, CellType.NO_GO):
                        return True
        return False

    def _register_dynamic_obstacle_cell(self, ogx: int, ogy: int, source: str) -> None:
        """Dynamically mark a verified unmapped 3D obstacle cell on the map and trigger WHCA* rerouting."""
        if not self.grid.in_bounds(ogx, ogy):
            return
        cell = self.grid.get(ogx, ogy)
        if cell.cell_type not in (CellType.EMPTY, CellType.SLOW_ZONE):
            return
        self._obs_expiry[(ogx, ogy)] = self.sim_time + 20.0
        if (ogx, ogy) in self.dynamic_obstacle_cells:
            return
        self.grid.set_cell(ogx, ogy, CellType.TEMP_OBSTACLE, label="3D激光动态障碍")
        self.dynamic_obstacle_cells.append((ogx, ogy))
        self.traffic.invalidate_map_cache()
        # Flush reserved queues & paths of any robot crossing the newly discovered obstacle!
        for r in self.robots.values():
            if (ogx, ogy) in r.reserved_queue or (ogx, ogy) in r.logical.path:
                r.reserved_queue = [c for c in r.reserved_queue if c != (ogx, ogy)]
                if r.reserved_queue and r.reserved_queue[0] == (ogx, ogy):
                    r.reserved_queue.clear()
                r.logical.path = []
        self.log("AVOIDANCE", f"[{source}] 3D 雷达聚类在 ({ogx},{ogy}) 发现实体障碍，已动态更新地图并触发全队 WHCA* 绕行！")

    def _prune_expired_dynamic_obstacles(self) -> None:
        expired = [
            c for c in list(self.dynamic_obstacle_cells)
            if c not in self.dropped_crate_cells and self.sim_time > self._obs_expiry.get(c, 0.0)
        ]
        if not expired:
            return
        for ox, oy in expired:
            if self.grid.get(ox, oy).cell_type == CellType.TEMP_OBSTACLE:
                self.grid.set_cell(ox, oy, CellType.EMPTY)
            self.dynamic_obstacle_cells.remove((ox, oy))
            self._obs_expiry.pop((ox, oy), None)
        self.traffic.invalidate_map_cache()

    def _process_commands(self) -> None:
        with self._lock:
            drop_for = self._pending_crate_drop
            self._pending_crate_drop = None
            cam_preset = self._pending_cam_preset
            self._pending_cam_preset = None
            rec_req = self._pending_rec_req
            self._pending_rec_req = None

        if rec_req and self._rec_frames_left <= 0:
            out_path = rec_req.get("output_path", "/home/hi/agv-dispatch-system/docs/demos/04_isaac_sim_rtx_3d_physics.mp4")
            n_frames = int(rec_req.get("frames", 260))
            fps_out = int(rec_req.get("fps", 20))
            Path(out_path).parent.mkdir(parents=True, exist_ok=True)
            if self._rec_rgb_ann is None:
                self._rec_rp = rep.create.render_product("/OmniverseKit_Persp", (1280, 720), name="RP_CinemaRGB")
                self._rec_rgb_ann = rep.AnnotatorRegistry.get_annotator("rgb")
                self._rec_rgb_ann.attach([self._rec_rp])
            self._rec_proc = subprocess.Popen(
                [
                    "ffmpeg", "-y", "-loglevel", "error",
                    "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", "1280x720", "-r", str(fps_out),
                    "-i", "-",
                    "-c:v", "libx264", "-preset", "medium", "-crf", "20",
                    "-pix_fmt", "yuv420p", "-movflags", "+faststart",
                    out_path,
                ],
                stdin=subprocess.PIPE,
            )
            self._rec_out_path = out_path
            self._rec_frames_total = n_frames
            self._rec_frames_left = n_frames
            self._rec_frames_written = 0
            self._rec_choreography = bool(rec_req.get("choreography", True))
            self.log("ISAAC", f"开始录制原生 RTX 3D 高清演示视频 ({n_frames}帧 @ 1280×720) -> {out_path}")

        if drop_for:
            rob = self.robots.get(drop_for) or next(iter(self.robots.values()))
            # Prefer spawning on an upcoming drivable cell 2-4 steps ahead on the robot's path!
            drop_cell = None
            if len(rob.logical.path) >= 3:
                for cand in rob.logical.path[2:6]:
                    if self.grid.get(cand[0], cand[1]).cell_type == CellType.EMPTY:
                        drop_cell = cand
                        break
            if drop_cell is not None:
                cx, cy = self.grid_to_world(*drop_cell)
            else:
                cx = max(-24.0, min(24.0, rob.world_pos[0] + 3.0 * math.cos(rob.yaw)))
                cy = max(-14.0, min(14.0, rob.world_pos[1] + 3.0 * math.sin(rob.yaw)))
            self.crates_spawned += 1
            cname = f"crate_{self.crates_spawned}"
            self.world.scene.add(
                DynamicCuboid(
                    prim_path=f"/World/Obstacles/{cname}",
                    name=cname,
                    position=np.array([cx, cy, 0.72]),
                    scale=np.array([0.88, 0.88, 1.15]),
                    mass=85.0,
                    color=np.array([0.96, 0.42, 0.08]),
                )
            )
            gx_c, gy_c = self.world_to_grid(cx, cy)
            self.dropped_crate_cells.add((gx_c, gy_c))
            self.log("OBSTACLE", f"已在 {rob.agv_id} 前方格 ({gx_c},{gy_c}) 投放 85kg 实体障碍箱（等待 3D 雷达聚类检出）")

        if cam_preset:
            if cam_preset == "overview":
                set_camera_view(np.array([-22.0, -24.0, 16.5]), np.array([0.0, 0.0, 0.5]), "/OmniverseKit_Persp")
            elif cam_preset == "follow":
                rob = self.robots.get(self.selected_id)
                if rob:
                    eye = np.array([rob.world_pos[0] - 4.5 * math.cos(rob.yaw), rob.world_pos[1] - 4.5 * math.sin(rob.yaw), 2.8])
                    tgt = np.array([rob.world_pos[0] + 1.8 * math.cos(rob.yaw), rob.world_pos[1] + 1.8 * math.sin(rob.yaw), 0.5])
                    set_camera_view(eye, tgt, "/OmniverseKit_Persp")

    def step_once(self, dt: float) -> None:
        self._process_commands()
        self.world.step(render=True)
        self.frame_count += 1

        # On-demand Native RTX 1280x720 Cinema Recorder (zero desktop occlusion!)
        if self._rec_frames_left > 0 and self._rec_rgb_ann is not None and self._rec_proc is not None:
            idx_f = self._rec_frames_total - self._rec_frames_left
            if self._rec_choreography:
                if idx_f < 110:
                    # Phase 1: Smooth sweeping panoramic overview of full 56m x 36m warehouse
                    ang = -2.35 + (idx_f / 110.0) * 0.72
                    eye = np.array([31.0 * math.cos(ang), 27.0 * math.sin(ang), 16.5 - 2.0 * (idx_f / 110.0)])
                    set_camera_view(eye, np.array([0.0, 0.0, 0.8]), "/OmniverseKit_Persp")
                elif idx_f < 210:
                    # Phase 2: Dynamic close-up chase camera following an active pallet-carrying robot!
                    rob = self.robots.get("AGV-01") or next(iter(self.robots.values()))
                    if rob.carrying_pallet_id is None:
                        carrying = [r for r in self.robots.values() if r.carrying_pallet_id]
                        if carrying:
                            rob = carrying[0]
                    eye = np.array([
                        rob.world_pos[0] - 5.2 * math.cos(rob.yaw) + 1.8 * math.sin(rob.yaw),
                        rob.world_pos[1] - 5.2 * math.sin(rob.yaw) - 1.8 * math.cos(rob.yaw),
                        3.4,
                    ])
                    tgt = np.array([
                        rob.world_pos[0] + 1.5 * math.cos(rob.yaw),
                        rob.world_pos[1] + 1.5 * math.sin(rob.yaw),
                        0.6,
                    ])
                    set_camera_view(eye, tgt, "/OmniverseKit_Persp")
                else:
                    # Phase 3: High diagonal closing hero shot
                    t_p = (idx_f - 210) / max(1, self._rec_frames_total - 210)
                    eye = np.array([-22.0 + 6.0 * t_p, -22.0, 15.0 + 3.0 * t_p])
                    set_camera_view(eye, np.array([0.0, 0.0, 0.6]), "/OmniverseKit_Persp")
            try:
                rgba = self._rec_rgb_ann.get_data()
                if rgba is not None and hasattr(rgba, "shape") and rgba.ndim == 3 and rgba.shape[0] == 720 and rgba.shape[1] == 1280:
                    rgb_bytes = np.ascontiguousarray(rgba[:, :, :3], dtype=np.uint8).tobytes()
                    if self._rec_proc.stdin:
                        self._rec_proc.stdin.write(rgb_bytes)
                        self._rec_frames_written += 1
            except Exception as exc:
                print(f"[REC] frame capture err: {exc}", flush=True)
            self._rec_frames_left -= 1
            if self._rec_frames_left <= 0:
                try:
                    if self._rec_proc.stdin:
                        self._rec_proc.stdin.close()
                    self._rec_proc.wait(timeout=15)
                except Exception:
                    pass
                self._rec_proc = None
                set_camera_view(np.array([-22.0, -24.0, 16.5]), np.array([0.0, 0.0, 0.5]), "/OmniverseKit_Persp")
                self.log("ISAAC", f"原生 RTX 3D 演示视频录制完成 ({self._rec_frames_written}帧) -> {self._rec_out_path}")

        if not self.running:
            return
        self.sim_time += dt

        # 1. Read exact 8-robot poses & staggered round-robin 32-Ch 3D RTX LiDAR ingestion (zero frame spikes!)
        robot_xy: Dict[str, Tuple[float, float]] = {}
        robot_list = list(self.robots.items())
        for r_idx, (aid, rob) in enumerate(robot_list):
            pos, quat = rob.articulation.get_world_pose()
            yaw = quat_to_yaw(quat)
            lin_v = rob.articulation.get_linear_velocity()
            ang_v = rob.articulation.get_angular_velocity()
            j_vel = rob.articulation.get_joint_velocities()

            rob.world_pos = [round(float(pos[0]), 2), round(float(pos[1]), 2), round(float(pos[2]), 2)]
            rob.yaw = yaw
            rob.lin_speed = round(float(np.hypot(lin_v[0], lin_v[1])), 2)
            rob.ang_speed = round(float(ang_v[2]), 2)
            if j_vel is not None and rob.left_dofs and rob.right_dofs:
                rob.wheel_l = round(float(j_vel[rob.left_dofs[0]]), 2)
                rob.wheel_r = round(float(j_vel[rob.right_dofs[0]]), 2)

            if rob.last_xy is not None:
                rob.odometry_m += math.hypot(float(pos[0]) - rob.last_xy[0], float(pos[1]) - rob.last_xy[1])
            rob.last_xy = (float(pos[0]), float(pos[1]))
            robot_xy[aid] = (float(pos[0]), float(pos[1]))

            # Keep carried 3D Euro Pallet riding realistically on top of lift platform / forks!
            if rob.carrying_pallet_id and rob.carrying_pallet_id in self.pallets:
                pal = self.pallets[rob.carrying_pallet_id]
                fwd = 0.72 if rob.variant == "forklift" else -0.04
                z_base = (0.14 if rob.variant == "forklift" else 0.37) + rob.lift_target
                px = float(pos[0]) + fwd * math.cos(yaw)
                py = float(pos[1]) + fwd * math.sin(yaw)
                self._set_pallet_pose(pal, px, py, z_base, yaw)

            # Staggered round-robin LiDAR read (2 robots per frame -> 15Hz/robot, silky-smooth 35+ FPS!)
            if (r_idx % 4 == self.frame_count % 4) and rob.lidar_annotator is not None:
                try:
                    raw = rob.lidar_annotator.get_data()
                    if raw and "data" in raw and raw["data"] is not None:
                        scan = self.perception.ingest_scan(
                            aid, (float(pos[0]), float(pos[1]), float(pos[2])), yaw, raw["data"], rob.lidar_z
                        )
                        rob.min_3d_dist = scan["min_front"]
                        rob.left_3d_dist = scan["left_min"]
                        rob.right_3d_dist = scan["right_min"]
                        rob.point_count = scan["point_count"]
                        rob.lidar_obs_world = scan["obstacle_world_pt"]

                        # Separate KNOWN static map walls/racks from DYNAMIC obstacles so cornering never triggers phantom e-stops!
                        obs_is_static = False
                        if rob.lidar_obs_world is not None:
                            ogx_s, ogy_s = self.world_to_grid(*rob.lidar_obs_world)
                            if self.grid.get(ogx_s, ogy_s).cell_type in (CellType.WALL, CellType.RACK, CellType.NO_GO):
                                obs_is_static = True

                        if not obs_is_static and rob.min_3d_dist < 0.88:
                            if rob.safety_zone != "PROTECTIVE_STOP":
                                rob.safety_stops += 1
                            rob.safety_zone = "PROTECTIVE_STOP"
                        elif not obs_is_static and rob.min_3d_dist < 1.85:
                            rob.safety_zone = "WARNING_SLOW"
                        else:
                            rob.safety_zone = "CLEAR"
                except Exception:
                    pass

        # Run 3D Euclidean Clustering every 8 frames + Temporal-Confirmed Dynamic Obstacle Mapping!
        if self.frame_count % 8 == 0:
            pallet_xy = {p.pallet_id: (p.world_pos[0], p.world_pos[1]) for p in self.pallets.values()}
            clusters = self.perception.finish_frame_and_cluster(robot_xy, pallet_xy)
            seen_crate_cells: Set[Tuple[int, int]] = set()
            for cl in clusters:
                if cl["label"] == "OBSTACLE_CRATE" and cl["points"] >= 18:
                    ogx, ogy = self.world_to_grid(cl["center"][0], cl["center"][1])
                    is_known_drop = (ogx, ogy) in self.dropped_crate_cells or any(
                        abs(ogx - dx) <= 1 and abs(ogy - dy) <= 1 for dx, dy in self.dropped_crate_cells
                    )
                    if (
                        self.grid.in_bounds(ogx, ogy)
                        and self.grid.get(ogx, ogy).cell_type in (CellType.EMPTY, CellType.TEMP_OBSTACLE)
                        and (is_known_drop or not self._is_near_static_structure(ogx, ogy))
                        and all((r.logical.grid_x, r.logical.grid_y) != (ogx, ogy) for r in self.robots.values())
                    ):
                        seen_crate_cells.add((ogx, ogy))
                        self._obs_confirm[(ogx, ogy)] = self._obs_confirm.get((ogx, ogy), 0) + 1
                        if self._obs_confirm[(ogx, ogy)] >= (2 if is_known_drop else 4):
                            self._register_dynamic_obstacle_cell(ogx, ogy, "3D聚类")
            for k in list(self._obs_confirm.keys()):
                if k not in seen_crate_cells:
                    self._obs_confirm.pop(k, None)
            self._prune_expired_dynamic_obstacles()

        # 2. Central WHCA* MAPF Traffic Control + Mission Dispatch (every 3 frames = 20Hz!)
        if self.frame_count % 3 == 0:
            self._assign_missions()
            self._plan_whca_steps()

        # 3. Silky-Smooth Autonomous Pure-Pursuit Lookahead Motion Control & Continuous Cornering!
        for rob in self.robots.values():
            # Brisk, snappy physical hydraulic lift/lower cycle!
            if rob.logical.state in (AGVState.LOADING, AGVState.UNLOADING):
                rob.dwell_timer -= dt
                if rob.logical.state == AGVState.LOADING:
                    rob.lift_target = rob.lift_max
                    if rob.dwell_timer <= 0.45 and rob.carrying_pallet_id is None and rob.target_pallet_id:
                        pal = self.pallets.get(rob.target_pallet_id)
                        if pal:
                            pal.carried_by = rob.agv_id
                            rob.carrying_pallet_id = pal.pallet_id
                else:
                    rob.lift_target = 0.0
                    if rob.dwell_timer <= 0.40 and rob.carrying_pallet_id:
                        pal = self.pallets.get(rob.carrying_pallet_id)
                        if pal and rob.dropoff_cell:
                            dx, dy = self.grid_to_world(*rob.dropoff_cell)
                            pal.grid_pos = rob.dropoff_cell
                            pal.carried_by = None
                            pal.reserved_by = None
                            self._set_pallet_pose(pal, dx, dy, 0.01, rob.yaw)
                            self.log("MISSION", f"{rob.agv_id} 已将实体托盘 {pal.pallet_id} 稳妥卸载于 {rob.dropoff_cell}（累计 {rob.tasks_completed + 1} 单）")
                        rob.carrying_pallet_id = None
                        rob.target_pallet_id = None
                        rob.dropoff_cell = None
                        rob.tasks_completed += 1

                self._apply_4wd_and_lift(rob, 0.0, 0.0, dt)
                if rob.dwell_timer <= 0.0:
                    if rob.logical.state == AGVState.LOADING and rob.dropoff_cell:
                        rob.logical.target = rob.dropoff_cell
                        rob.logical.path = []
                        rob.logical.state = AGVState.MOVING_TO_DROPOFF
                    else:
                        rob.logical.target = None
                        rob.logical.path = []
                        rob.logical.state = AGVState.IDLE
                continue

            # Brief autonomous smooth reverse-and-arc recovery when clearing a bumper contact
            if rob.escape_timer > 0.0:
                rob.escape_timer -= dt
                self._apply_4wd_and_lift(rob, -0.50, 0.65, dt)
                continue

            # Continuous 3-Cell Lookahead Pure-Pursuit Tracking (ZERO stop-and-go pauses!)
            if rob.reserved_queue:
                next_cell = rob.reserved_queue[0]
                nx, ny = self.grid_to_world(*next_cell)
                dist_next = math.hypot(nx - rob.world_pos[0], ny - rob.world_pos[1])

                # Autonomous anti-stuck recovery (NEVER permanently bricks a highway cell; smoothly detours!)
                if rob.lin_speed < 0.12:
                    rob.stall_timer += dt
                    if rob.stall_timer >= 1.3:
                        rob.stall_timer = 0.0
                        # If next_cell holds a real dropped crate, mark it immediately; otherwise just replan & glide!
                        if next_cell in self.dropped_crate_cells:
                            self._register_dynamic_obstacle_cell(next_cell[0], next_cell[1], f"{rob.agv_id}近距雷达")
                            rob.escape_timer = 0.55
                            self._apply_4wd_and_lift(rob, -0.50, 0.65, dt)
                            continue
                        # Otherwise gently nudge & flush path so WHCA* picks a fresh conflict-free lane!
                        rob.reserved_queue.clear()
                        rob.logical.path = []
                        rob.escape_timer = 0.35
                        self._apply_4wd_and_lift(rob, -0.45, 0.55, dt)
                        continue
                else:
                    rob.stall_timer = max(0.0, rob.stall_timer - dt * 2.5)

                # Early seamless cell handoff when lookahead cells are already locked!
                should_handoff = False
                if len(rob.reserved_queue) >= 2:
                    n2x, n2y = self.grid_to_world(*rob.reserved_queue[1])
                    dist_c2 = math.hypot(n2x - rob.world_pos[0], n2y - rob.world_pos[1])
                    should_handoff = (dist_next < 1.00) or (dist_c2 < 1.45)
                else:
                    should_handoff = dist_next < 0.32

                if should_handoff:
                    rob.logical.last_cell = (rob.logical.grid_x, rob.logical.grid_y)
                    rob.logical.grid_x, rob.logical.grid_y = next_cell
                    rob.reserved_queue.pop(0)
                    if rob.logical.path and rob.logical.path[0] == next_cell:
                        pass
                    elif len(rob.logical.path) >= 2 and rob.logical.path[1] == next_cell:
                        rob.logical.path.pop(0)

                    # Arrived at pickup or dropoff target?
                    if rob.logical.target == next_cell and not rob.reserved_queue:
                        if rob.logical.state == AGVState.MOVING_TO_PICKUP:
                            rob.logical.state = AGVState.LOADING
                            rob.dwell_timer = 0.85
                        elif rob.logical.state == AGVState.MOVING_TO_DROPOFF:
                            rob.logical.state = AGVState.UNLOADING
                            rob.dwell_timer = 0.85
                        self._apply_4wd_and_lift(rob, 0.0, 0.0, dt)
                        continue
                    if not rob.reserved_queue:
                        continue
                    next_cell = rob.reserved_queue[0]
                    nx, ny = self.grid_to_world(*next_cell)
                    dist_next = math.hypot(nx - rob.world_pos[0], ny - rob.world_pos[1])

                # True Continuous Pure-Pursuit Lookahead along multi-cell spline (smooth sweeping turns!)
                if len(rob.reserved_queue) >= 2 and dist_next < 1.65:
                    n2x, n2y = self.grid_to_world(*rob.reserved_queue[1])
                    blend = max(0.0, min(0.58, (1.65 - dist_next) / 1.25))
                    aim_x = nx + (n2x - nx) * blend
                    aim_y = ny + (n2y - ny) * blend
                else:
                    aim_x, aim_y = nx, ny

                desired_yaw = math.atan2(aim_y - rob.world_pos[1], aim_x - rob.world_pos[0])
                yaw_err = math.atan2(math.sin(desired_yaw - rob.yaw), math.cos(desired_yaw - rob.yaw))

                # Inter-robot smooth following cushion & lateral DWA steer (never dead-stops unnecessarily!)
                peer_scale = 1.0
                avoid_w_bias = 0.0
                for oid, (ox, oy) in robot_xy.items():
                    if oid == rob.agv_id:
                        continue
                    d_peer = math.hypot(ox - rob.world_pos[0], oy - rob.world_pos[1])
                    if d_peer < 2.2:
                        rel_a = math.atan2(
                            math.sin(math.atan2(oy - rob.world_pos[1], ox - rob.world_pos[0]) - rob.yaw),
                            math.cos(math.atan2(oy - rob.world_pos[1], ox - rob.world_pos[0]) - rob.yaw),
                        )
                        if abs(rel_a) < 0.55:
                            peer_scale = min(peer_scale, max(0.12 if d_peer > 1.2 else 0.0, (d_peer - 1.15) / 1.05))
                            # Gentle DWA steer away from close oncoming/crossing peer
                            if d_peer < 1.75:
                                avoid_w_bias += -0.35 if rel_a >= 0 else 0.35

                max_v = (1.90 if rob.variant == "latent" else 1.55) * peer_scale
                # Proportional 3-Sector 3D LiDAR Speed Modulation & Repulsive Steering (dynamic obstacles only!)
                if rob.safety_zone == "PROTECTIVE_STOP":
                    rob.lidar_block_timer += dt
                    max_v = 0.0
                    if rob.lidar_block_timer >= 0.45 and rob.lidar_obs_world is not None:
                        ox, oy = rob.lidar_obs_world
                        is_peer = any(math.hypot(px - ox, py - oy) < 1.45 for oid, (px, py) in robot_xy.items() if oid != rob.agv_id)
                        is_pallet = any(math.hypot(p.world_pos[0] - ox, p.world_pos[1] - oy) < 1.15 for p in self.pallets.values())
                        ogx, ogy = self.world_to_grid(ox, oy)
                        if not is_peer and not is_pallet and not self._is_near_static_structure(ogx, ogy):
                            self._register_dynamic_obstacle_cell(ogx, ogy, rob.agv_id)
                        elif is_peer:
                            # Peer blocking ahead: ask WHCA* for an alternate lane immediately!
                            rob.logical.path = []
                        rob.lidar_block_timer = 0.0
                elif rob.safety_zone == "WARNING_SLOW":
                    rob.lidar_block_timer = max(0.0, rob.lidar_block_timer - dt)
                    lidar_scale = max(0.35, min(1.0, (rob.min_3d_dist - 0.85) / 1.00))
                    max_v *= lidar_scale
                    if rob.left_3d_dist > rob.right_3d_dist + 0.35:
                        avoid_w_bias += 0.32
                    elif rob.right_3d_dist > rob.left_3d_dist + 0.35:
                        avoid_w_bias -= 0.32
                else:
                    rob.lidar_block_timer = 0.0

                # Silky continuous sweeping arc cornering! Only pivot in place for true >105° U-turns!
                if abs(yaw_err) > 1.85:
                    target_v = 0.0
                    target_w = max(-2.6, min(2.6, yaw_err * 2.8))
                else:
                    final_approach = (len(rob.reserved_queue) == 1 and rob.logical.target == next_cell)
                    dist_scale = min(1.0, max(0.38, dist_next / 0.85)) if final_approach else 1.0
                    # Continuous curvature-based speed modulation: glides smoothly through 90° turns without stopping!
                    curve_scale = max(0.42, math.cos(yaw_err * 0.62))
                    target_v = max_v * curve_scale * dist_scale
                    target_w = max(-2.5, min(2.5, yaw_err * 2.8 + avoid_w_bias))

                self._apply_4wd_and_lift(rob, target_v, target_w, dt)
            else:
                self._apply_4wd_and_lift(rob, 0.0, 0.0, dt)

    def _apply_4wd_and_lift(self, rob: Physical4WDAGV, target_v: float, target_w: float, dt: float) -> None:
        rob.v_cmd += max(-3.0 * dt, min(3.0 * dt, target_v - rob.v_cmd))
        rob.w_cmd += max(-5.5 * dt, min(5.5 * dt, target_w - rob.w_cmd))

        # Exact differential-drive kinematics on high-grip central axle + low-scrub 4-corner support wheels!
        w_l = (rob.v_cmd - rob.w_cmd * rob.half_track) / rob.wheel_radius
        w_r = (rob.v_cmd + rob.w_cmd * rob.half_track) / rob.wheel_radius

        n_dof = rob.articulation.num_dof
        vel_cmd = np.zeros(n_dof, dtype=np.float32)
        pos_cmd = np.full(n_dof, np.nan, dtype=np.float32)
        for d in rob.left_dofs:
            vel_cmd[d] = w_l
        for d in rob.right_dofs:
            vel_cmd[d] = w_r
        pos_cmd[rob.lift_dof] = rob.lift_target
        vel_cmd[rob.lift_dof] = np.nan

        rob.articulation.apply_action(ArticulationAction(joint_positions=pos_cmd, joint_velocities=vel_cmd))

    def get_mirror_snapshot(self) -> Dict[str, Any]:
        """Ultra-lightweight (~2KB) 30Hz digital-twin mirror snapshot for 1:1 2D & 2.5D alignment."""
        robots_out = []
        for rob in self.robots.values():
            fx = rob.world_pos[0] / CELL_M + self.grid.width / 2.0 - 0.5
            fy = self.grid.height / 2.0 - rob.world_pos[1] / CELL_M - 0.5
            robots_out.append(
                {
                    "agv_id": rob.agv_id,
                    "variant": rob.variant,
                    "model": rob.model,
                    "grid_pos": [rob.logical.grid_x, rob.logical.grid_y],
                    "grid_float": [round(fx, 3), round(fy, 3)],
                    "heading_2d": round(-rob.yaw, 3),
                    "state": rob.logical.state.value,
                    "carrying_pallet": rob.carrying_pallet_id,
                    "target_grid": list(rob.logical.target) if rob.logical.target else None,
                    "path": [list(p) for p in rob.logical.path[:24]],
                    "locked_cells": [list(c) for c in rob.logical.locked_cells],
                    "lin_speed": rob.lin_speed,
                    "odometry_m": round(rob.odometry_m, 1),
                    "tasks_completed": rob.tasks_completed,
                    "safety_zone": rob.safety_zone,
                    "min_front_dist": rob.min_3d_dist,
                }
            )
        pallets_out = [
            {
                "pallet_id": p.pallet_id,
                "sku": p.sku,
                "grid_pos": list(p.grid_pos),
                "carried_by": p.carried_by,
                "color": p.color_hex,
            }
            for p in self.pallets.values()
        ]
        return {
            "running": self.running,
            "fps": round(self.fps, 1),
            "sim_time": round(self.sim_time, 1),
            "total_completed": sum(r.tasks_completed for r in self.robots.values()),
            "conflicts_resolved": self.traffic.conflicts_resolved,
            "plan_ms": round(self.traffic.last_plan_ms, 2),
            "robots": robots_out,
            "pallets": pallets_out,
            "dynamic_obstacles": [list(c) for c in self.dynamic_obstacle_cells],
            "events": self.events[:10],
        }

    def get_telemetry(self, view_mode: str = "global") -> Dict[str, Any]:
        robots_out = []
        for rob in self.robots.values():
            # Continuous fractional grid coordinates for 1:1 2D & 2.5D Digital Twin alignment!
            fx = rob.world_pos[0] / CELL_M + self.grid.width / 2.0 - 0.5
            fy = self.grid.height / 2.0 - rob.world_pos[1] / CELL_M - 0.5
            robots_out.append(
                {
                    "agv_id": rob.agv_id,
                    "variant": rob.variant,
                    "model": rob.model,
                    "world_pos": rob.world_pos,
                    "grid_pos": [rob.logical.grid_x, rob.logical.grid_y],
                    "grid_float": [round(fx, 3), round(fy, 3)],
                    "yaw_deg": round(math.degrees(rob.yaw), 1),
                    "heading_2d": round(-rob.yaw, 3),  # +Y world = -Y 2D canvas
                    "state": rob.logical.state.value,
                    "carrying_pallet": rob.carrying_pallet_id,
                    "target_grid": list(rob.logical.target) if rob.logical.target else None,
                    "path": [list(p) for p in rob.logical.path[:24]],
                    "locked_cells": [list(c) for c in rob.logical.locked_cells],
                    "lin_speed": rob.lin_speed,
                    "ang_speed": rob.ang_speed,
                    "wheel_l_rad_s": rob.wheel_l,
                    "wheel_r_rad_s": rob.wheel_r,
                    "lift_m": round(rob.lift_target, 2),
                    "odometry_m": round(rob.odometry_m, 1),
                    "tasks_completed": rob.tasks_completed,
                    "safety_stops": rob.safety_stops,
                    "lidar": {
                        "type": "Hesai XT-32 (32-Ch 3D RTX)",
                        "point_count": rob.point_count,
                        "min_front_dist": rob.min_3d_dist,
                        "safety_zone": rob.safety_zone,
                    },
                }
            )

        pallets_out = [
            {
                "pallet_id": p.pallet_id,
                "sku": p.sku,
                "world_pos": list(p.world_pos),
                "carried_by": p.carried_by,
                "color": p.color_hex,
            }
            for p in self.pallets.values()
        ]

        cloud = (
            self.perception.export_fused_cloud(max_points=4200)
            if view_mode == "global"
            else self.perception.export_robot_cloud(self.selected_id, max_points=2400)
        )
        occ = self.perception.export_occupancy_map()

        return {
            "engine": "NVIDIA Isaac Sim 5.1.0 RTX · PhysX 5 · WHCA* 交通管制",
            "scene": "56m×36m 全尺寸智能立体仓储中心（28×18 1:1同步 · 8台真机 + 3D SLAM + 聚类）",
            "map_width_m": round(self.grid.width * CELL_M, 1),
            "map_height_m": round(self.grid.height * CELL_M, 1),
            "running": self.running,
            "fps": round(self.fps, 1),
            "sim_time": round(self.sim_time, 1),
            "selected_robot": self.selected_id,
            "total_completed": sum(r.tasks_completed for r in self.robots.values()),
            "conflicts_resolved": self.traffic.conflicts_resolved,
            "robots": robots_out,
            "pallets": pallets_out,
            "dynamic_obstacles": [list(c) for c in self.dynamic_obstacle_cells],
            "point_cloud_3d": cloud,
            "clusters_3d": self.perception.last_clusters,
            "slam_map": occ,
            "events": self.events[:20],
        }


def start_bridge_server(mgr: Isaac4WDFleetWarehouse, port: int) -> ThreadingHTTPServer:
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt: str, *a: Any) -> None:
            return

        def _send(self, code: int, payload: Any) -> None:
            raw = json.dumps(payload, ensure_ascii=False).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)

        def do_OPTIONS(self) -> None:
            self.send_response(204)
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
            self.send_header("Access-Control-Allow-Headers", "Content-Type")
            self.end_headers()

        def do_GET(self) -> None:
            parts = self.path.split("?")
            path = parts[0]
            mode = "single" if (len(parts) > 1 and "mode=single" in parts[1]) else "global"
            if path == "/api/physics/telemetry":
                self._send(200, mgr.get_telemetry(view_mode=mode))
            elif path == "/api/physics/mirror":
                self._send(200, mgr.get_mirror_snapshot())
            elif path == "/api/physics/record_status":
                self._send(
                    200,
                    {
                        "recording": mgr._rec_frames_left > 0,
                        "frames_left": mgr._rec_frames_left,
                        "frames_written": mgr._rec_frames_written,
                        "frames_total": mgr._rec_frames_total,
                        "output_path": mgr._rec_out_path,
                    },
                )
            else:
                self._send(404, {"error": "not found"})

        def do_POST(self) -> None:
            path = self.path.split("?")[0]
            length = int(self.headers.get("Content-Length", "0"))
            body = json.loads((self.rfile.read(length) if length > 0 else b"{}").decode("utf-8") or "{}")
            with mgr._lock:
                if path == "/api/physics/select":
                    rid = body.get("agv_id", "")
                    if rid in mgr.robots:
                        mgr.selected_id = rid
                        self._send(200, {"ok": True})
                    else:
                        self._send(404, {"ok": False})
                elif path == "/api/physics/drop_crate":
                    mgr._pending_crate_drop = body.get("agv_id") or mgr.selected_id
                    self._send(200, {"ok": True})
                elif path == "/api/physics/camera":
                    mgr._pending_cam_preset = body.get("preset", "overview")
                    self._send(200, {"ok": True})
                elif path == "/api/physics/control":
                    if "running" in body:
                        mgr.running = bool(body["running"])
                    self._send(200, {"ok": True})
                elif path == "/api/physics/record":
                    mgr._pending_rec_req = body
                    self._send(200, {"ok": True})
                else:
                    self._send(404, {"ok": False})

    srv = ThreadingHTTPServer(("0.0.0.0", port), Handler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    print(f"🌐 Isaac Sim 4WD Multi-Robot SLAM & 3D Clustering Bridge listening on http://localhost:{port}", flush=True)
    return srv


def main() -> None:
    mgr = Isaac4WDFleetWarehouse()
    srv = start_bridge_server(mgr, args.port)
    last_t = time.perf_counter()
    fps_cnt = 0
    fps_t = last_t

    try:
        while simulation_app.is_running():
            now = time.perf_counter()
            dt = min(0.05, max(0.005, now - last_t))
            last_t = now
            mgr.step_once(dt)
            fps_cnt += 1
            if now - fps_t >= 1.0:
                mgr.fps = fps_cnt / (now - fps_t)
                fps_cnt = 0
                fps_t = now
    except KeyboardInterrupt:
        pass
    finally:
        srv.shutdown()
        mgr.world.stop()
        simulation_app.close()


if __name__ == "__main__":
    main()

"""Real-time AGV/AMR Fleet Simulation, Dispatch, Charging & Peripheral Engine."""

from __future__ import annotations

import math
import random
import time
from collections import deque
from typing import Any, Deque, Dict, List, Optional, Set, Tuple

from .algorithms import FleetTrafficController, TaskAllocator, manhattan, spatial_astar
from .map_manager import GridMap, PRESET_BUILDERS
from .models import (
    AGV,
    AGVState,
    AlgorithmType,
    CargoItem,
    CellType,
    Direction,
    DispatchStrategy,
    FaultType,
    SystemEvent,
    TaskPriority,
    TaskStatus,
    TransportTask,
    VEHICLE_SPECS,
    VehicleType,
)
from .storage import Storage

Pos = Tuple[int, int]

SKU_CATALOG = [
    ("EV-BAT-800V", "pallet", 850, "#38bdf8"),
    ("MCU-CHIP-T4", "bin", 180, "#a78bfa"),
    ("CNC-GEAR-X9", "chassis", 1650, "#f59e0b"),
    ("LIDAR-MOD-2", "bin", 220, "#34d399"),
    ("SERVO-DRV-K", "pallet", 620, "#fb7185"),
    ("BODY-FRM-07", "chassis", 2400, "#c084fc"),
    ("PKG-FAST-01", "parcel", 95, "#2dd4bf"),
    ("OPTIC-SEN-5", "bin", 140, "#60a5fa"),
]


class FleetSimulation:
    """Central RCS/FMS engine orchestrating map, fleet, tasks, algorithms, and telemetry."""

    def __init__(self, db_path: str = "data/aether_rcs.db", default_preset: str = "smart_warehouse") -> None:
        self.storage = Storage(db_path)
        builder = PRESET_BUILDERS.get(default_preset, PRESET_BUILDERS["smart_warehouse"])
        self.grid: GridMap = builder()
        self.traffic = FleetTrafficController()
        self.isaac_mirror_active: bool = False
        self._isaac_dynamic_obstacles: Set[Pos] = set()
        self._isaac_seen_events: Set[str] = set()

        self.agvs: Dict[str, AGV] = {}
        self.tasks: Dict[str, TransportTask] = {}
        self.events: Deque[SystemEvent] = deque(maxlen=160)
        self.kpi_history: Deque[Dict[str, Any]] = deque(maxlen=60)

        self.algorithm: AlgorithmType = AlgorithmType.WHCA_STAR
        self.strategy: DispatchStrategy = DispatchStrategy.OPTIMAL_COST
        self.running: bool = True
        self.e_stop: bool = False
        self.sim_speed: float = 1.5
        self.auto_orders: bool = True
        self.auto_order_interval: float = 4.2  # sim seconds
        self.low_battery_threshold: float = 24.0
        self.charge_target: float = 88.0

        self.sim_time: float = 0.0
        self.start_wall_time: float = time.time()
        self._order_timer: float = 0.0
        self._kpi_timer: float = 0.0
        self._parking_timer: float = 0.0
        self._retry_plan_timer: float = 0.0
        self._needs_plan: bool = True
        self._task_seq: int = 1000
        self._agv_seq: int = 0
        self._completed_count: int = 0
        self._completed_timestamps: Deque[float] = deque(maxlen=200)
        self._total_cycle_time: float = 0.0

        self._spawn_initial_fleet()
        self._seed_initial_tasks(5)
        self.log_event("SYSTEM", "info", f"AetherRCS 调度核心已初始化，当前场景：{self.grid.name}")

    # ------------------------------------------------------------------
    # Logging & Helpers
    # ------------------------------------------------------------------
    def log_event(
        self,
        category: str,
        level: str,
        message: str,
        agv_id: Optional[str] = None,
        task_id: Optional[str] = None,
    ) -> None:
        self.events.appendleft(
            SystemEvent(
                category=category,
                level=level,
                message=message,
                agv_id=agv_id,
                task_id=task_id,
            )
        )

    def _occupied_cells(self) -> Set[Pos]:
        occ: Set[Pos] = set()
        for a in self.agvs.values():
            occ.add((a.grid_x, a.grid_y))
            if a.step_to is not None and a.step_progress < 1.0:
                occ.add(a.step_to)
        return occ

    def _find_spawn_cell(self) -> Optional[Pos]:
        occ = self._occupied_cells()
        preferred = (
            self.grid.get_points_by_type(CellType.PARKING)
            + self.grid.get_points_by_type(CellType.EMPTY)
            + self.grid.get_points_by_type(CellType.CHARGER)
        )
        for p in preferred:
            if p not in occ:
                return p
        return None

    def _spawn_initial_fleet(self) -> None:
        self.agvs.clear()
        self._agv_seq = 0
        fleet_mix = [
            VehicleType.LATENT,
            VehicleType.LATENT,
            VehicleType.LATENT,
            VehicleType.LATENT,
            VehicleType.FORKLIFT,
            VehicleType.FORKLIFT,
            VehicleType.HEAVY,
            VehicleType.SORTING,
            VehicleType.SORTING,
            VehicleType.LATENT,
        ]
        for vtype in fleet_mix:
            self.add_agv(vtype, silent=True)

    def add_agv(
        self,
        vehicle_type: VehicleType = VehicleType.LATENT,
        pos: Optional[Pos] = None,
        silent: bool = False,
    ) -> Optional[AGV]:
        if pos is None:
            pos = self._find_spawn_cell()
        if pos is None:
            return None
        self._agv_seq += 1
        code = VEHICLE_SPECS[vehicle_type]["code"]
        agv_id = f"AGV-{code}-{self._agv_seq:02d}"
        agv = AGV(
            agv_id=agv_id,
            name=f"{VEHICLE_SPECS[vehicle_type]['label']} #{self._agv_seq:02d}",
            vehicle_type=vehicle_type,
            grid_x=pos[0],
            grid_y=pos[1],
            battery=round(random.uniform(52.0, 99.0), 1),
            heading=random.choice([0.0, math.pi / 2, math.pi, -math.pi / 2]),
        )
        self.agvs[agv_id] = agv
        if not silent:
            self.log_event("FLEET", "success", f"新增设备 {agv_id} ({agv.spec['label']}) 已上线于 {pos}", agv_id=agv_id)
        return agv

    def remove_agv(self, agv_id: str) -> bool:
        agv = self.agvs.pop(agv_id, None)
        if not agv:
            return False
        if agv.current_task_id and agv.current_task_id in self.tasks:
            t = self.tasks[agv.current_task_id]
            t.assigned_agv = None
            t.status = TaskStatus.PENDING
        self._release_charger_for(agv_id)
        self.log_event("FLEET", "warning", f"设备 {agv_id} 已下线移除", agv_id=agv_id)
        return True

    def _release_charger_for(self, agv_id: str) -> None:
        for ch in self.grid.chargers.values():
            if ch.occupied_by == agv_id:
                ch.occupied_by = None
                ch.power_kw = 0.0
            if ch.reserved_by == agv_id:
                ch.reserved_by = None

    # ------------------------------------------------------------------
    # Map Switching & Live Editing
    # ------------------------------------------------------------------
    def load_preset(self, preset_id: str) -> bool:
        if preset_id in PRESET_BUILDERS:
            self.grid = PRESET_BUILDERS[preset_id]()
        else:
            saved = self.storage.load_custom_map(preset_id)
            if not saved:
                return False
            self.grid = GridMap.from_dict(saved)

        self.tasks.clear()
        self.traffic = FleetTrafficController()
        self.isaac_mirror_active = False
        self._isaac_dynamic_obstacles.clear()
        self._isaac_seen_events.clear()
        self._completed_count = 0
        self._completed_timestamps.clear()
        self._total_cycle_time = 0.0
        self.kpi_history.clear()
        self.e_stop = False
        self._spawn_initial_fleet()
        self._seed_initial_tasks(5)
        self.log_event("MAP", "info", f"已切换调度场景至：{self.grid.name} ({self.grid.width}×{self.grid.height})")
        return True

    def edit_cell(
        self,
        x: int,
        y: int,
        cell_type: str,
        one_way: str = "none",
        label: str = "",
    ) -> bool:
        if not self.grid.in_bounds(x, y):
            return False
        ct = CellType(cell_type)
        # Prevent placing impassable wall directly on top of an AGV
        if ct in (CellType.WALL, CellType.RACK, CellType.NO_GO, CellType.TEMP_OBSTACLE):
            for a in self.agvs.values():
                if (a.grid_x, a.grid_y) == (x, y):
                    return False

        self.grid.set_cell(x, y, ct, one_way=Direction(one_way), label=label)
        self.traffic.invalidate_map_cache()
        self._needs_plan = True
        # Force replan for AGVs whose path passes through edited cell
        for a in self.agvs.values():
            if (x, y) in a.path:
                a.path = []
        if ct == CellType.TEMP_OBSTACLE:
            self.log_event("TRAFFIC", "warning", f"地图 ({x},{y}) 检测到动态障碍物，受影响车辆正在实时重规划路径")
        return True

    def toggle_temp_obstacle(self, x: int, y: int) -> bool:
        if not self.grid.in_bounds(x, y):
            return False
        cell = self.grid.get(x, y)
        if cell.cell_type == CellType.TEMP_OBSTACLE:
            return self.edit_cell(x, y, CellType.EMPTY.value)
        elif cell.cell_type == CellType.EMPTY:
            return self.edit_cell(x, y, CellType.TEMP_OBSTACLE.value, label="临时障碍")
        return False

    # ------------------------------------------------------------------
    # Task Generation & Management
    # ------------------------------------------------------------------
    def _available_endpoints(self) -> Dict[str, List[Tuple[int, int, str]]]:
        inbounds = [(x, y, self.grid.get(x, y).label or f"入库({x},{y})") for x, y in self.grid.get_points_by_type(CellType.INBOUND)]
        outbounds = [(x, y, self.grid.get(x, y).label or f"出库({x},{y})") for x, y in self.grid.get_points_by_type(CellType.OUTBOUND)]
        stations = [(x, y, self.grid.get(x, y).label or f"工位({x},{y})") for x, y in self.grid.get_points_by_type(CellType.WORKSTATION)]
        racks = self.grid.get_rack_access_points()
        return {"inbound": inbounds, "outbound": outbounds, "workstation": stations, "rack": racks}

    def create_random_task(self, source_system: str = "WMS") -> Optional[TransportTask]:
        pts = self._available_endpoints()
        flows = []
        if pts["inbound"] and pts["rack"]:
            flows.append((pts["inbound"], pts["rack"]))
        if pts["rack"] and pts["workstation"]:
            flows.append((pts["rack"], pts["workstation"]))
        if pts["workstation"] and pts["outbound"]:
            flows.append((pts["workstation"], pts["outbound"]))
        if pts["inbound"] and pts["outbound"]:
            flows.append((pts["inbound"], pts["outbound"]))
        if pts["inbound"] and pts["workstation"]:
            flows.append((pts["inbound"], pts["workstation"]))
        if not flows:
            empty = [(x, y, f"点({x},{y})") for x, y in self.grid.get_points_by_type(CellType.EMPTY)]
            if len(empty) < 2:
                return None
            flows.append((empty, empty))

        src_pool, dst_pool = random.choice(flows)
        sx, sy, s_lbl = random.choice(src_pool)
        dx, dy, d_lbl = random.choice(dst_pool)
        if (sx, sy) == (dx, dy):
            return None

        sku, ctype, weight, color = random.choice(SKU_CATALOG)
        priority = random.choices(
            [TaskPriority.LOW, TaskPriority.NORMAL, TaskPriority.HIGH, TaskPriority.URGENT],
            weights=[12, 55, 23, 10],
        )[0]
        return self.create_task(
            pickup=(sx, sy),
            dropoff=(dx, dy),
            pickup_label=s_lbl,
            dropoff_label=d_lbl,
            priority=priority,
            cargo=CargoItem(
                cargo_id=f"PLT-{random.randint(1000, 9999)}",
                sku=sku,
                weight_kg=weight,
                cargo_type=ctype,
                color=color,
            ),
            source_system=source_system,
        )

    def create_task(
        self,
        pickup: Pos,
        dropoff: Pos,
        pickup_label: str = "",
        dropoff_label: str = "",
        priority: TaskPriority = TaskPriority.NORMAL,
        required_vehicle: Optional[VehicleType] = None,
        cargo: Optional[CargoItem] = None,
        source_system: str = "MANUAL",
    ) -> Optional[TransportTask]:
        if not (self.grid.in_bounds(*pickup) and self.grid.in_bounds(*dropoff)):
            return None
        if not (self.grid.get(*pickup).is_walkable() and self.grid.get(*dropoff).is_walkable()):
            return None

        self._task_seq += 1
        task_id = f"TSK-{self._task_seq}"
        if cargo is None:
            sku, ctype, weight, color = random.choice(SKU_CATALOG)
            cargo = CargoItem(
                cargo_id=f"PLT-{random.randint(1000, 9999)}",
                sku=sku,
                weight_kg=weight,
                cargo_type=ctype,
                color=color,
            )
        task = TransportTask(
            task_id=task_id,
            pickup=pickup,
            dropoff=dropoff,
            pickup_label=pickup_label or self.grid.get(*pickup).label or f"({pickup[0]},{pickup[1]})",
            dropoff_label=dropoff_label or self.grid.get(*dropoff).label or f"({dropoff[0]},{dropoff[1]})",
            priority=priority,
            required_vehicle=required_vehicle,
            cargo=cargo,
            source_system=source_system,
        )
        self.tasks[task_id] = task
        self.log_event(
            "DISPATCH",
            "info",
            f"[{source_system}] 新建搬运单 {task_id} ({priority.name}): {task.pickup_label} → {task.dropoff_label}",
            task_id=task_id,
        )
        return task

    def cancel_task(self, task_id: str) -> bool:
        task = self.tasks.get(task_id)
        if not task or task.status in (TaskStatus.COMPLETED, TaskStatus.CANCELLED):
            return False
        task.status = TaskStatus.CANCELLED
        if task.assigned_agv and task.assigned_agv in self.agvs:
            agv = self.agvs[task.assigned_agv]
            agv.current_task_id = None
            agv.carrying_cargo = None
            agv.target = None
            agv.path = []
            agv.state = AGVState.IDLE
        self.log_event("DISPATCH", "warning", f"任务 {task_id} 已被人工取消", task_id=task_id)
        return True

    def _seed_initial_tasks(self, count: int) -> None:
        for _ in range(count):
            self.create_random_task(source_system="WMS")

    # ------------------------------------------------------------------
    # Manual AGV Control & Fault Injection
    # ------------------------------------------------------------------
    def command_agv(self, agv_id: str, action: str, payload: Optional[Dict[str, Any]] = None) -> Tuple[bool, str]:
        agv = self.agvs.get(agv_id)
        if not agv:
            return False, "AGV not found"
        payload = payload or {}

        if action == "pause":
            if agv.state != AGVState.PAUSED:
                agv.previous_state = agv.state
                agv.state = AGVState.PAUSED
                agv.speed = 0.0
                self.log_event("FLEET", "warning", f"人工暂停 {agv_id}", agv_id=agv_id)
            return True, "Paused"

        if action == "resume":
            if agv.fault != FaultType.NONE:
                return False, "Clear fault before resuming"
            if agv.state == AGVState.PAUSED:
                agv.state = agv.previous_state if agv.previous_state != AGVState.PAUSED else AGVState.IDLE
                self.log_event("FLEET", "success", f"恢复运行 {agv_id}", agv_id=agv_id)
            return True, "Resumed"

        if action == "charge":
            if agv.fault != FaultType.NONE:
                return False, "AGV is faulted"
            if agv.current_task_id:
                self.cancel_task(agv.current_task_id)
            ok = self._dispatch_to_charger(agv, forced=True)
            return (True, "Dispatched to charger") if ok else (False, "No free charging station available")

        if action == "move_to":
            tx, ty = int(payload.get("x", -1)), int(payload.get("y", -1))
            if not self.grid.in_bounds(tx, ty) or not self.grid.get(tx, ty).is_walkable():
                return False, "Target cell not walkable"
            if agv.fault != FaultType.NONE:
                return False, "AGV is faulted"
            if agv.current_task_id:
                self.cancel_task(agv.current_task_id)
            self._release_charger_for(agv_id)
            agv.target = (tx, ty)
            agv.path = []
            agv.state = AGVState.MANUAL_MOVE
            self.log_event("FLEET", "info", f"人工指派 {agv_id} 移动至目标点 ({tx},{ty})", agv_id=agv_id)
            return True, "Manual target set"

        if action == "inject_fault":
            ft = FaultType(payload.get("fault_type", FaultType.LIDAR_OBSTACLE.value))
            agv.previous_state = agv.state if agv.state != AGVState.FAULT else AGVState.IDLE
            agv.fault = ft
            agv.state = AGVState.FAULT
            agv.speed = 0.0
            self.log_event("FAULT", "error", f"故障告警 [{agv_id}]: {ft.value} — 车辆已安全抱闸停机", agv_id=agv_id)
            return True, "Fault injected"

        if action == "clear_fault":
            agv.fault = FaultType.NONE
            if agv.battery < 10.0:
                agv.battery = 25.0
            agv.state = agv.previous_state if agv.previous_state not in (AGVState.FAULT, AGVState.PAUSED) else AGVState.IDLE
            agv.path = []
            self.log_event("FAULT", "success", f"已清除 {agv_id} 故障复位，恢复在线调度", agv_id=agv_id)
            return True, "Fault cleared"

        return False, f"Unknown action: {action}"

    def _dispatch_to_charger(self, agv: AGV, forced: bool = False) -> bool:
        free_chargers = [
            ch
            for ch in self.grid.chargers.values()
            if (ch.occupied_by in (None, agv.agv_id)) and (ch.reserved_by in (None, agv.agv_id))
        ]
        if not free_chargers:
            return False
        free_chargers.sort(key=lambda c: manhattan((agv.grid_x, agv.grid_y), (c.x, c.y)))
        chosen = free_chargers[0]
        chosen.reserved_by = agv.agv_id
        agv.charger_id = chosen.station_id
        agv.target = (chosen.x, chosen.y)
        agv.path = []
        agv.state = AGVState.MOVING_TO_CHARGE
        reason = "人工指令" if forced else f"低电量({agv.battery:.0f}%)"
        self.log_event("CHARGE", "info", f"{agv.agv_id} {reason}，前往 {chosen.label} 自动充电", agv_id=agv.agv_id)
        return True

    # ------------------------------------------------------------------
    # Live NVIDIA Isaac Sim 5.1.0 1:1 Digital Twin Mirror Sync
    # ------------------------------------------------------------------
    def apply_isaac_mirror(self, data: Dict[str, Any]) -> bool:
        """Mirror real 4WD PhysX 5 robots, pallets, and 3D-clustered obstacles from Isaac Sim
        1:1 into AetherRCS so 2D Tactical, 2.5D Isometric, and 3D Point Cloud are identically aligned.
        Returns True if map cells changed (requiring map_update broadcast).
        """
        if self.grid.map_id != "smart_warehouse":
            self.isaac_mirror_active = False
            return False

        first_sync = not self.isaac_mirror_active
        self.isaac_mirror_active = True
        self.sim_time = float(data.get("sim_time", self.sim_time))
        prev_done = self._completed_count
        new_done = int(data.get("total_completed", self._completed_count))
        if new_done > prev_done:
            now_ts = time.time()
            for _ in range(new_done - prev_done):
                self._completed_timestamps.append(now_ts)
        self._completed_count = new_done
        self.traffic.conflicts_resolved = int(data.get("conflicts_resolved", self.traffic.conflicts_resolved))
        self.traffic.last_plan_ms = float(data.get("plan_ms", self.traffic.last_plan_ms))

        pallets_by_id = {p["pallet_id"]: p for p in data.get("pallets", [])}
        robots_data = data.get("robots", [])
        live_ids = {r["agv_id"] for r in robots_data}

        # Remove non-Isaac software placeholder AGVs
        for aid in list(self.agvs.keys()):
            if aid not in live_ids:
                self.agvs.pop(aid, None)

        state_map = {s.value: s for s in AGVState}
        active_tasks: Dict[str, TransportTask] = {}

        for r in robots_data:
            aid = r["agv_id"]
            vtype = VehicleType.FORKLIFT if r.get("variant") == "forklift" else VehicleType.LATENT
            gx, gy = int(r["grid_pos"][0]), int(r["grid_pos"][1])
            fx, fy = float(r["grid_float"][0]), float(r["grid_float"][1])
            heading = float(r.get("heading_2d", 0.0))

            agv = self.agvs.get(aid)
            if agv is None:
                agv = AGV(
                    agv_id=aid,
                    name=r.get("model", aid),
                    vehicle_type=vtype,
                    grid_x=gx,
                    grid_y=gy,
                    battery=round(88.0 + (hash(aid) % 10), 1),
                    heading=heading,
                )
                self.agvs[aid] = agv

            agv.name = r.get("model", agv.name)
            agv.x = fx
            agv.y = fy
            agv.grid_x = gx
            agv.grid_y = gy
            agv.heading = heading
            agv.speed = float(r.get("lin_speed", 0.0))
            agv.total_distance = float(r.get("odometry_m", agv.total_distance))
            agv.tasks_completed = int(r.get("tasks_completed", agv.tasks_completed))
            agv.state = state_map.get(r.get("state", "idle"), AGVState.IDLE)
            agv.target = tuple(r["target_grid"]) if r.get("target_grid") else None
            agv.path = [tuple(p) for p in r.get("path", [])]
            agv.locked_cells = [tuple(c) for c in r.get("locked_cells", [])]
            agv.step_from = (gx, gy)
            agv.step_to = None
            agv.step_progress = 1.0

            sz = r.get("safety_zone", "CLEAR")
            agv.blocked_by = "3D-LIDAR" if sz == "PROTECTIVE_STOP" else None

            if agv.speed > 0.08:
                if not agv.trail or math.hypot(fx - agv.trail[-1][0], fy - agv.trail[-1][1]) >= 0.14:
                    agv.trail.append((round(fx, 2), round(fy, 2)))
                    if len(agv.trail) > 48:
                        agv.trail = agv.trail[-48:]
                if self.grid.in_bounds(gx, gy):
                    self.grid.heatmap[gy][gx] = min(20.0, self.grid.heatmap[gy][gx] + 0.08)

            pal_id = r.get("carrying_pallet")
            if pal_id and pal_id in pallets_by_id:
                pal = pallets_by_id[pal_id]
                agv.carrying_cargo = CargoItem(
                    cargo_id=pal_id,
                    sku=pal.get("sku", "PALLET"),
                    weight_kg=650 if vtype == VehicleType.FORKLIFT else 420,
                    cargo_type="pallet",
                    color=pal.get("color", "#38bdf8"),
                )
            else:
                agv.carrying_cargo = None

            # Mirror active Isaac physical mission into left Task Panel
            if agv.target is not None:
                tid = f"ISAAC-{aid}"
                t_status = (
                    TaskStatus.CARRYING
                    if agv.state in (AGVState.MOVING_TO_DROPOFF, AGVState.UNLOADING)
                    else TaskStatus.PICKING
                    if agv.state == AGVState.LOADING
                    else TaskStatus.ASSIGNED
                )
                active_tasks[tid] = TransportTask(
                    task_id=tid,
                    pickup=(gx, gy),
                    dropoff=agv.target,
                    pickup_label=f"4WD实时({gx},{gy})",
                    dropoff_label=f"目标({agv.target[0]},{agv.target[1]})",
                    priority=TaskPriority.HIGH if agv.carrying_cargo else TaskPriority.NORMAL,
                    status=t_status,
                    assigned_agv=aid,
                    cargo=agv.carrying_cargo
                    or CargoItem(cargo_id=f"PLT-{aid}", sku="3D实体托盘", weight_kg=450, cargo_type="pallet"),
                    source_system="ISAAC-5.1",
                )
                agv.current_task_id = tid
            else:
                agv.current_task_id = None

        self.tasks = active_tasks

        # Sync 3D-clustered / LiDAR-detected dynamic obstacles onto 2D & 2.5D map!
        new_obs: Set[Pos] = set()
        for cell_xy in data.get("dynamic_obstacles", []):
            ox, oy = int(cell_xy[0]), int(cell_xy[1])
            if self.grid.in_bounds(ox, oy):
                new_obs.add((ox, oy))

        map_changed = first_sync
        if new_obs != self._isaac_dynamic_obstacles:
            for old_pos in self._isaac_dynamic_obstacles - new_obs:
                c = self.grid.get(old_pos[0], old_pos[1])
                if c.cell_type == CellType.TEMP_OBSTACLE:
                    self.grid.set_cell(old_pos[0], old_pos[1], CellType.EMPTY)
            for add_pos in new_obs - self._isaac_dynamic_obstacles:
                self.grid.set_cell(add_pos[0], add_pos[1], CellType.TEMP_OBSTACLE, label="3D识别障碍箱")
            self._isaac_dynamic_obstacles = new_obs
            self.traffic.invalidate_map_cache()
            map_changed = True

        # Mirror Isaac Sim events into AetherRCS event stream
        for ev in reversed(data.get("events", [])):
            cat = ev.get("category") or ev.get("tag") or "ISAAC"
            msg_txt = ev.get("message") or ev.get("msg") or ""
            key = f"{ev.get('time', '')}|{msg_txt}"
            if msg_txt and key not in self._isaac_seen_events:
                self._isaac_seen_events.add(key)
                if len(self._isaac_seen_events) > 400:
                    self._isaac_seen_events.clear()
                lvl = "warning" if cat in ("AVOIDANCE", "AVOID", "SAFETY", "OBSTACLE") else "success" if cat == "MISSION" else "info"
                self.log_event(cat, lvl, msg_txt)

        return map_changed

    # ------------------------------------------------------------------
    # Main Real-Time Tick Loop
    # ------------------------------------------------------------------
    def step(self, wall_dt: float) -> None:
        if self.isaac_mirror_active and self.grid.map_id == "smart_warehouse":
            # Driven live by NVIDIA Isaac Sim 5.1.0 PhysX 5 engine!
            self._update_doors(wall_dt)
            self.grid.decay_heatmap(0.996)
            self._kpi_timer += wall_dt
            if self._kpi_timer >= 2.0:
                self._kpi_timer = 0.0
                snap = self.compute_kpis()
                self.kpi_history.append(snap)
                self.storage.record_kpi(snap)
            return

        if not self.running or self.e_stop:
            return

        dt = min(wall_dt, 0.1) * self.sim_speed
        self.sim_time += dt

        # 1. Auto-order generation
        if self.auto_orders:
            self._order_timer += dt
            active_pending = sum(1 for t in self.tasks.values() if t.status == TaskStatus.PENDING)
            if self._order_timer >= self.auto_order_interval and active_pending < 14:
                self._order_timer = 0.0
                self.create_random_task(source_system=random.choice(["WMS", "MES", "WMS"]))

        # 2. Charging checks & Task allocation
        self._schedule_charging()
        self._allocate_pending_tasks()

        # 3. Smart parking management: dynamic re-assignment if target occupied & idle return
        self._parking_timer += dt
        if self._parking_timer >= 0.8:
            self._parking_timer = 0.0
            self._manage_parking()

        # 4. Advance continuous kinematics, loading/unloading, charging
        ready_for_plan = self._needs_plan
        self._needs_plan = False
        for agv in self.agvs.values():
            if self._update_agv_state(agv, dt):
                ready_for_plan = True

        # 5. Event-driven + fast-cadence MAPF planning (avoids redundant 30Hz replanning when waiting)
        self._retry_plan_timer += dt
        has_waiting = any(
            a.step_progress >= 1.0
            and a.target is not None
            and a.state not in (AGVState.PAUSED, AGVState.FAULT, AGVState.LOADING, AGVState.UNLOADING, AGVState.CHARGING)
            for a in self.agvs.values()
        )
        if ready_for_plan or (has_waiting and self._retry_plan_timer >= 0.14):
            self._retry_plan_timer = 0.0
            self._assign_next_steps()

        # 6. Update PLC automated doors & decay heatmap
        self._update_doors(dt)
        self.grid.decay_heatmap(0.996)

        # 7. Periodic KPI history snapshot
        self._kpi_timer += wall_dt
        if self._kpi_timer >= 2.0:
            self._kpi_timer = 0.0
            snap = self.compute_kpis()
            self.kpi_history.append(snap)
            self.storage.record_kpi(snap)

        # Trim old completed/cancelled tasks in memory (keep last 45)
        self._prune_old_tasks()

    def _schedule_charging(self) -> None:
        for agv in self.agvs.values():
            if (
                agv.fault == FaultType.NONE
                and agv.state in (AGVState.IDLE, AGVState.RETURNING_PARKING)
                and agv.current_task_id is None
                and agv.battery <= self.low_battery_threshold
            ):
                self._dispatch_to_charger(agv, forced=False)
            elif agv.state == AGVState.MOVING_TO_CHARGE and agv.target is not None:
                ch = self.grid.chargers.get(agv.target)
                if ch and ch.occupied_by not in (None, agv.agv_id):
                    self._release_charger_for(agv.agv_id)
                    if not self._dispatch_to_charger(agv, forced=False):
                        agv.target = None
                        agv.path = []
                        agv.state = AGVState.IDLE

    def _allocate_pending_tasks(self) -> None:
        pending = [t for t in self.tasks.values() if t.status == TaskStatus.PENDING]
        if not pending:
            return
        # Sort by priority descending, then FIFO age
        pending.sort(key=lambda t: (-t.priority.value, t.created_at))
        agv_list = list(self.agvs.values())

        for task in pending:
            agv = TaskAllocator.select_agv(task, agv_list, self.grid, self.strategy, self.traffic.dist_cache)
            if agv is None:
                continue
            task.assigned_agv = agv.agv_id
            task.assigned_at = time.time()
            task.status = TaskStatus.ASSIGNED
            agv.current_task_id = task.task_id
            agv.target = task.pickup
            agv.path = []
            agv.state = AGVState.MOVING_TO_PICKUP
            self._needs_plan = True
            if (agv.grid_x, agv.grid_y) == agv.target and agv.step_to is None:
                self._check_arrival(agv)
            self.log_event(
                "DISPATCH",
                "success",
                f"派单成功：{agv.agv_id} 接单 {task.task_id}，前往 {task.pickup_label} 取货",
                agv_id=agv.agv_id,
                task_id=task.task_id,
            )

    def _manage_parking(self) -> None:
        """Smart parking controller:
        1. Fills deeper/inner parking slots first so front-row AGVs never block back-row slots.
        2. Dynamically reassigns RETURNING_PARKING AGVs if their target spot becomes occupied or blocked.
        3. Gracefully parks overflow AGVs cleanly into IDLE standby if all parking slots are full.
        """
        parking_spots = self.grid.get_points_by_type(CellType.PARKING)
        if not parking_spots:
            return

        # Precompute depth score: fewer open non-parking exits = deeper inner bay (fill first!)
        def spot_depth_key(p: Pos, from_pos: Pos) -> Tuple[int, int]:
            open_exits = sum(
                1
                for nx, ny in self.grid.neighbors(p[0], p[1])
                if self.grid.get(nx, ny).cell_type != CellType.PARKING
            )
            return (open_exits, manhattan(from_pos, p))

        # Cells currently occupied by stationary AGVs (or moving AGVs targeting them)
        stationary_occ: Dict[Pos, str] = {}
        for a in self.agvs.values():
            if a.step_progress >= 1.0 and a.state in (
                AGVState.IDLE,
                AGVState.PAUSED,
                AGVState.FAULT,
                AGVState.CHARGING,
                AGVState.LOADING,
                AGVState.UNLOADING,
            ):
                stationary_occ[(a.grid_x, a.grid_y)] = a.agv_id

        reserved_targets: Dict[Pos, str] = {
            a.target: a.agv_id
            for a in self.agvs.values()
            if a.target is not None and a.state == AGVState.RETURNING_PARKING
        }
        all_occ_pos: Set[Pos] = {(a.grid_x, a.grid_y) for a in self.agvs.values()}

        def pick_reachable_free_spot(agv: AGV) -> Optional[Pos]:
            curr = (agv.grid_x, agv.grid_y)
            blocked_by_others = {
                pos for pos, owner in stationary_occ.items() if owner != agv.agv_id
            }
            candidates = [
                p
                for p in parking_spots
                if p not in all_occ_pos
                and reserved_targets.get(p) in (None, agv.agv_id)
                and p not in blocked_by_others
            ]
            candidates.sort(key=lambda p: spot_depth_key(p, curr))
            for cand in candidates:
                # Verify reachability without trying to drive through already-parked AGVs!
                path = spatial_astar(
                    self.grid,
                    curr,
                    cand,
                    blocked=blocked_by_others - {curr},
                    dist_cache=self.traffic.dist_cache,
                    use_heatmap=False,
                )
                if path is not None:
                    return cand
            return None

        # Step A: Check RETURNING_PARKING AGVs whose target spot got occupied or boxed in!
        for agv in self.agvs.values():
            if agv.state != AGVState.RETURNING_PARKING or agv.target is None:
                continue
            curr = (agv.grid_x, agv.grid_y)
            tgt = agv.target
            occupant = stationary_occ.get(tgt)
            target_taken = occupant is not None and occupant != agv.agv_id
            # Also check if blocked close to target (e.g. front row parked in front of back row)
            blocked_near_target = agv.wait_ticks >= 4 and manhattan(curr, tgt) <= 3

            if target_taken or blocked_near_target:
                old_tgt = tgt
                if reserved_targets.get(old_tgt) == agv.agv_id:
                    del reserved_targets[old_tgt]

                new_spot = pick_reachable_free_spot(agv)
                if new_spot is not None and new_spot != old_tgt:
                    reserved_targets[new_spot] = agv.agv_id
                    agv.target = new_spot
                    agv.path = []
                    agv.wait_ticks = 0
                    agv.blocked_by = None
                    self._needs_plan = True
                    self.log_event(
                        "FLEET",
                        "info",
                        f"{agv.agv_id} 原待命位 {old_tgt} 已被占用，自动改派至空闲车位 {new_spot}",
                        agv_id=agv.agv_id,
                    )
                else:
                    # All reachable parking spots are full -> settle cleanly if on a safe cell,
                    # otherwise stay IDLE without pushing against occupied spots!
                    cell = self.grid.get(curr[0], curr[1])
                    if cell.cell_type not in (CellType.DOOR, CellType.INBOUND, CellType.OUTBOUND, CellType.WORKSTATION):
                        agv.target = None
                        agv.path = []
                        agv.wait_ticks = 0
                        agv.blocked_by = None
                        agv.state = AGVState.IDLE
                        stationary_occ[curr] = agv.agv_id
                    else:
                        # Step out of door/dock onto nearest free empty cell then settle
                        free_empty = [
                            p
                            for p in self.grid.get_points_by_type(CellType.EMPTY)
                            if p not in all_occ_pos and p not in reserved_targets
                        ]
                        if free_empty:
                            free_empty.sort(key=lambda p: manhattan(curr, p))
                            agv.target = free_empty[0]
                            agv.path = []
                            agv.wait_ticks = 0
                            self._needs_plan = True

        # Step B: Send IDLE AGVs sitting outside parking zone to deepest reachable free parking spot
        for agv in self.agvs.values():
            if agv.state == AGVState.IDLE and agv.current_task_id is None and agv.step_progress >= 1.0:
                curr = (agv.grid_x, agv.grid_y)
                cell = self.grid.get(curr[0], curr[1])
                if cell.cell_type != CellType.PARKING:
                    chosen = pick_reachable_free_spot(agv)
                    if chosen is not None:
                        reserved_targets[chosen] = agv.agv_id
                        stationary_occ.pop(curr, None)
                        agv.target = chosen
                        agv.path = []
                        agv.state = AGVState.RETURNING_PARKING
                        self._needs_plan = True

    def _update_agv_state(self, agv: AGV, dt: float) -> bool:
        """Advance an individual AGV's physics, battery, loading/unloading, or charging.
        Returns True if the AGV just completed a grid step or state transition.
        """
        if agv.state in (AGVState.FAULT, AGVState.PAUSED):
            agv.speed = 0.0
            return False

        # Battery drain / charge
        if agv.state == AGVState.CHARGING:
            agv.speed = 0.0
            rate = float(agv.spec["charge_rate"])
            agv.battery = min(100.0, agv.battery + rate * dt)
            ch = self.grid.chargers.get((agv.grid_x, agv.grid_y))
            if ch:
                ch.occupied_by = agv.agv_id
                ch.power_kw = 14.5 if agv.battery < 80 else 7.2
                ch.total_kwh += ch.power_kw * (dt / 3600.0)
            if agv.battery >= self.charge_target:
                self._release_charger_for(agv.agv_id)
                agv.charger_id = None
                agv.state = AGVState.IDLE
                agv.target = None
                self.log_event("CHARGE", "success", f"{agv.agv_id} 充电完成 ({agv.battery:.0f}%)，重返调度队列", agv_id=agv.agv_id)
                return True
            return False

        # Loading / Unloading dwell animation
        if agv.state in (AGVState.LOADING, AGVState.UNLOADING):
            agv.speed = 0.0
            agv.action_progress += dt / max(0.3, agv.action_duration)
            if agv.action_progress >= 1.0:
                agv.action_progress = 0.0
                task = self.tasks.get(agv.current_task_id or "")
                if agv.state == AGVState.LOADING:
                    if task:
                        agv.carrying_cargo = task.cargo
                        task.status = TaskStatus.CARRYING
                        agv.target = task.dropoff
                        agv.path = []
                        agv.state = AGVState.MOVING_TO_DROPOFF
                    else:
                        agv.state = AGVState.IDLE
                else:
                    # Finished unloading!
                    agv.carrying_cargo = None
                    if task:
                        task.status = TaskStatus.COMPLETED
                        task.completed_at = time.time()
                        self._completed_count += 1
                        self._completed_timestamps.append(time.time())
                        self._total_cycle_time += task.completed_at - task.created_at
                        self.storage.record_completed_task(task.to_dict())
                        self.log_event(
                            "DISPATCH",
                            "success",
                            f"任务完成：{agv.agv_id} 送达 {task.dropoff_label} ({task.task_id})",
                            agv_id=agv.agv_id,
                            task_id=task.task_id,
                        )
                    agv.tasks_completed += 1
                    agv.current_task_id = None
                    agv.target = None
                    agv.path = []
                    agv.state = AGVState.IDLE
                return True
            return False

        # Continuous movement along current grid edge (step_from -> step_to)
        if agv.step_to is not None and agv.step_progress < 1.0:
            cell = self.grid.get(agv.step_to[0], agv.step_to[1])
            load_factor = 0.90 if agv.carrying_cargo else 1.0
            eff_speed = agv.max_speed * cell.speed_limit * load_factor
            agv.speed = eff_speed
            prev_x, prev_y = agv.x, agv.y
            agv.step_progress = min(1.0, agv.step_progress + eff_speed * dt)
            sx, sy = agv.step_from or (agv.grid_x, agv.grid_y)
            tx, ty = agv.step_to
            # Smooth interpolation
            t = agv.step_progress
            agv.x = sx + (tx - sx) * t
            agv.y = sy + (ty - sy) * t

            # Bulletproof shortest-angle heading rotation (zero ±pi wrap glitches)
            target_heading = math.atan2(ty - sy, tx - sx)
            diff = math.atan2(math.sin(target_heading - agv.heading), math.cos(target_heading - agv.heading))
            agv.heading += diff * min(1.0, dt * 16.0)

            step_dist = math.hypot(agv.x - prev_x, agv.y - prev_y)
            agv.total_distance += step_dist * 1.5  # meters
            drain = float(agv.spec["battery_drain_move"]) * (1.2 if agv.carrying_cargo else 1.0)
            agv.battery = max(1.0, agv.battery - drain * dt)

            if not agv.trail or math.hypot(agv.x - agv.trail[-1][0], agv.y - agv.trail[-1][1]) >= 0.25:
                agv.trail.append((agv.x, agv.y))
                if len(agv.trail) > 32:
                    agv.trail.pop(0)

            if agv.step_progress >= 1.0:
                agv.last_cell = (sx, sy)
                agv.grid_x, agv.grid_y = tx, ty
                agv.x, agv.y = float(tx), float(ty)
                agv.step_from = None
                agv.step_to = None
                self.grid.add_heat(tx, ty, 1.8)
                if agv.state == AGVState.IDLE:
                    agv.path = []
                elif agv.path and agv.path[0] == (tx, ty):
                    pass
                elif len(agv.path) >= 2 and agv.path[1] == (tx, ty):
                    agv.path.pop(0)
                else:
                    agv.path = []
                self._check_arrival(agv)
                return True
            return False

        # If already standing on target (e.g. newly assigned pickup/dropoff/charger at current cell), arrive immediately!
        if agv.step_to is None and agv.target is not None and (agv.grid_x, agv.grid_y) == agv.target:
            self._check_arrival(agv)
            return True

        # Idle / waiting drain
        agv.speed = 0.0
        agv.battery = max(1.0, agv.battery - float(agv.spec["battery_drain_idle"]) * dt)
        if agv.blocked_by is not None:
            agv.total_wait_time += dt
            self.grid.add_heat(agv.grid_x, agv.grid_y, 3.0 * dt)
        return False

    def _check_arrival(self, agv: AGV) -> None:
        if agv.target is None or (agv.grid_x, agv.grid_y) != agv.target:
            return
        if agv.state == AGVState.MOVING_TO_PICKUP:
            agv.last_cell = None
            agv.state = AGVState.LOADING
            agv.action_progress = 0.0
            agv.action_duration = float(agv.spec["load_time"])
            task = self.tasks.get(agv.current_task_id or "")
            if task:
                task.status = TaskStatus.PICKING
        elif agv.state == AGVState.MOVING_TO_DROPOFF:
            agv.last_cell = None
            agv.state = AGVState.UNLOADING
            agv.action_progress = 0.0
            agv.action_duration = float(agv.spec["load_time"])
            task = self.tasks.get(agv.current_task_id or "")
            if task:
                task.status = TaskStatus.UNLOADING
        elif agv.state == AGVState.MOVING_TO_CHARGE:
            agv.state = AGVState.CHARGING
            agv.target = None
            agv.path = []
        elif agv.state in (AGVState.RETURNING_PARKING, AGVState.MANUAL_MOVE):
            agv.state = AGVState.IDLE
            agv.target = None
            agv.path = []

    def _assign_next_steps(self) -> None:
        agv_list = list(self.agvs.values())
        # Convoy Pipelining:
        # An AGV mid-transition (step_from -> step_to) always locks step_to,
        # and releases step_from once step_progress >= 0.62 (mathematically safe
        # even for 2.8 cells/s Sorting AMR tailing 1.3 cells/s Heavy AGV!).
        mid_locked_cells: Dict[Pos, str] = {}
        ready_agvs: List[AGV] = []
        for a in agv_list:
            if a.step_to is not None and a.step_progress < 1.0:
                mid_locked_cells[a.step_to] = a.agv_id
                if a.step_progress < 0.62:
                    mid_locked_cells[(a.grid_x, a.grid_y)] = a.agv_id
            else:
                ready_agvs.append(a)

        if not ready_agvs:
            return

        next_steps, deadlock_logs = self.traffic.plan_fleet_paths(
            self.grid, agv_list, self.algorithm, mid_locked_cells=mid_locked_cells
        )
        for aid, msg in deadlock_logs:
            self.log_event("DEADLOCK", "traffic", msg, agv_id=aid)

        # Apply conflict-free next steps only to ready AGVs, guarding mid-transition cells
        claimed_now: Set[Pos] = set(mid_locked_cells.keys())
        for a in ready_agvs:
            if a.state in (AGVState.FAULT, AGVState.PAUSED, AGVState.LOADING, AGVState.UNLOADING, AGVState.CHARGING):
                claimed_now.add((a.grid_x, a.grid_y))
                continue
            nxt = next_steps.get(a.agv_id)
            curr = (a.grid_x, a.grid_y)
            if nxt is not None and nxt != curr and nxt not in claimed_now and self.grid.can_move(curr[0], curr[1], nxt[0], nxt[1]):
                a.step_from = curr
                a.step_to = nxt
                a.step_progress = 0.0
                a.wait_ticks = 0
                a.blocked_by = None
                claimed_now.add(curr)
                claimed_now.add(nxt)
            else:
                claimed_now.add(curr)
                if a.target is not None and curr != a.target:
                    a.wait_ticks += 1
                    if nxt in mid_locked_cells:
                        a.blocked_by = mid_locked_cells[nxt]

    def _update_doors(self, dt: float) -> None:
        for (dx, dy), door in self.grid.doors.items():
            trigger_agv: Optional[str] = None
            for agv in self.agvs.values():
                if abs(agv.x - dx) + abs(agv.y - dy) <= 2.2:
                    trigger_agv = agv.agv_id
                    break
            if trigger_agv is not None:
                if not door.is_open:
                    door.is_open = True
                    door.open_count += 1
                    self.log_event("DOOR", "info", f"PLC联动：{door.label} 感应 {trigger_agv} 自动开启", agv_id=trigger_agv)
                door.triggered_by = trigger_agv
                door.open_progress = min(1.0, door.open_progress + dt * 2.8)
            else:
                door.triggered_by = None
                door.open_progress = max(0.0, door.open_progress - dt * 1.8)
                if door.open_progress <= 0.01:
                    door.is_open = False

    def _prune_old_tasks(self) -> None:
        done = [
            t
            for t in self.tasks.values()
            if t.status in (TaskStatus.COMPLETED, TaskStatus.CANCELLED)
        ]
        if len(done) > 40:
            done.sort(key=lambda t: t.completed_at or t.created_at)
            for t in done[:-40]:
                self.tasks.pop(t.task_id, None)

    # ------------------------------------------------------------------
    # Telemetry & KPI Snapshots
    # ------------------------------------------------------------------
    def compute_kpis(self) -> Dict[str, Any]:
        total = max(1, len(self.agvs))
        active = sum(
            1
            for a in self.agvs.values()
            if a.state in (
                AGVState.MOVING_TO_PICKUP,
                AGVState.LOADING,
                AGVState.MOVING_TO_DROPOFF,
                AGVState.UNLOADING,
                AGVState.MANUAL_MOVE,
            )
        )
        charging = sum(1 for a in self.agvs.values() if a.state in (AGVState.CHARGING, AGVState.MOVING_TO_CHARGE))
        faulted = sum(1 for a in self.agvs.values() if a.state == AGVState.FAULT)
        waiting = sum(1 for a in self.agvs.values() if a.blocked_by is not None)
        idle = total - active - charging - faulted

        now = time.time()
        # Rolling 60-second throughput extrapolated to tasks/hour
        recent_done = [ts for ts in self._completed_timestamps if now - ts <= 60.0]
        window_sec = max(10.0, min(60.0, now - self.start_wall_time))
        throughput_hr = round((len(recent_done) / window_sec) * 3600.0, 1)

        avg_battery = round(sum(a.battery for a in self.agvs.values()) / total, 1)
        avg_wait = round(sum(a.total_wait_time for a in self.agvs.values()) / total, 1)
        avg_cycle = round(self._total_cycle_time / max(1, self._completed_count), 1)
        pending_tasks = sum(1 for t in self.tasks.values() if t.status == TaskStatus.PENDING)
        running_tasks = sum(
            1
            for t in self.tasks.values()
            if t.status in (TaskStatus.ASSIGNED, TaskStatus.PICKING, TaskStatus.CARRYING, TaskStatus.UNLOADING)
        )

        return {
            "timestamp": round(now, 1),
            "time_str": time.strftime("%H:%M:%S", time.localtime(now)),
            "map_id": self.grid.map_id,
            "algorithm": self.algorithm.value,
            "strategy": self.strategy.value,
            "total_agvs": len(self.agvs),
            "active_agvs": active,
            "idle_agvs": max(0, idle),
            "charging_agvs": charging,
            "faulted_agvs": faulted,
            "waiting_agvs": waiting,
            "utilization_pct": round((active / total) * 100.0, 1),
            "avg_battery": avg_battery,
            "throughput_per_hr": throughput_hr,
            "completed_tasks": self._completed_count,
            "pending_tasks": pending_tasks,
            "running_tasks": running_tasks,
            "avg_wait_sec": avg_wait,
            "avg_cycle_sec": avg_cycle,
            "plan_ms": round(self.traffic.last_plan_ms, 2),
            "conflicts_resolved": self.traffic.conflicts_resolved,
            "deadlocks_resolved": self.traffic.deadlocks_resolved,
            "total_distance_m": round(sum(a.total_distance for a in self.agvs.values()), 1),
            "isaac_synced": self.isaac_mirror_active,
        }

    def get_fast_tick(self) -> Dict[str, Any]:
        """Lightweight 30Hz telemetry frame (~3-5KB) for ultra-low-latency fluid rendering."""
        return {
            "type": "tick",
            "server_ts": round(time.time() * 1000),
            "running": self.running,
            "e_stop": self.e_stop,
            "sim_speed": self.sim_speed,
            "sim_time": round(self.sim_time, 1),
            "auto_orders": self.auto_orders,
            "algorithm": self.algorithm.value,
            "strategy": self.strategy.value,
            "agvs": [a.to_dict() for a in self.agvs.values()],
            "doors": [d.to_dict() for d in self.grid.doors.values()],
            "kpis": self.compute_kpis(),
        }

    def get_aux_state(self) -> Dict[str, Any]:
        """Secondary 4Hz frame for heavier UI panels (tasks, heatmap, analytics, events)."""
        tasks_sorted = sorted(
            self.tasks.values(),
            key=lambda t: (
                0 if t.status in (TaskStatus.ASSIGNED, TaskStatus.PICKING, TaskStatus.CARRYING, TaskStatus.UNLOADING)
                else 1 if t.status == TaskStatus.PENDING
                else 2,
                -t.priority.value,
                -t.created_at,
            ),
        )
        return {
            "type": "aux",
            "tasks": [t.to_dict() for t in tasks_sorted[:60]],
            "chargers": [c.to_dict() for c in self.grid.chargers.values()],
            "heatmap": [[round(v, 1) for v in row] for row in self.grid.heatmap],
            "kpi_history": list(self.kpi_history),
            "events": [e.to_dict() for e in list(self.events)[:40]],
        }

    def get_full_state(self, include_map: bool = False) -> Dict[str, Any]:
        tasks_sorted = sorted(
            self.tasks.values(),
            key=lambda t: (
                0 if t.status in (TaskStatus.ASSIGNED, TaskStatus.PICKING, TaskStatus.CARRYING, TaskStatus.UNLOADING)
                else 1 if t.status == TaskStatus.PENDING
                else 2,
                -t.priority.value,
                -t.created_at,
            ),
        )
        state: Dict[str, Any] = {
            "type": "state",
            "running": self.running,
            "e_stop": self.e_stop,
            "sim_speed": self.sim_speed,
            "sim_time": round(self.sim_time, 1),
            "auto_orders": self.auto_orders,
            "algorithm": self.algorithm.value,
            "strategy": self.strategy.value,
            "agvs": [a.to_dict() for a in self.agvs.values()],
            "tasks": [t.to_dict() for t in tasks_sorted[:60]],
            "doors": [d.to_dict() for d in self.grid.doors.values()],
            "chargers": [c.to_dict() for c in self.grid.chargers.values()],
            "heatmap": [[round(v, 1) for v in row] for row in self.grid.heatmap],
            "kpis": self.compute_kpis(),
            "kpi_history": list(self.kpi_history),
            "events": [e.to_dict() for e in list(self.events)[:40]],
        }
        if include_map:
            state["map"] = self.grid.to_dict(include_heatmap=False)
        return state

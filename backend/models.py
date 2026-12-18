"""Core industrial data models for AetherRCS AGV/AMR Dispatch System.

Supports heterogeneous fleets, VDA 5050 telemetry serialization, multi-stage
logistics tasks, peripheral automation (doors/chargers), and traffic control.
"""

from __future__ import annotations

import time
import uuid
from dataclasses import dataclass, field
from enum import Enum
from typing import Any, Dict, List, Optional, Tuple


class CellType(str, Enum):
    EMPTY = "empty"                # Normal drivable floor
    WALL = "wall"                  # Static structural wall / pillar
    RACK = "rack"                  # High-density storage rack (pickup/dropoff adjacent or under)
    INBOUND = "inbound"            # Inbound receiving dock
    OUTBOUND = "outbound"          # Outbound shipping dock
    WORKSTATION = "workstation"    # Picking / manufacturing workstation
    CHARGER = "charger"            # Automated inductive charging bay
    PARKING = "parking"            # Idle parking / standby buffer spot
    SLOW_ZONE = "slow_zone"        # Speed-limited safety zone (pedestrian crossing / curve)
    NO_GO = "no_go"                # Restricted / maintenance no-go zone
    DOOR = "door"                  # Automated fire / airlock door (PLC integrated)
    TEMP_OBSTACLE = "temp_obstacle"  # Dynamic obstacle (dropped pallet / pedestrian)


class Direction(str, Enum):
    NONE = "none"
    N = "N"  # y - 1
    S = "S"  # y + 1
    E = "E"  # x + 1
    W = "W"  # x - 1


class VehicleType(str, Enum):
    LATENT = "latent"        # 潜伏顶升式 AGV (1000kg)
    FORKLIFT = "forklift"    # 无人叉车 AMR (2000kg)
    HEAVY = "heavy"          # 重载背负式 AGV (3000kg)
    SORTING = "sorting"      # 高速分拣 AMR (300kg)


VEHICLE_SPECS: Dict[VehicleType, Dict[str, Any]] = {
    VehicleType.LATENT: {
        "label": "潜伏顶升 AGV",
        "code": "LTF",
        "max_speed": 2.2,        # cells/sec
        "max_load_kg": 1000,
        "battery_drain_move": 0.22,
        "battery_drain_idle": 0.02,
        "charge_rate": 4.8,      # % per sim-sec
        "load_time": 1.6,        # seconds
        "color": "#06b6d4",      # Cyan
    },
    VehicleType.FORKLIFT: {
        "label": "无人叉车 AMR",
        "code": "FKL",
        "max_speed": 1.65,
        "max_load_kg": 2000,
        "battery_drain_move": 0.30,
        "battery_drain_idle": 0.03,
        "charge_rate": 4.2,
        "load_time": 2.2,
        "color": "#f59e0b",      # Amber
    },
    VehicleType.HEAVY: {
        "label": "重载背负 AGV",
        "code": "HVY",
        "max_speed": 1.3,
        "max_load_kg": 3000,
        "battery_drain_move": 0.36,
        "battery_drain_idle": 0.03,
        "charge_rate": 3.8,
        "load_time": 2.5,
        "color": "#8b5cf6",      # Violet
    },
    VehicleType.SORTING: {
        "label": "高速分拣 AMR",
        "code": "SRT",
        "max_speed": 2.8,
        "max_load_kg": 300,
        "battery_drain_move": 0.20,
        "battery_drain_idle": 0.02,
        "charge_rate": 5.5,
        "load_time": 1.0,
        "color": "#10b981",      # Emerald
    },
}


class AGVState(str, Enum):
    IDLE = "idle"
    MOVING_TO_PICKUP = "moving_to_pickup"
    LOADING = "loading"
    MOVING_TO_DROPOFF = "moving_to_dropoff"
    UNLOADING = "unloading"
    MOVING_TO_CHARGE = "moving_to_charge"
    CHARGING = "charging"
    RETURNING_PARKING = "returning_parking"
    MANUAL_MOVE = "manual_move"
    YIELDING = "yielding"
    WAITING_TRAFFIC = "waiting_traffic"
    PAUSED = "paused"
    FAULT = "fault"


class FaultType(str, Enum):
    NONE = "none"
    LIDAR_OBSTACLE = "lidar_obstacle"
    MOTOR_FAULT = "motor_fault"
    COMM_TIMEOUT = "comm_timeout"
    BATTERY_CRITICAL = "battery_critical"


FAULT_LABELS: Dict[FaultType, str] = {
    FaultType.NONE: "正常",
    FaultType.LIDAR_OBSTACLE: "激光雷达安全避障急停",
    FaultType.MOTOR_FAULT: "驱动轮伺服电机故障",
    FaultType.COMM_TIMEOUT: "无线通信心跳超时",
    FaultType.BATTERY_CRITICAL: "电池过放临界保护",
}


class TaskStatus(str, Enum):
    PENDING = "pending"
    ASSIGNED = "assigned"
    PICKING = "picking"
    CARRYING = "carrying"
    UNLOADING = "unloading"
    COMPLETED = "completed"
    CANCELLED = "cancelled"


class TaskPriority(int, Enum):
    LOW = 1
    NORMAL = 2
    HIGH = 3
    URGENT = 4


class AlgorithmType(str, Enum):
    WHCA_STAR = "whca_star"          # 时空窗预约 A* (Time-Space Reservation A*)
    PIBT = "pibt"                    # 优先级继承回溯 (Priority Inheritance with Backtracking)
    TRAFFIC_LOCK_A = "traffic_lock"  # 优先级 A* + 动态路权锁 + 死锁解除


class DispatchStrategy(str, Enum):
    OPTIMAL_COST = "optimal_cost"    # 多因子综合代价矩阵匹配
    NEAREST_IDLE = "nearest_idle"    # 最近空闲优先
    BATTERY_BALANCED = "battery_balanced"  # 电量均衡与负载优先


@dataclass
class MapCell:
    x: int
    y: int
    cell_type: CellType = CellType.EMPTY
    one_way: Direction = Direction.NONE
    label: str = ""
    zone: str = ""
    speed_limit: float = 1.0  # Multiplier (0.5 in slow zones)

    def is_walkable(self, allow_rack: bool = False) -> bool:
        if self.cell_type in (CellType.WALL, CellType.NO_GO, CellType.TEMP_OBSTACLE):
            return False
        if self.cell_type == CellType.RACK and not allow_rack:
            return False
        return True

    def to_dict(self) -> Dict[str, Any]:
        return {
            "x": self.x,
            "y": self.y,
            "type": self.cell_type.value,
            "one_way": self.one_way.value,
            "label": self.label,
            "zone": self.zone,
            "speed_limit": self.speed_limit,
        }


@dataclass
class PeripheralDoor:
    door_id: str
    x: int
    y: int
    label: str
    is_open: bool = False
    open_progress: float = 0.0  # 0.0 closed -> 1.0 open
    triggered_by: Optional[str] = None
    open_count: int = 0

    def to_dict(self) -> Dict[str, Any]:
        return {
            "door_id": self.door_id,
            "x": self.x,
            "y": self.y,
            "label": self.label,
            "is_open": self.is_open,
            "open_progress": round(self.open_progress, 2),
            "triggered_by": self.triggered_by,
            "open_count": self.open_count,
        }


@dataclass
class ChargingStation:
    station_id: str
    x: int
    y: int
    label: str
    occupied_by: Optional[str] = None
    reserved_by: Optional[str] = None
    power_kw: float = 0.0
    total_kwh: float = 0.0

    def to_dict(self) -> Dict[str, Any]:
        return {
            "station_id": self.station_id,
            "x": self.x,
            "y": self.y,
            "label": self.label,
            "occupied_by": self.occupied_by,
            "reserved_by": self.reserved_by,
            "power_kw": round(self.power_kw, 2),
            "total_kwh": round(self.total_kwh, 2),
        }


@dataclass
class CargoItem:
    cargo_id: str
    sku: str
    weight_kg: int
    cargo_type: str = "pallet"  # pallet, bin, chassis, parcel
    color: str = "#38bdf8"

    def to_dict(self) -> Dict[str, Any]:
        return {
            "cargo_id": self.cargo_id,
            "sku": self.sku,
            "weight_kg": self.weight_kg,
            "cargo_type": self.cargo_type,
            "color": self.color,
        }


@dataclass
class TransportTask:
    task_id: str
    pickup: Tuple[int, int]
    dropoff: Tuple[int, int]
    pickup_label: str = ""
    dropoff_label: str = ""
    priority: TaskPriority = TaskPriority.NORMAL
    status: TaskStatus = TaskStatus.PENDING
    required_vehicle: Optional[VehicleType] = None
    assigned_agv: Optional[str] = None
    cargo: Optional[CargoItem] = None
    created_at: float = field(default_factory=time.time)
    assigned_at: Optional[float] = None
    started_at: Optional[float] = None
    completed_at: Optional[float] = None
    source_system: str = "WMS"  # WMS / MES / VDA5050 / MANUAL

    def to_dict(self) -> Dict[str, Any]:
        return {
            "task_id": self.task_id,
            "pickup": list(self.pickup),
            "dropoff": list(self.dropoff),
            "pickup_label": self.pickup_label or f"({self.pickup[0]},{self.pickup[1]})",
            "dropoff_label": self.dropoff_label or f"({self.dropoff[0]},{self.dropoff[1]})",
            "priority": self.priority.value,
            "priority_name": self.priority.name,
            "status": self.status.value,
            "required_vehicle": self.required_vehicle.value if self.required_vehicle else None,
            "assigned_agv": self.assigned_agv,
            "cargo": self.cargo.to_dict() if self.cargo else None,
            "created_at": self.created_at,
            "assigned_at": self.assigned_at,
            "completed_at": self.completed_at,
            "source_system": self.source_system,
            "elapsed_sec": round((self.completed_at or time.time()) - self.created_at, 1),
        }


@dataclass
class AGV:
    agv_id: str
    name: str
    vehicle_type: VehicleType
    grid_x: int
    grid_y: int
    x: float = 0.0
    y: float = 0.0
    heading: float = 0.0  # radians: 0=East, pi/2=South, pi=West, -pi/2=North
    speed: float = 0.0
    battery: float = 95.0
    state: AGVState = AGVState.IDLE
    previous_state: AGVState = AGVState.IDLE
    fault: FaultType = FaultType.NONE
    current_task_id: Optional[str] = None
    carrying_cargo: Optional[CargoItem] = None
    target: Optional[Tuple[int, int]] = None
    path: List[Tuple[int, int]] = field(default_factory=list)
    trail: List[Tuple[float, float]] = field(default_factory=list)
    action_progress: float = 0.0   # 0..1 for loading / unloading
    action_duration: float = 1.5
    wait_ticks: int = 0
    total_wait_time: float = 0.0
    total_distance: float = 0.0
    tasks_completed: int = 0
    step_from: Optional[Tuple[int, int]] = None
    step_to: Optional[Tuple[int, int]] = None
    step_progress: float = 1.0
    last_cell: Optional[Tuple[int, int]] = None
    yield_hold: int = 0
    locked_cells: List[Tuple[int, int]] = field(default_factory=list)
    blocked_by: Optional[str] = None
    charger_id: Optional[str] = None
    header_seq: int = 0
    last_replan_ms: float = 0.0

    def __post_init__(self) -> None:
        self.x = float(self.grid_x)
        self.y = float(self.grid_y)

    @property
    def spec(self) -> Dict[str, Any]:
        return VEHICLE_SPECS[self.vehicle_type]

    @property
    def max_speed(self) -> float:
        return float(self.spec["max_speed"])

    @property
    def max_load_kg(self) -> int:
        return int(self.spec["max_load_kg"])

    @property
    def is_available_for_task(self) -> bool:
        return (
            self.fault == FaultType.NONE
            and self.state in (AGVState.IDLE, AGVState.RETURNING_PARKING)
            and self.current_task_id is None
            and self.battery > 22.0
        )

    def to_dict(self) -> Dict[str, Any]:
        return {
            "agv_id": self.agv_id,
            "name": self.name,
            "vehicle_type": self.vehicle_type.value,
            "vehicle_label": self.spec["label"],
            "color": self.spec["color"],
            "grid_x": self.grid_x,
            "grid_y": self.grid_y,
            "x": round(self.x, 3),
            "y": round(self.y, 3),
            "heading": round(self.heading, 3),
            "speed": round(self.speed, 2),
            "max_speed": self.max_speed,
            "max_load_kg": self.max_load_kg,
            "battery": round(self.battery, 1),
            "state": self.state.value,
            "fault": self.fault.value,
            "fault_label": FAULT_LABELS[self.fault],
            "current_task_id": self.current_task_id,
            "carrying_cargo": self.carrying_cargo.to_dict() if self.carrying_cargo else None,
            "target": list(self.target) if self.target else None,
            "path": [list(p) for p in self.path[:30]],
            "trail": [[round(p[0], 2), round(p[1], 2)] for p in self.trail[-24:]],
            "action_progress": round(self.action_progress, 2),
            "wait_ticks": self.wait_ticks,
            "total_wait_time": round(self.total_wait_time, 1),
            "total_distance": round(self.total_distance, 1),
            "tasks_completed": self.tasks_completed,
            "locked_cells": [list(c) for c in self.locked_cells],
            "blocked_by": self.blocked_by,
            "charger_id": self.charger_id,
        }

    def to_vda5050_state(self, map_id: str) -> Dict[str, Any]:
        """Serialize live robot telemetry into VDA 5050 v2.0 standard state message."""
        self.header_seq += 1
        operating_mode = "AUTOMATIC"
        if self.state == AGVState.PAUSED:
            operating_mode = "MANUAL"
        elif self.state == AGVState.FAULT:
            operating_mode = "SERVICE"
        return {
            "headerId": self.header_seq,
            "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S.000Z", time.gmtime()),
            "version": "2.0.0",
            "manufacturer": "AetherRobotics",
            "serialNumber": self.agv_id,
            "orderId": self.current_task_id or "",
            "orderUpdateId": 0,
            "driving": self.speed > 0.05,
            "paused": self.state == AGVState.PAUSED,
            "operatingMode": operating_mode,
            "agvPosition": {
                "x": round(self.x * 1.5, 3),  # 1 cell = 1.5 meters
                "y": round(self.y * 1.5, 3),
                "theta": round(self.heading, 4),
                "mapId": map_id,
                "positionInitialized": True,
                "localizationScore": 0.992,
            },
            "velocity": {
                "vx": round(self.speed * 1.5, 3),
                "vy": 0.0,
                "omega": 0.0,
            },
            "loads": [
                {
                    "loadId": self.carrying_cargo.cargo_id,
                    "loadType": self.carrying_cargo.cargo_type,
                    "weight": self.carrying_cargo.weight_kg,
                }
            ]
            if self.carrying_cargo
            else [],
            "batteryState": {
                "batteryCharge": round(self.battery, 1),
                "batteryVoltage": round(46.0 + (self.battery / 100.0) * 8.4, 2),
                "charging": self.state == AGVState.CHARGING,
                "reach": int(self.battery * 120),
            },
            "safetyState": {
                "eStop": "AUTOACK" if self.fault == FaultType.LIDAR_OBSTACLE else "NONE",
                "fieldViolation": self.fault == FaultType.LIDAR_OBSTACLE,
            },
            "errors": (
                [
                    {
                        "errorType": self.fault.value.upper(),
                        "errorLevel": "FATAL",
                        "errorDescription": FAULT_LABELS[self.fault],
                    }
                ]
                if self.fault != FaultType.NONE
                else []
            ),
        }


@dataclass
class SystemEvent:
    event_id: str = field(default_factory=lambda: uuid.uuid4().hex[:8])
    timestamp: float = field(default_factory=time.time)
    level: str = "info"     # info, success, warning, error, traffic
    category: str = "SYSTEM"  # DISPATCH, TRAFFIC, DEADLOCK, CHARGE, FAULT, DOOR, MAP, VDA5050
    message: str = ""
    agv_id: Optional[str] = None
    task_id: Optional[str] = None

    def to_dict(self) -> Dict[str, Any]:
        return {
            "event_id": self.event_id,
            "timestamp": self.timestamp,
            "time_str": time.strftime("%H:%M:%S", time.localtime(self.timestamp)),
            "level": self.level,
            "category": self.category,
            "message": self.message,
            "agv_id": self.agv_id,
            "task_id": self.task_id,
        }

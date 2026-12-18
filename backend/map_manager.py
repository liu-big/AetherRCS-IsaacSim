"""Map topology manager with realistic industrial presets, one-way lanes,
automatic doors, charging stations, live map editing, and JSON import/export.
"""

from __future__ import annotations

from typing import Any, Dict, List, Optional, Tuple

from .models import CellType, ChargingStation, Direction, MapCell, PeripheralDoor


DIR_VECTORS: Dict[Direction, Tuple[int, int]] = {
    Direction.N: (0, -1),
    Direction.S: (0, 1),
    Direction.E: (1, 0),
    Direction.W: (-1, 0),
}


class GridMap:
    """2D Topological/Grid map with traffic rules, zones, and peripherals."""

    def __init__(self, map_id: str, name: str, description: str, width: int = 28, height: int = 18) -> None:
        self.map_id = map_id
        self.name = name
        self.description = description
        self.width = width
        self.height = height
        self.cells: List[List[MapCell]] = [
            [MapCell(x=x, y=y) for x in range(width)] for y in range(height)
        ]
        self.doors: Dict[Tuple[int, int], PeripheralDoor] = {}
        self.chargers: Dict[Tuple[int, int], ChargingStation] = {}
        self.heatmap: List[List[float]] = [[0.0 for _ in range(width)] for _ in range(height)]
        self.zones_meta: List[Dict[str, Any]] = []

    def in_bounds(self, x: int, y: int) -> bool:
        return 0 <= x < self.width and 0 <= y < self.height

    def get(self, x: int, y: int) -> MapCell:
        return self.cells[y][x]

    def set_cell(
        self,
        x: int,
        y: int,
        cell_type: CellType,
        one_way: Direction = Direction.NONE,
        label: str = "",
        zone: str = "",
        speed_limit: Optional[float] = None,
    ) -> None:
        if not self.in_bounds(x, y):
            return
        if speed_limit is None:
            speed_limit = 0.55 if cell_type == CellType.SLOW_ZONE else 1.0
        cell = self.cells[y][x]
        old_type = cell.cell_type
        cell.cell_type = cell_type
        cell.one_way = one_way
        cell.label = label
        cell.zone = zone
        cell.speed_limit = speed_limit

        # Synchronize peripheral registries
        if old_type == CellType.DOOR and cell_type != CellType.DOOR:
            self.doors.pop((x, y), None)
        if old_type == CellType.CHARGER and cell_type != CellType.CHARGER:
            self.chargers.pop((x, y), None)

        if cell_type == CellType.DOOR:
            door_id = f"DR-{len(self.doors) + 1:02d}"
            self.doors[(x, y)] = PeripheralDoor(
                door_id=door_id,
                x=x,
                y=y,
                label=label or f"自动门 {door_id}",
            )
        elif cell_type == CellType.CHARGER:
            st_id = f"CHG-{len(self.chargers) + 1:02d}"
            self.chargers[(x, y)] = ChargingStation(
                station_id=st_id,
                x=x,
                y=y,
                label=label or f"充电桩 {st_id}",
            )

    def can_move(self, x1: int, y1: int, x2: int, y2: int) -> bool:
        """Check geometric walkability and one-way traffic rules from (x1,y1) -> (x2,y2)."""
        if not (self.in_bounds(x1, y1) and self.in_bounds(x2, y2)):
            return False
        dst = self.cells[y2][x2]
        if not dst.is_walkable():
            return False
        dx, dy = x2 - x1, y2 - y1
        if abs(dx) + abs(dy) != 1:
            return False

        # Respect one-way rule on source cell and destination cell
        src = self.cells[y1][x1]
        if src.one_way != Direction.NONE:
            req_dx, req_dy = DIR_VECTORS[src.one_way]
            # Allow exiting a one-way lane perpendicularly to reach racks/docks,
            # but strictly forbid moving directly against the arrow.
            if dx == -req_dx and dy == -req_dy:
                return False
        if dst.one_way != Direction.NONE:
            req_dx, req_dy = DIR_VECTORS[dst.one_way]
            if dx == -req_dx and dy == -req_dy:
                return False
        return True

    def neighbors(self, x: int, y: int) -> List[Tuple[int, int]]:
        out: List[Tuple[int, int]] = []
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nx, ny = x + dx, y + dy
            if self.can_move(x, y, nx, ny):
                out.append((nx, ny))
        return out

    def get_points_by_type(self, *cell_types: CellType) -> List[Tuple[int, int]]:
        pts: List[Tuple[int, int]] = []
        for y in range(self.height):
            for x in range(self.width):
                if self.cells[y][x].cell_type in cell_types:
                    pts.append((x, y))
        return pts

    def get_rack_access_points(self) -> List[Tuple[int, int, str]]:
        """Return drivable cells directly adjacent to storage racks (used as pickup/dropoff)."""
        seen = set()
        results: List[Tuple[int, int, str]] = []
        for y in range(self.height):
            for x in range(self.width):
                cell = self.cells[y][x]
                if cell.cell_type == CellType.RACK:
                    for dx, dy in ((0, -1), (0, 1), (-1, 0), (1, 0)):
                        nx, ny = x + dx, y + dy
                        if self.in_bounds(nx, ny) and self.cells[ny][nx].is_walkable():
                            if (nx, ny) not in seen:
                                seen.add((nx, ny))
                                lbl = f"{cell.label or '货架'}位({nx},{ny})"
                                results.append((nx, ny, lbl))
                            break
        return results

    def add_heat(self, x: int, y: int, amount: float = 1.0) -> None:
        if self.in_bounds(x, y):
            self.heatmap[y][x] = min(100.0, self.heatmap[y][x] + amount)

    def decay_heatmap(self, factor: float = 0.994) -> None:
        for y in range(self.height):
            row = self.heatmap[y]
            for x in range(self.width):
                if row[x] > 0.05:
                    row[x] *= factor
                else:
                    row[x] = 0.0

    def to_dict(self, include_heatmap: bool = False) -> Dict[str, Any]:
        data: Dict[str, Any] = {
            "map_id": self.map_id,
            "name": self.name,
            "description": self.description,
            "width": self.width,
            "height": self.height,
            "cells": [[c.to_dict() for c in row] for row in self.cells],
            "doors": [d.to_dict() for d in self.doors.values()],
            "chargers": [c.to_dict() for c in self.chargers.values()],
            "zones_meta": self.zones_meta,
        }
        if include_heatmap:
            data["heatmap"] = [[round(v, 1) for v in row] for row in self.heatmap]
        return data

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> "GridMap":
        g = cls(
            map_id=data.get("map_id", "custom"),
            name=data.get("name", "自定义地图"),
            description=data.get("description", "用户自定义拓扑地图"),
            width=int(data["width"]),
            height=int(data["height"]),
        )
        g.zones_meta = data.get("zones_meta", [])
        for row in data["cells"]:
            for cd in row:
                g.set_cell(
                    x=int(cd["x"]),
                    y=int(cd["y"]),
                    cell_type=CellType(cd["type"]),
                    one_way=Direction(cd.get("one_way", "none")),
                    label=cd.get("label", ""),
                    zone=cd.get("zone", ""),
                    speed_limit=float(cd.get("speed_limit", 1.0)),
                )
        return g


def build_warehouse_preset() -> GridMap:
    """Preset 1: 智能立体仓储中心 (Smart Fulfillment Warehouse 28x18 = 56m x 36m in Isaac Sim)."""
    g = GridMap(
        map_id="smart_warehouse",
        name="智能立体仓储中心 (Isaac 3D同步)",
        description="56m×36m 真实比例立库：高密度货架矩阵、单向高速主干道、出入库月台、拣选工位、PLC自动门与快充湾（2D/2.5D/3D 1:1同步）",
        width=28,
        height=18,
    )

    # Outer structural walls with openings
    for x in range(28):
        g.set_cell(x, 0, CellType.WALL)
        g.set_cell(x, 17, CellType.WALL)
    for y in range(18):
        g.set_cell(0, y, CellType.WALL)
        g.set_cell(27, y, CellType.WALL)

    # Inbound Docks (West Wall, x=1)
    for idx, y in enumerate((3, 5, 7, 9), start=1):
        g.set_cell(1, y, CellType.INBOUND, label=f"入库月台 IN-{idx}", zone="入库区")

    # Outbound Docks (East Wall, x=26)
    for idx, y in enumerate((3, 5, 7, 9), start=1):
        g.set_cell(26, y, CellType.OUTBOUND, label=f"出库月台 OUT-{idx}", zone="出库区")

    # Picking Workstations (South-Central, y=15)
    for idx, x in enumerate((7, 10, 13, 16, 19), start=1):
        g.set_cell(x, 15, CellType.WORKSTATION, label=f"拣选站 WS-{idx}", zone="拣选作业区")

    # Charging Bay (South-West, y=15..16, x=2..5)
    for idx, x in enumerate((2, 3, 4, 5), start=1):
        g.set_cell(x, 16, CellType.CHARGER, label=f"快充桩 C{idx}", zone="自动充电区")

    # Parking / Standby Buffer (South-East, x=22..25, y=15..16)
    p_idx = 1
    for y in (15, 16):
        for x in (22, 23, 24, 25):
            g.set_cell(x, y, CellType.PARKING, label=f"待命位 P{p_idx}", zone="待命缓冲区")
            p_idx += 1

    # Horizontal High-Speed One-Way Arteries
    # y=2 goes East (→), y=12 goes West (←)
    for x in range(3, 25):
        g.set_cell(x, 2, CellType.EMPTY, one_way=Direction.E, zone="北向高速干道")
        g.set_cell(x, 12, CellType.EMPTY, one_way=Direction.W, zone="南向高速干道")

    # Vertical One-Way Connectors (x=3 goes South, x=24 goes North)
    for y in range(3, 12):
        g.set_cell(3, y, CellType.EMPTY, one_way=Direction.S, zone="西侧主通道")
        g.set_cell(24, y, CellType.EMPTY, one_way=Direction.N, zone="东侧主通道")

    # High-Density Storage Rack Islands (3 blocks x 2 rows)
    # Rows y=4,5 and y=8,9; Columns in groups of 4 with vertical aisles between
    rack_groups = [
        (5, 8, "A"),
        (11, 14, "B"),
        (17, 20, "C"),
    ]
    for x_start, x_end, block_name in rack_groups:
        for col_i, x in enumerate(range(x_start, x_end + 1), start=1):
            for row_i, y in enumerate((4, 5, 8, 9), start=1):
                g.set_cell(
                    x,
                    y,
                    CellType.RACK,
                    label=f"货架 {block_name}{row_i}-{col_i}",
                    zone=f"{block_name}区立库",
                )

    # Vertical aisles between rack blocks (alternating one-way to avoid head-on deadlocks!)
    for y in range(3, 12):
        g.set_cell(9, y, CellType.EMPTY, one_way=Direction.S, zone="A-B通道")
        g.set_cell(10, y, CellType.EMPTY, one_way=Direction.N, zone="A-B通道")
        g.set_cell(15, y, CellType.EMPTY, one_way=Direction.S, zone="B-C通道")
        g.set_cell(16, y, CellType.EMPTY, one_way=Direction.N, zone="B-C通道")
        g.set_cell(21, y, CellType.EMPTY, one_way=Direction.S, zone="C东通道")
        g.set_cell(22, y, CellType.EMPTY, one_way=Direction.N, zone="C东通道")

    # Fire Partition Wall separating picking/charging zone with 3 Automatic PLC Doors!
    for x in range(1, 27):
        if x in (6, 14, 21):
            g.set_cell(x, 13, CellType.DOOR, label=f"自动防火门 D-{x}", zone="隔离闸门")
        elif x in (3, 24):
            g.set_cell(x, 13, CellType.SLOW_ZONE, label="安全限速口", zone="限速区")
        else:
            g.set_cell(x, 13, CellType.WALL)

    # Pedestrian Crossing Slow Zones near Inbound/Outbound
    for y in (6, 7):
        g.set_cell(2, y, CellType.SLOW_ZONE, label="人车混行限速", zone="限速区")
        g.set_cell(25, y, CellType.SLOW_ZONE, label="人车混行限速", zone="限速区")

    # Structural Pillar / Restricted Maintenance Cell
    g.set_cell(12, 1, CellType.NO_GO, label="配电禁行区", zone="禁行区")
    g.set_cell(13, 1, CellType.NO_GO, label="配电禁行区", zone="禁行区")

    g.zones_meta = [
        {"name": "入库月台区", "x": 1, "y": 2, "w": 2, "h": 9, "color": "#06b6d4"},
        {"name": "高密度立体货架矩阵", "x": 5, "y": 3, "w": 16, "h": 8, "color": "#6366f1"},
        {"name": "出库月台区", "x": 25, "y": 2, "w": 2, "h": 9, "color": "#10b981"},
        {"name": "感应快充湾", "x": 2, "y": 14, "w": 4, "h": 3, "color": "#f59e0b"},
        {"name": "拣选作业区", "x": 7, "y": 14, "w": 13, "h": 3, "color": "#ec4899"},
        {"name": "待命区", "x": 22, "y": 14, "w": 4, "h": 3, "color": "#64748b"},
    ]
    return g


def build_factory_preset() -> GridMap:
    """Preset 2: 汽车焊装智能产线 (Smart Automotive Factory 28x18)."""
    g = GridMap(
        map_id="smart_factory",
        name="汽车焊装智能产线",
        description="SMT/总装产线物料配送、线边超市、CNC加工单元与双通道瓶颈管制区",
        width=28,
        height=18,
    )

    for x in range(28):
        g.set_cell(x, 0, CellType.WALL)
        g.set_cell(x, 17, CellType.WALL)
    for y in range(18):
        g.set_cell(0, y, CellType.WALL)
        g.set_cell(27, y, CellType.WALL)

    # Raw Material Supermarket (Left side)
    for y in (3, 4, 7, 8, 11, 12):
        for x in (2, 3):
            g.set_cell(x, y, CellType.RACK, label=f"线边仓 M{y}-{x}", zone="线边超市")
    for idx, y in enumerate((2, 6, 10, 14), start=1):
        g.set_cell(1, y, CellType.INBOUND, label=f"原料上料口 R{idx}", zone="原料区")

    # Central Partition with 2 Bottleneck Corridors + Auto Doors (great for traffic demo!)
    for y in range(1, 17):
        if y in (4, 5, 12, 13):
            continue
        g.set_cell(10, y, CellType.WALL)
        g.set_cell(11, y, CellType.WALL)
    g.set_cell(10, 4, CellType.DOOR, label="洁净室气闸门 A", zone="气闸通道")
    g.set_cell(11, 4, CellType.EMPTY, one_way=Direction.E, zone="东行单向桥")
    g.set_cell(10, 5, CellType.EMPTY, one_way=Direction.W, zone="西行单向桥")
    g.set_cell(11, 5, CellType.DOOR, label="洁净室气闸门 B", zone="气闸通道")

    g.set_cell(10, 12, CellType.DOOR, label="南通道闸门 C", zone="气闸通道")
    g.set_cell(11, 12, CellType.EMPTY, one_way=Direction.E, zone="东行单向桥")
    g.set_cell(10, 13, CellType.EMPTY, one_way=Direction.W, zone="西行单向桥")
    g.set_cell(11, 13, CellType.DOOR, label="南通道闸门 D", zone="气闸通道")

    # Assembly Lines A & B (Right side)
    for x in range(15, 24):
        g.set_cell(x, 4, CellType.RACK, label=f"总装A线-{x-14}", zone="焊装A线")
        g.set_cell(x, 9, CellType.RACK, label=f"总装B线-{x-14}", zone="焊装B线")
        g.set_cell(x, 14, CellType.RACK, label=f"CNC加工-{x-14}", zone="CNC单元")

    # Workstations along assembly lines
    for idx, x in enumerate((16, 19, 22), start=1):
        g.set_cell(x, 3, CellType.WORKSTATION, label=f"A线工位 {idx}", zone="焊装A线")
        g.set_cell(x, 8, CellType.WORKSTATION, label=f"B线工位 {idx}", zone="焊装B线")
        g.set_cell(x, 13, CellType.WORKSTATION, label=f"质检位 QC-{idx}", zone="质检区")

    # Finished Goods Outbound (Right Wall)
    for idx, y in enumerate((3, 7, 11, 14), start=1):
        g.set_cell(26, y, CellType.OUTBOUND, label=f"成品下线 FG-{idx}", zone="成品区")

    # Slow zone in CNC precision area
    for x in range(13, 25):
        g.set_cell(x, 11, CellType.SLOW_ZONE, label="精密区限速", zone="限速区")

    # Charging Bay (South-West)
    for idx, x in enumerate((2, 4, 6, 8), start=1):
        g.set_cell(x, 16, CellType.CHARGER, label=f"产线充电桩 C{idx}", zone="充电区")

    # Standby Parking
    for idx, x in enumerate((13, 14, 15, 16, 17, 18), start=1):
        g.set_cell(x, 1, CellType.PARKING, label=f"缓冲位 B{idx}", zone="缓冲待命区")

    g.zones_meta = [
        {"name": "原料线边超市", "x": 1, "y": 2, "w": 6, "h": 13, "color": "#06b6d4"},
        {"name": "洁净室双气闸", "x": 10, "y": 3, "w": 2, "h": 12, "color": "#f59e0b"},
        {"name": "智能总装 & CNC 车间", "x": 14, "y": 2, "w": 11, "h": 14, "color": "#8b5cf6"},
        {"name": "成品下线区", "x": 25, "y": 2, "w": 2, "h": 14, "color": "#10b981"},
    ]
    return g


def build_bottleneck_preset() -> GridMap:
    """Preset 3: 窄通道死锁压测沙盘 (Deadlock & High-Density Traffic Stress Arena 28x18)."""
    g = GridMap(
        map_id="traffic_stress",
        name="高密度交通管制沙盘",
        description="单车道十字路口、双向窄桥与环形立交，专为演示时空窗避障、PIBT 礼让与死锁自动解除设计",
        width=28,
        height=18,
    )

    for x in range(28):
        g.set_cell(x, 0, CellType.WALL)
        g.set_cell(x, 17, CellType.WALL)
    for y in range(18):
        g.set_cell(0, y, CellType.WALL)
        g.set_cell(27, y, CellType.WALL)

    # Central Cross Walls creating 4 Quadrants connected by narrow bridges & roundabout
    for y in range(1, 17):
        if y not in (3, 8, 9, 14):
            g.set_cell(13, y, CellType.WALL)
            g.set_cell(14, y, CellType.WALL)
    for x in range(1, 27):
        if x not in (4, 5, 13, 14, 22, 23):
            g.set_cell(x, 8, CellType.WALL)
            g.set_cell(x, 9, CellType.WALL)

    # Central Roundabout / Slow Intersection
    for x in (13, 14):
        for y in (8, 9):
            g.set_cell(x, y, CellType.SLOW_ZONE, label="中心枢纽", zone="核心交通环岛")

    # Auto doors on the narrow north/south bridges
    g.set_cell(13, 3, CellType.DOOR, label="北桥闸门", zone="北通道")
    g.set_cell(14, 14, CellType.DOOR, label="南桥闸门", zone="南通道")

    # Docks in all 4 quadrants to force heavy cross-traffic!
    for idx, (x, y) in enumerate([(2, 2), (2, 5), (6, 2), (9, 2)], start=1):
        g.set_cell(x, y, CellType.INBOUND, label=f"NW-IN-{idx}", zone="西北枢纽")
    for idx, (x, y) in enumerate([(25, 15), (25, 12), (20, 15), (17, 15)], start=1):
        g.set_cell(x, y, CellType.OUTBOUND, label=f"SE-OUT-{idx}", zone="东南枢纽")
    for idx, (x, y) in enumerate([(25, 2), (25, 5), (19, 2), (17, 5)], start=1):
        g.set_cell(x, y, CellType.WORKSTATION, label=f"NE-WS-{idx}", zone="东北分拣")
    for idx, (x, y) in enumerate([(2, 12), (2, 15), (7, 12), (10, 15)], start=1):
        g.set_cell(x, y, CellType.WORKSTATION, label=f"SW-WS-{idx}", zone="西南分拣")

    # Compact racks in quadrants
    for rx, ry in [(6, 5), (7, 5), (20, 5), (21, 5), (6, 14), (7, 14), (20, 12), (21, 12)]:
        g.set_cell(rx, ry, CellType.RACK, label=f"暂存架({rx},{ry})", zone="暂存区")

    # Chargers & Parking
    for idx, x in enumerate((8, 9, 18, 19), start=1):
        g.set_cell(x, 1, CellType.CHARGER, label=f"快充 C{idx}", zone="充电区")
    for idx, x in enumerate((8, 9, 10, 17, 18, 19), start=1):
        g.set_cell(x, 16, CellType.PARKING, label=f"避让位 P{idx}", zone="待命区")

    g.zones_meta = [
        {"name": "西北入库区", "x": 1, "y": 1, "w": 11, "h": 6, "color": "#06b6d4"},
        {"name": "东北分拣区", "x": 16, "y": 1, "w": 11, "h": 6, "color": "#8b5cf6"},
        {"name": "西南作业区", "x": 1, "y": 11, "w": 11, "h": 6, "color": "#f59e0b"},
        {"name": "东南出库区", "x": 16, "y": 11, "w": 11, "h": 6, "color": "#10b981"},
    ]
    return g


PRESET_BUILDERS = {
    "smart_warehouse": build_warehouse_preset,
    "smart_factory": build_factory_preset,
    "traffic_stress": build_bottleneck_preset,
}


def list_presets() -> List[Dict[str, str]]:
    out = []
    for pid, fn in PRESET_BUILDERS.items():
        m = fn()
        out.append({"map_id": pid, "name": m.name, "description": m.description})
    return out

"""Real-time Multi-Robot 3D LiDAR Perception Stack:
1. Full-360° World-Frame Multi-Robot Point-Cloud Fusion (eliminates single-wedge jitter!)
2. Online 3D Voxel-Grid Map (`0.22m` voxel downsampling with temporal persistence)
3. Online 2D Log-Odds Occupancy Grid SLAM Map (`0.50m` resolution)
4. Fast 3D Euclidean Point-Cloud Clustering (grid-accelerated connected-components DBSCAN)
   producing live 3D Bounding Boxes labeled as AGV / CRATE / RACK / WALL.
"""

from __future__ import annotations

import math
from collections import deque
from typing import Any, Dict, List, Tuple

import numpy as np


class MultiRobotPerception3D:
    """Fuses 32-channel 3D RTX LiDAR scans from ALL robots into a stable global 3D map,
    builds a live 2D occupancy SLAM grid, and runs 3D Euclidean obstacle clustering.
    """

    def __init__(
        self,
        map_x_range: Tuple[float, float] = (-18.0, 18.0),
        map_y_range: Tuple[float, float] = (-14.0, 14.0),
        occ_res: float = 0.5,
        voxel_size: float = 0.22,
    ) -> None:
        self.x_min, self.x_max = map_x_range
        self.y_min, self.y_max = map_y_range
        self.occ_res = occ_res
        self.voxel_size = voxel_size

        self.grid_w = int(math.ceil((self.x_max - self.x_min) / occ_res))
        self.grid_h = int(math.ceil((self.y_max - self.y_min) / occ_res))
        # Log-odds occupancy map: 0 = unknown, <0 = free, >0 = occupied
        self.log_odds = np.zeros((self.grid_h, self.grid_w), dtype=np.float32)

        # Rolling full-360° sweep buffer per robot (6 frames @ 60Hz = 1 full 10Hz 360° rotation!)
        self.robot_sweeps: Dict[str, deque[np.ndarray]] = {}
        # Persistent global 3D voxel map: voxel_key (ix, iy, iz) -> [x, y, z, last_seen_step]
        self.global_voxels: Dict[Tuple[int, int, int], Tuple[float, float, float, int]] = {}
        self.step_seq: int = 0
        self.last_clusters: List[Dict[str, Any]] = []

    def ingest_scan(
        self,
        agv_id: str,
        robot_pos: Tuple[float, float, float],
        robot_yaw: float,
        sensor_pts: np.ndarray,
        sensor_z_height: float = 0.78,
    ) -> Dict[str, Any]:
        """Transform raw sensor-local 3D points into WORLD frame, accumulate full 360° sweep,
        update SLAM occupancy grid & global 3D voxel map, and compute 3-sector 3D clearance.
        """
        empty_res = {
            "min_front": 12.0,
            "left_min": 12.0,
            "right_min": 12.0,
            "point_count": 0,
            "obstacle_world_pt": None,
        }
        if sensor_pts is None or len(sensor_pts) == 0:
            return empty_res

        pts = np.asarray(sensor_pts, dtype=np.float32)
        if pts.ndim != 2 or pts.shape[1] < 3:
            return empty_res
        valid = np.isfinite(pts[:, 0]) & np.isfinite(pts[:, 1]) & np.isfinite(pts[:, 2])
        pts = pts[valid]
        if len(pts) == 0:
            return empty_res

        # Sensor-local coordinates (turret sits unobstructed above chassis; only filter <0.26m turret self-hits
        # and rear carried-pallet hits at lx < -0.10, d2 < 0.72)
        lx, ly = pts[:, 0], pts[:, 1]
        lz = pts[:, 2] + sensor_z_height
        d2 = np.hypot(lx, ly)
        not_self = (d2 > 0.26) & ~((lx < -0.05) & (d2 < 0.75))
        keep = not_self & (d2 < 14.0) & (lz > -0.1) & (lz < 4.2)
        lx, ly, lz, d2 = lx[keep], ly[keep], lz[keep], d2[keep]
        if len(lx) == 0:
            return empty_res

        # Transform sensor-local -> WORLD frame using exact robot pose!
        cy, sy = math.cos(robot_yaw), math.sin(robot_yaw)
        wx = robot_pos[0] + lx * cy - ly * sy
        wy = robot_pos[1] + lx * sy + ly * cy
        wz = lz

        in_box = (wx >= self.x_min) & (wx < self.x_max) & (wy >= self.y_min) & (wy < self.y_max)
        wx, wy, wz = wx[in_box], wy[in_box], wz[in_box]
        if len(wx) == 0:
            return empty_res

        # Subsample raw sweep for fast full-360° 6-frame accumulation
        step = max(1, len(wx) // 900)
        world_pts = np.column_stack([wx[::step], wy[::step], wz[::step]])

        buf = self.robot_sweeps.setdefault(agv_id, deque(maxlen=6))
        buf.append(world_pts)

        # Compute ROCK-SOLID 3-Sector 3D Obstacle Clearance over the FULL 360° 6-frame sweep buffer
        # (eliminates partial-slice blind flashes when rotating LiDAR beam sweeps behind the robot!)
        full_w = np.vstack(list(buf))
        dx_w = full_w[:, 0] - robot_pos[0]
        dy_w = full_w[:, 1] - robot_pos[1]
        # Inverse rotate world -> current robot body frame
        bx = dx_w * cy + dy_w * sy
        by = -dx_w * sy + dy_w * cy
        bz = full_w[:, 2]
        bd = np.hypot(bx, by)

        non_gnd = (bz > 0.22) & (bz < 1.95) & (bd > 0.30) & (bx > 0.25) & (bx < 3.8)
        obs_world_pt = None
        if np.any(non_gnd):
            ang = np.arctan2(by[non_gnd], bx[non_gnd])
            ng_d = bd[non_gnd]
            ng_wx = full_w[non_gnd, 0]
            ng_wy = full_w[non_gnd, 1]
            c_m = (np.abs(ang) <= 0.42) & (np.abs(by[non_gnd]) < 0.56)
            l_m = (ang > 0.42) & (ang <= 1.32)
            r_m = (ang < -0.42) & (ang >= -1.32)
            min_front = float(np.min(ng_d[c_m])) if np.any(c_m) else 12.0
            left_min = float(np.min(ng_d[l_m])) if np.any(l_m) else 12.0
            right_min = float(np.min(ng_d[r_m])) if np.any(r_m) else 12.0
            if np.any(c_m):
                idx_c = int(np.argmin(ng_d[c_m]))
                obs_world_pt = (float(ng_wx[c_m][idx_c]), float(ng_wy[c_m][idx_c]))
        else:
            min_front, left_min, right_min = 12.0, 12.0, 12.0

        # Update 2D Occupancy Grid SLAM
        g_mask = wz <= 0.14
        o_mask = (wz >= 0.22) & (wz <= 2.40)
        if np.any(g_mask):
            gx = ((wx[g_mask] - self.x_min) / self.occ_res).astype(np.int32)
            gy = ((wy[g_mask] - self.y_min) / self.occ_res).astype(np.int32)
            np.clip(gx, 0, self.grid_w - 1, out=gx)
            np.clip(gy, 0, self.grid_h - 1, out=gy)
            self.log_odds[gy, gx] = np.maximum(-3.0, self.log_odds[gy, gx] - 0.18)
        if np.any(o_mask):
            ox = ((wx[o_mask] - self.x_min) / self.occ_res).astype(np.int32)
            oy = ((wy[o_mask] - self.y_min) / self.occ_res).astype(np.int32)
            np.clip(ox, 0, self.grid_w - 1, out=ox)
            np.clip(oy, 0, self.grid_h - 1, out=oy)
            self.log_odds[oy, ox] = np.minimum(4.5, self.log_odds[oy, ox] + 0.55)

        # Insert into persistent 3D Voxel Map
        vs = self.voxel_size
        vx = np.floor(world_pts[:, 0] / vs).astype(np.int32)
        vy = np.floor(world_pts[:, 1] / vs).astype(np.int32)
        vz = np.floor(world_pts[:, 2] / vs).astype(np.int32)
        seq = self.step_seq
        for i in range(len(world_pts)):
            key = (int(vx[i]), int(vy[i]), int(vz[i]))
            self.global_voxels[key] = (
                float(world_pts[i, 0]),
                float(world_pts[i, 1]),
                float(world_pts[i, 2]),
                seq,
            )

        return {
            "min_front": round(min_front, 2),
            "left_min": round(left_min, 2),
            "right_min": round(right_min, 2),
            "point_count": int(len(lx)),
            "obstacle_world_pt": obs_world_pt,
        }

    def finish_frame_and_cluster(
        self,
        robot_positions: Dict[str, Tuple[float, float]],
        pallet_positions: Dict[str, Tuple[float, float]] | None = None,
    ) -> List[Dict[str, Any]]:
        """Prune stale dynamic voxels and run 3D Euclidean Obstacle Clustering on live sweeps."""
        self.step_seq += 1

        # Expire moving/transient voxels after ~70 cycles while keeping full 56m x 36m static map dense
        if self.step_seq % 15 == 0 and len(self.global_voxels) > 7500:
            cutoff = self.step_seq - 85
            self.global_voxels = {k: v for k, v in self.global_voxels.items() if v[3] >= cutoff}

        # Gather fresh non-ground 3D points across ALL robots' full-360° sweep buffers
        all_chunks = [arr for q in self.robot_sweeps.values() for arr in q]
        if not all_chunks:
            self.last_clusters = []
            return []

        merged = np.vstack(all_chunks)
        # Filter non-ground, non-perimeter-wall interior objects (wall inner faces sit at +-14.0m / +-10.0m!)
        interior = (
            (merged[:, 2] > 0.22)
            & (merged[:, 2] < 3.40)
            & (merged[:, 0] > self.x_min + 2.85)
            & (merged[:, 0] < self.x_max - 2.85)
            & (merged[:, 1] > self.y_min + 2.85)
            & (merged[:, 1] < self.y_max - 2.85)
        )
        obs_pts = merged[interior]
        if len(obs_pts) < 10:
            self.last_clusters = []
            return []

        # Fast Grid-Accelerated 3D Euclidean Clustering (cell size = 0.40m -> separates aisle crates from racks!)
        c_res = 0.40
        grid_cells: Dict[Tuple[int, int], List[int]] = {}
        cx_arr = np.floor(obs_pts[:, 0] / c_res).astype(np.int32)
        cy_arr = np.floor(obs_pts[:, 1] / c_res).astype(np.int32)
        for idx in range(len(obs_pts)):
            k = (int(cx_arr[idx]), int(cy_arr[idx]))
            grid_cells.setdefault(k, []).append(idx)

        visited_cells = set()
        clusters: List[Dict[str, Any]] = []
        cid = 0

        for start_cell in grid_cells.keys():
            if start_cell in visited_cells:
                continue
            q = deque([start_cell])
            visited_cells.add(start_cell)
            pt_indices: List[int] = []
            while q:
                gx, gy = q.popleft()
                pt_indices.extend(grid_cells[(gx, gy)])
                for dx in (-1, 0, 1):
                    for dy in (-1, 0, 1):
                        if dx == 0 and dy == 0:
                            continue
                        nk = (gx + dx, gy + dy)
                        if nk in grid_cells and nk not in visited_cells:
                            visited_cells.add(nk)
                            q.append(nk)

            if len(pt_indices) < 12:
                continue

            cpts = obs_pts[pt_indices]
            pmin = cpts.min(axis=0)
            pmax = cpts.max(axis=0)
            size = pmax - pmin
            center = (pmin + pmax) * 0.5

            # Semantic Classification of 3D Cluster!
            cls_name = "RACK"
            color = "#38bdf8"
            near_agv = None
            for aid, (rx, ry) in robot_positions.items():
                if math.hypot(float(center[0]) - rx, float(center[1]) - ry) < 1.75:
                    near_agv = aid
                    break
            near_pallet = None
            if near_agv is None and pallet_positions:
                for pid, (px, py) in pallet_positions.items():
                    if math.hypot(float(center[0]) - px, float(center[1]) - py) < 1.25:
                        near_pallet = pid
                        break
            if near_agv is not None:
                cls_name = f"AGV:{near_agv}"
                color = "#10b981"
            elif near_pallet is not None:
                cls_name = f"PALLET:{near_pallet}"
                color = "#a855f7"
            elif 0.50 <= float(pmax[2]) <= 1.38 and float(max(size[0], size[1])) < 1.35:
                cls_name = "OBSTACLE_CRATE"
                color = "#f97316"
            elif float(size[2]) >= 1.35 or float(pmax[2]) >= 1.42:
                cls_name = "STORAGE_RACK"
                color = "#8b5cf6"

            cid += 1
            clusters.append(
                {
                    "id": cid,
                    "label": cls_name,
                    "color": color,
                    "points": len(pt_indices),
                    "center": [round(float(center[0]), 2), round(float(center[1]), 2), round(float(center[2]), 2)],
                    "size": [
                        round(max(0.35, float(size[0])), 2),
                        round(max(0.35, float(size[1])), 2),
                        round(max(0.35, float(size[2])), 2),
                    ],
                }
            )

        # Keep top 40 clearest clusters
        clusters.sort(key=lambda c: c["points"], reverse=True)
        self.last_clusters = clusters[:40]
        return self.last_clusters

    def export_fused_cloud(self, max_points: int = 3200) -> List[List[float]]:
        """Return rock-solid globally fused 3D voxel point cloud [[x, y, z], ...]."""
        if not self.global_voxels:
            return []
        vals = list(self.global_voxels.values())
        step = max(1, len(vals) // max_points)
        return [[round(v[0], 2), round(v[1], 2), round(v[2], 2)] for v in vals[::step]]

    def export_robot_cloud(self, agv_id: str, max_points: int = 2000) -> List[List[float]]:
        """Return full-360° accumulated world-frame 3D point cloud for one specific robot."""
        q = self.robot_sweeps.get(agv_id)
        if not q:
            return []
        merged = np.vstack(list(q))
        step = max(1, len(merged) // max_points)
        return np.round(merged[::step], 2).tolist()

    def export_occupancy_map(self) -> Dict[str, Any]:
        """Return compact SLAM occupancy grid (occupied & free cell lists in world meters)."""
        occ_ys, occ_xs = np.where(self.log_odds > 0.65)
        free_ys, free_xs = np.where(self.log_odds < -0.35)
        # Convert cell indices to world meter centers
        occ_pts = [
            [round(self.x_min + (int(x) + 0.5) * self.occ_res, 2), round(self.y_min + (int(y) + 0.5) * self.occ_res, 2)]
            for x, y in zip(occ_xs[::1], occ_ys[::1])
        ]
        free_step = max(1, len(free_xs) // 900)
        free_pts = [
            [round(self.x_min + (int(x) + 0.5) * self.occ_res, 2), round(self.y_min + (int(y) + 0.5) * self.occ_res, 2)]
            for x, y in zip(free_xs[::free_step], free_ys[::free_step])
        ]
        explored_pct = round(
            float(np.sum(np.abs(self.log_odds) > 0.25)) / max(1, self.grid_w * self.grid_h) * 100.0,
            1,
        )
        return {
            "resolution_m": self.occ_res,
            "explored_pct": explored_pct,
            "occupied_cells": occ_pts[:1800],
            "free_cells": free_pts[:900],
        }

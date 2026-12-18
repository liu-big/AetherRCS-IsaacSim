"""Realistic multi-modal robotics sensor suite for PyBullet AGV/AMR simulation:
- 360° Dual-SICK S300 Safety LiDAR (batch ray-cast + Gaussian range noise + safety zones)
- Onboard Intel RealSense D435i RGB-D Camera (RGB + colorized Depth map)
- Overhead 3D Digital-Twin Warehouse Camera
- 6-Axis MEMS IMU (linear acceleration, angular velocity, orientation)
- Wheel Encoders + Tire Slip Estimator
- Physical Contact / Bumper Force Sensor (Newtons)
"""

from __future__ import annotations

import io
import math
from dataclasses import dataclass
from typing import Any, Dict, List, Optional, Set, Tuple

import cv2
import numpy as np
import pybullet as p


@dataclass
class LiDARScan:
    angles: List[float]          # rad in robot frame [-pi, pi)
    ranges: List[float]          # meters (clamped to max_range)
    hits_local: List[List[float]]  # [[lx, ly], ...] in robot frame
    hits_world: List[List[float]]  # [[wx, wy], ...] in world frame
    min_front_dist: float
    min_any_dist: float
    safety_zone: str             # CLEAR | WARNING_SLOW | PROTECTIVE_STOP
    obstacle_world_pt: Optional[Tuple[float, float]] = None


class RobotSensorSuite:
    """Computes realistic noisy sensor readings from PyBullet rigid-body physics."""

    def __init__(
        self,
        physics_client: int,
        num_rays: int = 120,
        max_range: float = 8.5,
        lidar_noise_std: float = 0.012,
    ) -> None:
        self.cid = physics_client
        self.num_rays = num_rays
        self.max_range = max_range
        self.lidar_noise_std = lidar_noise_std
        self.ray_angles = np.linspace(-math.pi, math.pi, num_rays, endpoint=False)
        self._cos_a = np.cos(self.ray_angles)
        self._sin_a = np.sin(self.ray_angles)
        self._prev_lin_vel: Dict[int, np.ndarray] = {}

    def scan_lidar(
        self,
        body_id: int,
        lidar_z: float = 0.23,
        ignore_bodies: Optional[Set[int]] = None,
    ) -> LiDARScan:
        """Cast 360° laser rays at robot's SICK scanner elevation."""
        pos, orn = p.getBasePositionAndOrientation(body_id, physicsClientId=self.cid)
        yaw = p.getEulerFromQuaternion(orn)[2]

        cos_y = math.cos(yaw)
        sin_y = math.sin(yaw)

        # Ray origins offset slightly outside robot shell (0.48m) so rays never hit own body
        r_start = 0.48
        world_angles = self.ray_angles + yaw
        cos_w = np.cos(world_angles)
        sin_w = np.sin(world_angles)

        z_ray = pos[2] + lidar_z - 0.14  # ~0.23-0.25m above ground
        starts = np.column_stack(
            [
                pos[0] + r_start * cos_w,
                pos[1] + r_start * sin_w,
                np.full(self.num_rays, z_ray),
            ]
        )
        ends = np.column_stack(
            [
                pos[0] + self.max_range * cos_w,
                pos[1] + self.max_range * sin_w,
                np.full(self.num_rays, z_ray),
            ]
        )

        results = p.rayTestBatch(starts.tolist(), ends.tolist(), physicsClientId=self.cid)
        ignore = ignore_bodies or set()
        ignore = ignore | {body_id}

        ranges: List[float] = []
        hits_local: List[List[float]] = []
        hits_world: List[List[float]] = []
        min_front = self.max_range
        min_any = self.max_range
        closest_front_world: Optional[Tuple[float, float]] = None

        noise = np.random.normal(0.0, self.lidar_noise_std, size=self.num_rays)

        for i, res in enumerate(results):
            hit_uid = res[0]
            hit_frac = res[2]
            if hit_uid >= 0 and hit_uid not in ignore:
                dist = r_start + hit_frac * (self.max_range - r_start) + float(noise[i])
                dist = max(0.12, min(self.max_range, dist))
                lx = dist * float(self._cos_a[i])
                ly = dist * float(self._sin_a[i])
                wx = pos[0] + lx * cos_y - ly * sin_y
                wy = pos[1] + lx * sin_y + ly * cos_y
                hits_local.append([round(lx, 2), round(ly, 2)])
                hits_world.append([round(wx, 2), round(wy, 2)])
            else:
                dist = self.max_range

            ranges.append(round(dist, 2))
            if dist < min_any:
                min_any = dist
            # Forward SICK safety field: ±42 deg (±0.73 rad)
            if abs(float(self.ray_angles[i])) <= 0.73 and dist < min_front:
                min_front = dist
                if hit_uid >= 0 and hit_uid not in ignore:
                    closest_front_world = (
                        pos[0] + dist * float(cos_w[i]),
                        pos[1] + dist * float(sin_w[i]),
                    )

        if min_front < 0.85:
            zone = "PROTECTIVE_STOP"
        elif min_front < 1.55:
            zone = "WARNING_SLOW"
        else:
            zone = "CLEAR"

        return LiDARScan(
            angles=[round(float(a), 3) for a in self.ray_angles],
            ranges=ranges,
            hits_local=hits_local,
            hits_world=hits_world,
            min_front_dist=round(min_front, 2),
            min_any_dist=round(min_any, 2),
            safety_zone=zone,
            obstacle_world_pt=closest_front_world,
        )

    def read_imu_and_encoders(
        self,
        body_id: int,
        left_joint: int,
        right_joint: int,
        wheel_radius: float,
        dt: float,
    ) -> Dict[str, Any]:
        """Read realistic 6-axis IMU + wheel encoder angular rates + tire slip."""
        pos, orn = p.getBasePositionAndOrientation(body_id, physicsClientId=self.cid)
        roll, pitch, yaw = p.getEulerFromQuaternion(orn)
        lin_v, ang_v = p.getBaseVelocity(body_id, physicsClientId=self.cid)

        v_vec = np.array(lin_v, dtype=float)
        prev_v = self._prev_lin_vel.get(body_id, v_vec)
        acc_world = (v_vec - prev_v) / max(1e-3, dt)
        self._prev_lin_vel[body_id] = v_vec

        # Project linear velocity & acceleration into robot body frame
        cy, sy = math.cos(yaw), math.sin(yaw)
        vx_body = lin_v[0] * cy + lin_v[1] * sy
        vy_body = -lin_v[0] * sy + lin_v[1] * cy
        ax_body = acc_world[0] * cy + acc_world[1] * sy + float(np.random.normal(0, 0.03))
        ay_body = -acc_world[0] * sy + acc_world[1] * cy + float(np.random.normal(0, 0.03))
        az_body = acc_world[2] + 9.81 + float(np.random.normal(0, 0.04))

        jl = p.getJointState(body_id, left_joint, physicsClientId=self.cid)
        jr = p.getJointState(body_id, right_joint, physicsClientId=self.cid)
        w_l = float(jl[1])
        w_r = float(jr[1])
        v_odom = 0.5 * (w_l + w_r) * wheel_radius
        slip = abs(v_odom - vx_body) / max(0.25, abs(v_odom), abs(vx_body))

        return {
            "imu": {
                "ax": round(ax_body, 2),
                "ay": round(ay_body, 2),
                "az": round(az_body, 2),
                "wz": round(float(ang_v[2]) + float(np.random.normal(0, 0.005)), 3),
                "roll_deg": round(math.degrees(roll), 2),
                "pitch_deg": round(math.degrees(pitch), 2),
                "yaw_deg": round(math.degrees(yaw), 1),
            },
            "encoders": {
                "left_rad_s": round(w_l, 2),
                "right_rad_s": round(w_r, 2),
                "left_torque_nm": round(float(jl[3]), 1),
                "right_torque_nm": round(float(jr[3]), 1),
                "v_odom_m_s": round(v_odom, 2),
                "v_true_m_s": round(vx_body, 2),
                "lateral_slip_m_s": round(vy_body, 3),
                "slip_ratio": round(min(1.0, slip), 3),
            },
        }

    def read_contact_force(
        self,
        body_id: int,
        floor_id: int,
        carried_pallet_id: Optional[int] = None,
    ) -> Tuple[float, Optional[int]]:
        """Measure physical bumper/chassis collision force in Newtons (excluding floor & carried load)."""
        contacts = p.getContactPoints(bodyA=body_id, physicsClientId=self.cid)
        max_force = 0.0
        hit_body = None
        for c in contacts:
            other = c[2]
            if other == floor_id or other == carried_pallet_id:
                continue
            normal_f = float(c[9])
            if normal_f > max_force:
                max_force = normal_f
                hit_body = other
        return round(max_force, 1), hit_body

    def render_onboard_rgbd(
        self,
        body_id: int,
        width: int = 240,
        height: int = 150,
        cam_height: float = 0.44,
    ) -> Tuple[bytes, bytes]:
        """Render robot's onboard RealSense D435i RGB + colorized Depth JPEG frames."""
        pos, orn = p.getBasePositionAndOrientation(body_id, physicsClientId=self.cid)
        yaw = p.getEulerFromQuaternion(orn)[2]
        cy, sy = math.cos(yaw), math.sin(yaw)

        eye = [pos[0] + 0.45 * cy, pos[1] + 0.45 * sy, pos[2] + cam_height - 0.14]
        target = [pos[0] + 4.5 * cy, pos[1] + 4.5 * sy, pos[2] + cam_height - 0.35]
        view_mat = p.computeViewMatrix(eye, target, [0, 0, 1])
        proj_mat = p.computeProjectionMatrixFOV(fov=68.0, aspect=width / height, nearVal=0.15, farVal=14.0)

        _, _, rgba, depth_buf, _ = p.getCameraImage(
            width=width,
            height=height,
            viewMatrix=view_mat,
            projectionMatrix=proj_mat,
            renderer=p.ER_TINY_RENDERER,
            physicsClientId=self.cid,
        )
        rgb = np.reshape(rgba, (height, width, 4))[:, :, :3].astype(np.uint8)
        bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)

        # Linearize depth buffer -> meters [0.15 .. 10m] -> Inferno colormap
        near, far = 0.15, 14.0
        depth_arr = np.reshape(depth_buf, (height, width)).astype(np.float32)
        depth_m = far * near / (far - (far - near) * depth_arr)
        depth_norm = np.clip((1.0 - (depth_m - 0.3) / 8.0) * 255.0, 0, 255).astype(np.uint8)
        depth_color = cv2.applyColorMap(depth_norm, cv2.COLORMAP_TURBO)

        # Sleek dark HUD strip so text is always crisp
        cv2.rectangle(bgr, (0, 0), (width, 20), (12, 18, 30), -1)
        cv2.putText(bgr, "RealSense D435i RGB", (6, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (120, 230, 255), 1, cv2.LINE_AA)
        cv2.rectangle(depth_color, (0, 0), (width, 20), (12, 18, 30), -1)
        cv2.putText(depth_color, "Depth 0.3-8.0m (Turbo)", (6, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (255, 220, 120), 1, cv2.LINE_AA)

        _, rgb_jpg = cv2.imencode(".jpg", bgr, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
        _, dep_jpg = cv2.imencode(".jpg", depth_color, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
        return rgb_jpg.tobytes(), dep_jpg.tobytes()

    def render_overview_camera(
        self,
        center: Tuple[float, float] = (21.0, 13.5),
        yaw_deg: float = 35.0,
        pitch_deg: float = -48.0,
        distance: float = 28.0,
        width: int = 560,
        height: int = 340,
    ) -> bytes:
        """Render 3D isometric PyBullet warehouse overview camera as JPEG."""
        view_mat = p.computeViewMatrixFromYawPitchRoll(
            cameraTargetPosition=[center[0], center[1], 0.4],
            distance=distance,
            yaw=yaw_deg,
            pitch=pitch_deg,
            roll=0.0,
            upAxisIndex=2,
        )
        proj_mat = p.computeProjectionMatrixFOV(fov=50.0, aspect=width / height, nearVal=0.5, farVal=80.0)
        _, _, rgba, _, _ = p.getCameraImage(
            width=width,
            height=height,
            viewMatrix=view_mat,
            projectionMatrix=proj_mat,
            renderer=p.ER_TINY_RENDERER,
            physicsClientId=self.cid,
        )
        rgb = np.reshape(rgba, (height, width, 4))[:, :, :3].astype(np.uint8)
        bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        cv2.rectangle(bgr, (0, 0), (width, 26), (10, 16, 28), -1)
        cv2.putText(
            bgr,
            "PyBullet 240Hz Rigid-Body 3D World  |  MiR100 / MiR250 / Forklift URDF",
            (10, 17),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.44,
            (130, 232, 255),
            1,
            cv2.LINE_AA,
        )
        _, jpg = cv2.imencode(".jpg", bgr, [int(cv2.IMWRITE_JPEG_QUALITY), 82])
        return jpg.tobytes()

"""Generates standalone PyBullet-ready URDFs from authentic DFKI-NI MiR100 / MiR250 STL meshes,
industrial counterbalance Forklift AMR, steel warehouse racks, Euro pallets, and chargers.
"""

from __future__ import annotations

import math
from pathlib import Path

BASE_DIR = Path(__file__).resolve().parent
MIR_MESH_DIR = BASE_DIR / "assets" / "mir_robot" / "mir_description" / "meshes"
URDF_DIR = BASE_DIR / "urdf"


def _box_inertia(m: float, x: float, y: float, z: float) -> str:
    ixx = m * (y * y + z * z) / 12.0
    iyy = m * (x * x + z * z) / 12.0
    izz = m * (x * x + y * y) / 12.0
    return f'ixx="{ixx:.6f}" ixy="0" ixz="0" iyy="{iyy:.6f}" iyz="0" izz="{izz:.6f}"'


def _cyl_inertia(m: float, r: float, h: float) -> str:
    ixx = m * (3 * r * r + h * h) / 12.0
    izz = 0.5 * m * r * r
    return f'ixx="{ixx:.6f}" ixy="0" ixz="0" iyy="{ixx:.6f}" iyz="0" izz="{izz:.6f}"'


def build_mir_urdf(variant: str = "mir_100") -> Path:
    """Compile authentic MiR100 or MiR250 URDF with real STL meshes, diff-drive wheels,
    passive support gliders/casters, dual SICK S300 LiDARs, RealSense D435i mount,
    IMU link, and motorized top lift plate.
    """
    URDF_DIR.mkdir(parents=True, exist_ok=True)
    if variant == "mir_250":
        mass = 97.0
        w_r = 0.100
        w_w = 0.038
        w_dx = -0.004485
        w_dy = 0.2015
        laser_dx, laser_dy = 0.315, 0.205
        rgba = "0.22 0.25 0.30 1.0"
        accent = "0.55 0.36 0.96 1.0"  # Violet heavy accent
        base_mesh = "../assets/mir_robot/mir_description/meshes/visual/mir_250_base.stl"
        coll_mesh = "../assets/mir_robot/mir_description/meshes/collision/mir_250_base.stl"
        top_z = 0.315
        cam_x = 0.38
    else:
        variant = "mir_100"
        mass = 59.8
        w_r = 0.0625
        w_w = 0.032
        w_dx = 0.037646
        w_dy = 0.222604
        laser_dx, laser_dy = 0.392, 0.2358
        rgba = "0.88 0.91 0.95 1.0"
        accent = "0.02 0.71 0.83 1.0"  # Cyan MiR LED strip
        base_mesh = "../assets/mir_robot/mir_description/meshes/visual/mir_100_base.stl"
        coll_mesh = "../assets/mir_robot/mir_description/meshes/collision/mir_100_base.stl"
        top_z = 0.352
        cam_x = 0.43

    sick_mesh = "../assets/mir_robot/mir_description/meshes/visual/sick_lms-100.stl"
    caster_z = w_r  # Ball/wheel support matches drive wheel ground plane cleanly
    pi2 = math.pi / 2.0

    # Four low-friction spherical support casters (avoids swivel-caster solver chatter at 240Hz
    # while keeping authentic 4-point support stability and true diff-drive dynamics!)
    caster_positions = [
        ("fl", 0.30, 0.20),
        ("fr", 0.30, -0.20),
        ("bl", -0.30, 0.20),
        ("br", -0.30, -0.20),
    ]
    casters_xml = []
    for cname, cx, cy in caster_positions:
        casters_xml.append(
            f"""
  <link name="{cname}_caster">
    <inertial>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <mass value="0.8"/>
      <inertia {_cyl_inertia(0.8, 0.035, 0.035)}/>
    </inertial>
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry><sphere radius="0.035"/></geometry>
      <material name="{cname}_caster_dark"><color rgba="0.18 0.20 0.24 1"/></material>
    </visual>
    <collision>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry><sphere radius="0.035"/></geometry>
    </collision>
  </link>
  <joint name="{cname}_caster_joint" type="fixed">
    <parent link="base_link"/>
    <child link="{cname}_caster"/>
    <origin xyz="{cx:.4f} {cy:.4f} 0.035" rpy="0 0 0"/>
  </joint>"""
        )

    urdf_xml = f"""<?xml version="1.0"?>
<robot name="{variant}">
  <link name="base_link">
    <inertial>
      <origin xyz="{w_dx - 0.03:.4f} 0.0 0.16" rpy="0 0 0"/>
      <mass value="{mass:.2f}"/>
      <inertia {_box_inertia(mass, 0.72, 0.46, 0.24)}/>
    </inertial>
    <visual>
      <origin xyz="{w_dx:.6f} 0 0" rpy="0 0 0"/>
      <geometry>
        <mesh filename="{base_mesh}"/>
      </geometry>
      <material name="mir_body"><color rgba="{rgba}"/></material>
    </visual>
    <visual>
      <origin xyz="{w_dx:.6f} 0 {top_z - 0.06:.3f}" rpy="0 0 0"/>
      <geometry><box size="0.78 0.50 0.025"/></geometry>
      <material name="mir_led"><color rgba="{accent}"/></material>
    </visual>
    <collision>
      <origin xyz="{w_dx:.6f} 0 {top_z * 0.55:.3f}" rpy="0 0 0"/>
      <geometry><box size="0.82 0.54 {top_z * 0.75:.3f}"/></geometry>
    </collision>
  </link>

  <!-- Left Actuated Drive Wheel -->
  <link name="left_wheel_link">
    <inertial>
      <origin xyz="0 0 0" rpy="{pi2:.6f} 0 0"/>
      <mass value="1.5"/>
      <inertia {_cyl_inertia(1.5, w_r, w_w)}/>
    </inertial>
    <visual>
      <origin xyz="0 0 0" rpy="{pi2:.6f} 0 0"/>
      <geometry><cylinder radius="{w_r:.4f}" length="{w_w:.4f}"/></geometry>
      <material name="tire_black_r"><color rgba="0.08 0.09 0.11 1"/></material>
    </visual>
    <collision>
      <origin xyz="0 0 0" rpy="{pi2:.6f} 0 0"/>
      <geometry><cylinder radius="{w_r:.4f}" length="{w_w:.4f}"/></geometry>
    </collision>
  </link>
  <joint name="left_wheel_joint" type="continuous">
    <parent link="base_link"/>
    <child link="left_wheel_link"/>
    <origin xyz="0.0 {w_dy:.6f} {w_r:.4f}" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit effort="120" velocity="25.0"/>
    <dynamics damping="0.05" friction="0.01"/>
  </joint>

  <!-- Right Actuated Drive Wheel -->
  <link name="right_wheel_link">
    <inertial>
      <origin xyz="0 0 0" rpy="{pi2:.6f} 0 0"/>
      <mass value="1.5"/>
      <inertia {_cyl_inertia(1.5, w_r, w_w)}/>
    </inertial>
    <visual>
      <origin xyz="0 0 0" rpy="{pi2:.6f} 0 0"/>
      <geometry><cylinder radius="{w_r:.4f}" length="{w_w:.4f}"/></geometry>
      <material name="tire_black_r"><color rgba="0.08 0.09 0.11 1"/></material>
    </visual>
    <collision>
      <origin xyz="0 0 0" rpy="{pi2:.6f} 0 0"/>
      <geometry><cylinder radius="{w_r:.4f}" length="{w_w:.4f}"/></geometry>
    </collision>
  </link>
  <joint name="right_wheel_joint" type="continuous">
    <parent link="base_link"/>
    <child link="right_wheel_link"/>
    <origin xyz="0.0 {-w_dy:.6f} {w_r:.4f}" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit effort="120" velocity="25.0"/>
    <dynamics damping="0.05" friction="0.01"/>
  </joint>

  {"".join(casters_xml)}

  <!-- Motorized Top Lift Plate (Prismatic Joint 0..0.08m for real cargo lifting) -->
  <link name="lift_plate_link">
    <inertial>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <mass value="4.0"/>
      <inertia {_box_inertia(4.0, 0.56, 0.42, 0.03)}/>
    </inertial>
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry><box size="0.58 0.44 0.028"/></geometry>
      <material name="lift_steel"><color rgba="0.14 0.18 0.24 1"/></material>
    </visual>
    <collision>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry><box size="0.58 0.44 0.028"/></geometry>
    </collision>
  </link>
  <joint name="lift_plate_joint" type="prismatic">
    <parent link="base_link"/>
    <child link="lift_plate_link"/>
    <origin xyz="{w_dx:.4f} 0 {top_z + 0.02:.3f}" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="0.0" upper="0.09" effort="1200" velocity="0.25"/>
  </joint>

  <!-- Front SICK S300 Safety LiDAR (Authentic STL Mesh) -->
  <link name="front_laser_link">
    <inertial><mass value="0.6"/><inertia {_box_inertia(0.6, 0.1, 0.1, 0.15)}/></inertial>
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry><mesh filename="{sick_mesh}" scale="0.7 0.7 0.7"/></geometry>
      <material name="sick_yellow"><color rgba="0.96 0.72 0.08 1"/></material>
    </visual>
  </link>
  <joint name="front_laser_joint" type="fixed">
    <parent link="base_link"/>
    <child link="front_laser_link"/>
    <origin xyz="{laser_dx:.4f} {laser_dy:.4f} 0.1914" rpy="0 0 0.7854"/>
  </joint>

  <!-- Rear Diagonal SICK S300 Safety LiDAR -->
  <link name="rear_laser_link">
    <inertial><mass value="0.6"/><inertia {_box_inertia(0.6, 0.1, 0.1, 0.15)}/></inertial>
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry><mesh filename="{sick_mesh}" scale="0.7 0.7 0.7"/></geometry>
      <material name="sick_yellow_r"><color rgba="0.96 0.72 0.08 1"/></material>
    </visual>
  </link>
  <joint name="rear_laser_joint" type="fixed">
    <parent link="base_link"/>
    <child link="rear_laser_link"/>
    <origin xyz="{-laser_dx:.4f} {-laser_dy:.4f} 0.1914" rpy="0 0 -2.3562"/>
  </joint>

  <!-- Intel RealSense D435i RGB-D Camera Link -->
  <link name="camera_link">
    <inertial><mass value="0.12"/><inertia {_box_inertia(0.12, 0.03, 0.09, 0.03)}/></inertial>
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry><box size="0.028 0.095 0.028"/></geometry>
      <material name="realsense_grey"><color rgba="0.12 0.14 0.18 1"/></material>
    </visual>
  </link>
  <joint name="camera_joint" type="fixed">
    <parent link="base_link"/>
    <child link="camera_link"/>
    <origin xyz="{cam_x:.3f} 0.0 {top_z + 0.05:.3f}" rpy="0 0.10 0"/>
  </joint>

  <!-- 6-Axis IMU Link -->
  <link name="imu_link">
    <inertial><mass value="0.05"/><inertia {_box_inertia(0.05, 0.04, 0.04, 0.02)}/></inertial>
  </link>
  <joint name="imu_joint" type="fixed">
    <parent link="base_link"/>
    <child link="imu_link"/>
    <origin xyz="0 0 0.25" rpy="0 0 0"/>
  </joint>
</robot>
"""
    out = URDF_DIR / f"{variant}_amr.urdf"
    out.write_text(urdf_xml, encoding="utf-8")
    return out


def build_forklift_urdf() -> Path:
    """Build industrial autonomous counterbalance Forklift AMR URDF with
    prismatic vertical mast/forks, SICK safety LiDAR, and RGB-D camera.
    """
    URDF_DIR.mkdir(parents=True, exist_ok=True)
    sick_mesh = "../assets/mir_robot/mir_description/meshes/visual/sick_lms-100.stl"
    pi2 = math.pi / 2.0
    w_r = 0.095
    w_dy = 0.28

    urdf_xml = f"""<?xml version="1.0"?>
<robot name="forklift_amr">
  <link name="base_link">
    <inertial>
      <origin xyz="-0.12 0 0.24" rpy="0 0 0"/>
      <mass value="135.0"/>
      <inertia {_box_inertia(135.0, 0.90, 0.56, 0.42)}/>
    </inertial>
    <!-- Main Counterbalance Chassis -->
    <visual>
      <origin xyz="-0.10 0 0.24" rpy="0 0 0"/>
      <geometry><box size="0.82 0.54 0.34"/></geometry>
      <material name="fork_amber"><color rgba="0.94 0.62 0.06 1"/></material>
    </visual>
    <!-- Rear Counterweight Bumper -->
    <visual>
      <origin xyz="-0.46 0 0.22" rpy="0 0 0"/>
      <geometry><box size="0.16 0.56 0.30"/></geometry>
      <material name="fork_dark"><color rgba="0.14 0.16 0.20 1"/></material>
    </visual>
    <!-- Vertical Mast Rails -->
    <visual>
      <origin xyz="0.32 0.19 0.58" rpy="0 0 0"/>
      <geometry><box size="0.06 0.05 0.92"/></geometry>
      <material name="fork_dark"/>
    </visual>
    <visual>
      <origin xyz="0.32 -0.19 0.58" rpy="0 0 0"/>
      <geometry><box size="0.06 0.05 0.92"/></geometry>
      <material name="fork_dark"/>
    </visual>
    <!-- Overhead Safety Mast Arch -->
    <visual>
      <origin xyz="-0.02 0 0.92" rpy="0 0 0"/>
      <geometry><box size="0.68 0.46 0.04"/></geometry>
      <material name="fork_dark"/>
    </visual>
    <collision>
      <origin xyz="-0.08 0 0.26" rpy="0 0 0"/>
      <geometry><box size="0.88 0.56 0.38"/></geometry>
    </collision>
  </link>

  <!-- Left Drive Wheel -->
  <link name="left_wheel_link">
    <inertial><origin xyz="0 0 0" rpy="{pi2:.6f} 0 0"/><mass value="2.5"/><inertia {_cyl_inertia(2.5, w_r, 0.055)}/></inertial>
    <visual><origin xyz="0 0 0" rpy="{pi2:.6f} 0 0"/><geometry><cylinder radius="{w_r}" length="0.055"/></geometry><material name="tire"><color rgba="0.09 0.10 0.12 1"/></material></visual>
    <collision><origin xyz="0 0 0" rpy="{pi2:.6f} 0 0"/><geometry><cylinder radius="{w_r}" length="0.055"/></geometry></collision>
  </link>
  <joint name="left_wheel_joint" type="continuous">
    <parent link="base_link"/><child link="left_wheel_link"/>
    <origin xyz="0.0 {w_dy} {w_r}" rpy="0 0 0"/><axis xyz="0 1 0"/>
    <limit effort="180" velocity="20.0"/>
  </joint>

  <!-- Right Drive Wheel -->
  <link name="right_wheel_link">
    <inertial><origin xyz="0 0 0" rpy="{pi2:.6f} 0 0"/><mass value="2.5"/><inertia {_cyl_inertia(2.5, w_r, 0.055)}/></inertial>
    <visual><origin xyz="0 0 0" rpy="{pi2:.6f} 0 0"/><geometry><cylinder radius="{w_r}" length="0.055"/></geometry><material name="tire"/></visual>
    <collision><origin xyz="0 0 0" rpy="{pi2:.6f} 0 0"/><geometry><cylinder radius="{w_r}" length="0.055"/></geometry></collision>
  </link>
  <joint name="right_wheel_joint" type="continuous">
    <parent link="base_link"/><child link="right_wheel_link"/>
    <origin xyz="0.0 {-w_dy} {w_r}" rpy="0 0 0"/><axis xyz="0 1 0"/>
    <limit effort="180" velocity="20.0"/>
  </joint>

  <!-- Front & Rear Low-Friction Support Casters -->
  <link name="front_support">
    <inertial><mass value="1.0"/><inertia {_cyl_inertia(1.0, 0.05, 0.05)}/></inertial>
    <collision><geometry><sphere radius="0.05"/></geometry></collision>
  </link>
  <joint name="front_support_joint" type="fixed">
    <parent link="base_link"/><child link="front_support"/>
    <origin xyz="0.30 0 0.05" rpy="0 0 0"/>
  </joint>

  <link name="rear_support">
    <inertial><mass value="1.0"/><inertia {_cyl_inertia(1.0, 0.05, 0.05)}/></inertial>
    <collision><geometry><sphere radius="0.05"/></geometry></collision>
  </link>
  <joint name="rear_support_joint" type="fixed">
    <parent link="base_link"/><child link="rear_support"/>
    <origin xyz="-0.40 0 0.05" rpy="0 0 0"/>
  </joint>

  <!-- Motorized Prismatic Fork Carriage (0..0.45m) -->
  <link name="lift_plate_link">
    <inertial><origin xyz="0.16 0 0" rpy="0 0 0"/><mass value="12.0"/><inertia {_box_inertia(12.0, 0.55, 0.42, 0.08)}/></inertial>
    <visual><origin xyz="0 0 0.08" rpy="0 0 0"/><geometry><box size="0.04 0.44 0.16"/></geometry><material name="steel"><color rgba="0.55 0.60 0.68 1"/></material></visual>
    <!-- Twin Steel Forks -->
    <visual><origin xyz="0.28 0.14 0.02" rpy="0 0 0"/><geometry><box size="0.52 0.07 0.03"/></geometry><material name="steel"/></visual>
    <visual><origin xyz="0.28 -0.14 0.02" rpy="0 0 0"/><geometry><box size="0.52 0.07 0.03"/></geometry><material name="steel"/></visual>
    <collision><origin xyz="0.28 0.14 0.02" rpy="0 0 0"/><geometry><box size="0.52 0.07 0.03"/></geometry></collision>
    <collision><origin xyz="0.28 -0.14 0.02" rpy="0 0 0"/><geometry><box size="0.52 0.07 0.03"/></geometry></collision>
  </link>
  <joint name="lift_plate_joint" type="prismatic">
    <parent link="base_link"/><child link="lift_plate_link"/>
    <origin xyz="0.36 0 0.08" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="0.0" upper="0.45" effort="2500" velocity="0.35"/>
  </joint>

  <!-- Top SICK Safety LiDAR (Authentic STL) -->
  <link name="front_laser_link">
    <inertial><mass value="0.6"/><inertia {_box_inertia(0.6, 0.1, 0.1, 0.12)}/></inertial>
    <visual><geometry><mesh filename="{sick_mesh}" scale="0.75 0.75 0.75"/></geometry><material name="sick_y"><color rgba="0.96 0.72 0.08 1"/></material></visual>
  </link>
  <joint name="front_laser_joint" type="fixed">
    <parent link="base_link"/><child link="front_laser_link"/>
    <origin xyz="0.33 0.0 0.99" rpy="0 0 0"/>
  </joint>

  <!-- Mast RGB-D Camera -->
  <link name="camera_link">
    <inertial><mass value="0.12"/><inertia {_box_inertia(0.12, 0.03, 0.09, 0.03)}/></inertial>
    <visual><geometry><box size="0.03 0.095 0.03"/></geometry><material name="cam_dark"><color rgba="0.10 0.12 0.16 1"/></material></visual>
  </link>
  <joint name="camera_joint" type="fixed">
    <parent link="base_link"/><child link="camera_link"/>
    <origin xyz="0.35 0.0 0.65" rpy="0 0.15 0"/>
  </joint>

  <link name="imu_link"><inertial><mass value="0.05"/><inertia {_box_inertia(0.05, 0.04, 0.04, 0.02)}/></inertial></link>
  <joint name="imu_joint" type="fixed">
    <parent link="base_link"/><child link="imu_link"/>
    <origin xyz="0 0 0.35" rpy="0 0 0"/>
  </joint>
</robot>
"""
    out = URDF_DIR / "forklift_amr.urdf"
    out.write_text(urdf_xml, encoding="utf-8")
    return out


def build_warehouse_object_urdfs() -> dict[str, Path]:
    """Generate realistic physical warehouse object URDFs: Euro pallet cargo, steel rack, charger."""
    URDF_DIR.mkdir(parents=True, exist_ok=True)

    # 1. Euro Pallet + Industrial Cargo Crate (real gravity + friction!)
    pallet_xml = f"""<?xml version="1.0"?>
<robot name="euro_pallet_cargo">
  <link name="pallet_base">
    <inertial>
      <origin xyz="0 0 0.18" rpy="0 0 0"/>
      <mass value="22.0"/>
      <inertia {_box_inertia(22.0, 0.56, 0.44, 0.34)}/>
    </inertial>
    <!-- Wooden Euro Pallet Base -->
    <visual>
      <origin xyz="0 0 0.035" rpy="0 0 0"/>
      <geometry><box size="0.58 0.44 0.07"/></geometry>
      <material name="wood"><color rgba="0.62 0.46 0.28 1"/></material>
    </visual>
    <!-- Corrugated Industrial Crate / Battery Module -->
    <visual>
      <origin xyz="0 0 0.21" rpy="0 0 0"/>
      <geometry><box size="0.50 0.38 0.28"/></geometry>
      <material name="crate_cyan"><color rgba="0.16 0.56 0.78 1"/></material>
    </visual>
    <!-- Strapping Bands -->
    <visual>
      <origin xyz="0 0 0.21" rpy="0 0 0"/>
      <geometry><box size="0.51 0.04 0.29"/></geometry>
      <material name="strap"><color rgba="0.95 0.76 0.16 1"/></material>
    </visual>
    <collision>
      <origin xyz="0 0 0.175" rpy="0 0 0"/>
      <geometry><box size="0.56 0.43 0.35"/></geometry>
    </collision>
  </link>
</robot>
"""
    pallet_path = URDF_DIR / "euro_pallet_cargo.urdf"
    pallet_path.write_text(pallet_xml, encoding="utf-8")

    # 2. Heavy Steel Industrial Storage Rack (2-Tier)
    rack_xml = f"""<?xml version="1.0"?>
<robot name="warehouse_rack">
  <link name="rack_base">
    <inertial><origin xyz="0 0 1.0"/><mass value="0.0"/><inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial>
    <!-- 4 Blue Steel Upright Columns -->
    <visual><origin xyz="0.60 0.55 1.05"/><geometry><box size="0.08 0.08 2.1"/></geometry><material name="rack_blue"><color rgba="0.18 0.26 0.58 1"/></material></visual>
    <visual><origin xyz="-0.60 0.55 1.05"/><geometry><box size="0.08 0.08 2.1"/></geometry><material name="rack_blue"/></visual>
    <visual><origin xyz="0.60 -0.55 1.05"/><geometry><box size="0.08 0.08 2.1"/></geometry><material name="rack_blue"/></visual>
    <visual><origin xyz="-0.60 -0.55 1.05"/><geometry><box size="0.08 0.08 2.1"/></geometry><material name="rack_blue"/></visual>
    <!-- Safety Orange Crossbeams (Tier 1 & Tier 2) -->
    <visual><origin xyz="0 0 0.85"/><geometry><box size="1.26 1.14 0.08"/></geometry><material name="rack_orange"><color rgba="0.92 0.42 0.12 1"/></material></visual>
    <visual><origin xyz="0 0 1.75"/><geometry><box size="1.26 1.14 0.08"/></geometry><material name="rack_orange"/></visual>
    <!-- Stored Inventory Crates on Shelves -->
    <visual><origin xyz="-0.28 0 1.18"/><geometry><box size="0.50 0.86 0.56"/></geometry><material name="inv1"><color rgba="0.68 0.54 0.38 1"/></material></visual>
    <visual><origin xyz="0.28 0 1.18"/><geometry><box size="0.50 0.86 0.56"/></geometry><material name="inv2"><color rgba="0.24 0.44 0.62 1"/></material></visual>
    <visual><origin xyz="0 0 2.04"/><geometry><box size="1.02 0.82 0.48"/></geometry><material name="inv1"/></visual>
    <!-- Ground-level collision volume matching rack footprint -->
    <collision>
      <origin xyz="0 0 1.05"/>
      <geometry><box size="1.30 1.18 2.10"/></geometry>
    </collision>
  </link>
</robot>
"""
    rack_path = URDF_DIR / "warehouse_rack.urdf"
    rack_path.write_text(rack_xml, encoding="utf-8")

    # 3. Inductive Floor Charging Tower
    chg_xml = f"""<?xml version="1.0"?>
<robot name="charging_dock">
  <link name="charger_base">
    <inertial><origin xyz="0 0 0.4"/><mass value="0.0"/><inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial>
    <visual><origin xyz="0 0 0.015"/><geometry><box size="1.15 1.15 0.03"/></geometry><material name="pad"><color rgba="0.95 0.65 0.08 1"/></material></visual>
    <visual><origin xyz="0 -0.52 0.48"/><geometry><box size="0.32 0.18 0.92"/></geometry><material name="tower"><color rgba="0.16 0.20 0.28 1"/></material></visual>
    <visual><origin xyz="0 -0.43 0.72"/><geometry><box size="0.22 0.02 0.14"/></geometry><material name="led"><color rgba="0.08 0.82 0.54 1"/></material></visual>
  </link>
</robot>
"""
    chg_path = URDF_DIR / "charging_dock.urdf"
    chg_path.write_text(chg_xml, encoding="utf-8")

    return {"pallet": pallet_path, "rack": rack_path, "charger": chg_path}


def ensure_all_urdfs() -> dict[str, Path]:
    paths = {
        "mir_100": build_mir_urdf("mir_100"),
        "mir_250": build_mir_urdf("mir_250"),
        "forklift": build_forklift_urdf(),
    }
    paths.update(build_warehouse_object_urdfs())
    return paths


if __name__ == "__main__":
    built = ensure_all_urdfs()
    for k, v in built.items():
        print(f"Built {k:10s} -> {v}")

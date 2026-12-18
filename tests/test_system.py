"""Automated verification suite for AetherRCS AGV Dispatch System."""

from __future__ import annotations

import os
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from backend.algorithms import DeadlockResolver, spatial_astar
from backend.map_manager import PRESET_BUILDERS
from backend.models import AlgorithmType, DispatchStrategy, VehicleType
from backend.simulation import FleetSimulation


def test_presets_and_routing() -> None:
    for pid, builder in PRESET_BUILDERS.items():
        g = builder()
        if pid == "isaac_rtx_warehouse":
            assert g.width == 16 and g.height == 12
            assert len(g.chargers) >= 4, f"{pid} missing chargers"
        else:
            assert g.width == 28 and g.height == 18
            assert len(g.chargers) >= 4, f"{pid} missing chargers"
            assert len(g.doors) >= 2, f"{pid} missing PLC doors"
    print(f"✓ All {len(PRESET_BUILDERS)} industrial map presets valid")


def test_isaac_mirror_sync() -> None:
    with tempfile.TemporaryDirectory() as tmpdir:
        sim = FleetSimulation(db_path=os.path.join(tmpdir, "mirror.db"), default_preset="smart_warehouse")
        changed = sim.apply_isaac_mirror(
            {
                "running": True,
                "fps": 60.0,
                "sim_time": 12.5,
                "total_completed": 3,
                "conflicts_resolved": 5,
                "plan_ms": 0.12,
                "robots": [
                    {
                        "agv_id": "AGV-01",
                        "variant": "latent",
                        "model": "Hikrobot Q3 4WD",
                        "grid_pos": [5, 3],
                        "grid_float": [5.12, 3.04],
                        "heading_2d": 1.57,
                        "state": "moving_to_dropoff",
                        "carrying_pallet": "PLT-101",
                        "target_grid": [13, 2],
                        "path": [[5, 3], [5, 4], [5, 5]],
                        "locked_cells": [[5, 3], [5, 4]],
                        "lin_speed": 1.45,
                        "odometry_m": 28.4,
                        "tasks_completed": 2,
                        "safety_zone": "CLEAR",
                        "min_front_dist": 3.5,
                    }
                ],
                "pallets": [{"pallet_id": "PLT-101", "sku": "EV-BAT", "grid_pos": [5, 3], "carried_by": "AGV-01", "color": "#38bdf8"}],
                "dynamic_obstacles": [[6, 5]],
                "events": [{"time": "12:00:00", "tag": "AVOID", "msg": "3D聚类识别动态障碍箱 (6,5)"}],
            }
        )
        assert changed is True
        assert sim.isaac_mirror_active is True
        assert list(sim.agvs.keys()) == ["AGV-01"]
        assert abs(sim.agvs["AGV-01"].x - 5.12) < 1e-6
        assert sim.agvs["AGV-01"].carrying_cargo is not None
        assert sim.grid.get(6, 5).cell_type.value == "temp_obstacle"
        sim.storage.close()
    print("✓ Isaac Sim 1:1 digital twin mirror & dynamic obstacle sync verified")


def test_deadlock_cycle_detection() -> None:
    wfg = {"A": "B", "B": "C", "C": "A", "D": "E"}
    cycles = DeadlockResolver.detect_cycles(wfg)
    assert len(cycles) == 1 and set(cycles[0]) == {"A", "B", "C"}
    print("✓ Wait-For Graph deadlock cycle detector verified")


def test_collision_free_simulation_all_algorithms() -> None:
    with tempfile.TemporaryDirectory() as tmpdir:
        db_path = os.path.join(tmpdir, "test.db")
        sim = FleetSimulation(db_path=db_path)
        sim.sim_speed = 3.0

        for algo in (AlgorithmType.WHCA_STAR, AlgorithmType.PIBT, AlgorithmType.TRAFFIC_LOCK_A):
            sim.algorithm = algo
            for _ in range(180):
                sim.step(0.05)
                # Strict collision-freedom invariant on stationary/arrived grid positions
                positions = [(a.grid_x, a.grid_y) for a in sim.agvs.values() if a.step_progress >= 1.0]
                assert len(positions) == len(set(positions)), f"Collision detected in {algo.value}: {positions}"
                for a in sim.agvs.values():
                    assert not (len(a.path) >= 2 and a.path[0] == a.path[1]), f"In-place path bug on {a.agv_id}: {a.path[:4]}"
                    assert a.blocked_by != a.agv_id, f"Self-blocking bug on {a.agv_id}"
            kpis = sim.compute_kpis()
            print(
                f"✓ {algo.value:13s} | 180 ticks OK | dist={kpis['total_distance_m']}m | "
                f"done={kpis['completed_tasks']} | conflicts={kpis['conflicts_resolved']} | "
                f"plan={kpis['plan_ms']}ms"
            )
        assert sim.compute_kpis()["completed_tasks"] >= 2, "Expected tasks to complete during simulation"

        # Test fault injection & recovery
        agv_id = next(iter(sim.agvs.keys()))
        ok, _ = sim.command_agv(agv_id, "inject_fault", {"fault_type": "lidar_obstacle"})
        assert ok and sim.agvs[agv_id].state.value == "fault"
        ok, _ = sim.command_agv(agv_id, "clear_fault")
        assert ok and sim.agvs[agv_id].state.value != "fault"

        # Test VDA 5050 serialization
        vda = sim.agvs[agv_id].to_vda5050_state(sim.grid.map_id)
        assert vda["version"] == "2.0.0" and vda["serialNumber"] == agv_id

        # Test custom map save/load persistence
        m_dict = sim.grid.to_dict()
        m_dict["map_id"] = "unit_custom_map"
        m_dict["name"] = "测试自定义地图"
        sim.storage.save_custom_map(m_dict)
        loaded = sim.storage.load_custom_map("unit_custom_map")
        assert loaded is not None and loaded["name"] == "测试自定义地图"
        # Test graceful return-to-parking when auto_orders disabled (even with overflow AGVs)
        sim.auto_orders = False
        for _ in range(360):
            sim.step(0.05)
        stuck_parking = [a.agv_id for a in sim.agvs.values() if a.state.value == "returning_parking"]
        assert not stuck_parking, f"AGVs stuck returning to parking: {stuck_parking}"

        sim.storage.close()
    print("✓ Fault injection, VDA 5050 telemetry, SQLite & parking settlement verified")


if __name__ == "__main__":
    test_presets_and_routing()
    test_isaac_mirror_sync()
    test_deadlock_cycle_detection()
    test_collision_free_simulation_all_algorithms()
    print("\nALL TESTS PASSED!")

"""AetherRCS aiohttp Server: WebSocket real-time telemetry, REST API & VDA 5050 gateway."""

from __future__ import annotations

import asyncio
import json
import os
import sys
import time
from pathlib import Path
from typing import Set

from aiohttp import ClientSession, ClientTimeout, WSMsgType, web

from .map_manager import GridMap, list_presets
from .models import (
    AlgorithmType,
    CargoItem,
    DispatchStrategy,
    TaskPriority,
    VehicleType,
)
from .simulation import FleetSimulation

BASE_DIR = Path(__file__).resolve().parent.parent
FRONTEND_DIR = BASE_DIR / "frontend"
DATA_DIR = BASE_DIR / "data"


class AetherServer:
    def __init__(self, host: str = "0.0.0.0", port: int = 8765) -> None:
        self.host = host
        self.port = port
        self.sim = FleetSimulation(
            db_path=str(DATA_DIR / "aether_rcs.db"),
            default_preset="smart_warehouse",
        )
        self.ws_clients: Set[web.WebSocketResponse] = set()
        self._sim_task: asyncio.Task | None = None
        self._mirror_task: asyncio.Task | None = None
        self._physics_proc: asyncio.subprocess.Process | None = None
        self._http_client: ClientSession | None = None
        self.physics_port = int(os.environ.get("AETHER_PHYSICS_PORT", "8766"))
        self.app = web.Application()
        self._setup_routes()
        self.app.on_startup.append(self._on_startup)
        self.app.on_cleanup.append(self._on_cleanup)

    def _setup_routes(self) -> None:
        r = self.app.router
        # WebSocket
        r.add_get("/ws", self.handle_ws)

        # Core State & Presets
        r.add_get("/api/state", self.handle_get_state)
        r.add_get("/api/presets", self.handle_get_presets)
        r.add_post("/api/map/preset", self.handle_load_preset)
        r.add_post("/api/map/cell", self.handle_edit_cell)
        r.add_post("/api/map/obstacle", self.handle_toggle_obstacle)
        r.add_post("/api/map/save", self.handle_save_map)
        r.add_post("/api/map/import", self.handle_import_map)
        r.add_get("/api/map/export", self.handle_export_map)

        # Simulation Controls
        r.add_post("/api/sim/control", self.handle_sim_control)

        # Fleet Management
        r.add_post("/api/agv/add", self.handle_add_agv)
        r.add_delete("/api/agv/{agv_id}", self.handle_delete_agv)
        r.add_post("/api/agv/{agv_id}/command", self.handle_agv_command)
        r.add_get("/api/agv/{agv_id}/vda5050", self.handle_agv_vda5050)

        # Tasks & VDA 5050 Order Gateway
        r.add_post("/api/tasks", self.handle_create_task)
        r.add_post("/api/tasks/batch", self.handle_batch_tasks)
        r.add_delete("/api/tasks/{task_id}", self.handle_cancel_task)
        r.add_get("/api/history/tasks", self.handle_task_history)
        # VDA 5050 & PyBullet 240Hz Physics Bridge Proxy
        r.add_post("/api/vda5050/order", self.handle_vda5050_order)
        r.add_route("*", "/api/physics/{tail:.*}", self.handle_physics_proxy)

        # Frontend Static Files
        r.add_get("/", self.handle_index)
        r.add_static("/static", FRONTEND_DIR, show_index=False)

    async def _on_startup(self, app: web.Application) -> None:
        self._http_client = ClientSession(timeout=ClientTimeout(total=4.0))
        self._sim_task = asyncio.create_task(self._simulation_loop())
        self._mirror_task = asyncio.create_task(self._isaac_mirror_loop())
        print(f"📡 Ready to bridge & 1:1 mirror NVIDIA Isaac Sim 5.1.0 on port {self.physics_port}")

    async def _on_cleanup(self, app: web.Application) -> None:
        for t in (self._sim_task, self._mirror_task):
            if t:
                t.cancel()
                try:
                    await t
                except asyncio.CancelledError:
                    pass
        if self._physics_proc and self._physics_proc.returncode is None:
            self._physics_proc.terminate()
            try:
                await asyncio.wait_for(self._physics_proc.wait(), timeout=3.0)
            except Exception:
                self._physics_proc.kill()
        if self._http_client:
            await self._http_client.close()
        for ws in list(self.ws_clients):
            await ws.close()
        self.sim.storage.close()

    async def _simulation_loop(self) -> None:
        last_t = time.perf_counter()
        aux_accum = 0.0
        while True:
            now = time.perf_counter()
            dt = now - last_t
            last_t = now
            try:
                self.sim.step(dt)
            except Exception as exc:
                print(f"[AetherRCS] simulation tick error: {exc}", file=sys.stderr)

            if self.ws_clients:
                # 30 Hz ultra-lightweight real-time telemetry tick (~3-5KB)
                await self.broadcast(self.sim.get_fast_tick())
                aux_accum += dt
                if aux_accum >= 0.25:  # 4 Hz secondary panels (tasks, heatmap, charts, events)
                    aux_accum = 0.0
                    await self.broadcast(self.sim.get_aux_state())

            # Target precise 30 Hz cadence compensating for tick compute time
            elapsed = time.perf_counter() - now
            await asyncio.sleep(max(0.005, 0.033 - elapsed))

    async def _isaac_mirror_loop(self) -> None:
        """Continuously mirrors NVIDIA Isaac Sim 5.1.0 8-robot fleet into 2D & 2.5D at ~25Hz
        whenever the active map is smart_warehouse (28x18 = 56m x 36m)."""
        fail_streak = 0
        url = f"http://127.0.0.1:{self.physics_port}/api/physics/mirror"
        while True:
            if self.sim.grid.map_id != "smart_warehouse":
                self.sim.isaac_mirror_active = False
                await asyncio.sleep(0.25)
                continue
            try:
                assert self._http_client is not None
                async with self._http_client.get(url, timeout=ClientTimeout(total=0.45)) as resp:
                    if resp.status == 200:
                        data = await resp.json()
                        fail_streak = 0
                        map_changed = self.sim.apply_isaac_mirror(data)
                        if map_changed and self.ws_clients:
                            await self.broadcast({"type": "map_update", "map": self.sim.grid.to_dict()})
                        await asyncio.sleep(0.04)  # ~25 Hz live mirror!
                        continue
            except Exception:
                fail_streak += 1
                if fail_streak >= 6 and self.sim.isaac_mirror_active:
                    self.sim.isaac_mirror_active = False
            await asyncio.sleep(0.4)

    async def broadcast(self, payload: dict) -> None:
        if not self.ws_clients:
            return
        msg = json.dumps(payload, ensure_ascii=False)
        dead = []
        for ws in list(self.ws_clients):
            try:
                await ws.send_str(msg)
            except Exception:
                dead.append(ws)
        for ws in dead:
            self.ws_clients.discard(ws)

    # ------------------------------------------------------------------
    # HTTP & WebSocket Handlers
    # ------------------------------------------------------------------
    async def handle_index(self, request: web.Request) -> web.FileResponse:
        return web.FileResponse(FRONTEND_DIR / "index.html")

    async def handle_ws(self, request: web.Request) -> web.WebSocketResponse:
        ws = web.WebSocketResponse(heartbeat=20.0)
        await ws.prepare(request)
        self.ws_clients.add(ws)
        try:
            # Send full initial snapshot including map topology
            await ws.send_str(json.dumps(self.sim.get_full_state(include_map=True), ensure_ascii=False))
            async for msg in ws:
                if msg.type == WSMsgType.TEXT:
                    if msg.data == "ping":
                        await ws.send_str('{"type":"pong"}')
                elif msg.type == WSMsgType.ERROR:
                    break
        finally:
            self.ws_clients.discard(ws)
        return ws

    async def handle_get_state(self, request: web.Request) -> web.Response:
        inc_map = request.query.get("map", "1") == "1"
        return web.json_response(self.sim.get_full_state(include_map=inc_map))

    async def handle_get_presets(self, request: web.Request) -> web.Response:
        return web.json_response(
            {
                "presets": list_presets(),
                "custom_maps": self.sim.storage.list_custom_maps(),
            }
        )

    async def handle_load_preset(self, request: web.Request) -> web.Response:
        data = await request.json()
        preset_id = data.get("map_id", "smart_warehouse")
        ok = self.sim.load_preset(preset_id)
        if not ok:
            return web.json_response({"ok": False, "error": "Map not found"}, status=404)
        await self.broadcast(self.sim.get_full_state(include_map=True))
        return web.json_response({"ok": True, "map": self.sim.grid.to_dict()})

    async def handle_edit_cell(self, request: web.Request) -> web.Response:
        data = await request.json()
        ok = self.sim.edit_cell(
            x=int(data["x"]),
            y=int(data["y"]),
            cell_type=data["type"],
            one_way=data.get("one_way", "none"),
            label=data.get("label", ""),
        )
        if ok:
            await self.broadcast({"type": "map_update", "map": self.sim.grid.to_dict()})
        return web.json_response({"ok": ok})

    async def handle_toggle_obstacle(self, request: web.Request) -> web.Response:
        data = await request.json()
        ok = self.sim.toggle_temp_obstacle(int(data["x"]), int(data["y"]))
        if ok:
            await self.broadcast({"type": "map_update", "map": self.sim.grid.to_dict()})
        return web.json_response({"ok": ok})

    async def handle_save_map(self, request: web.Request) -> web.Response:
        data = await request.json()
        map_dict = self.sim.grid.to_dict()
        map_dict["map_id"] = data.get("map_id") or f"custom_{int(time.time())}"
        map_dict["name"] = data.get("name") or f"{self.sim.grid.name} (自定义)"
        map_dict["description"] = data.get("description", "用户编辑保存的自定义场景")
        self.sim.storage.save_custom_map(map_dict)
        self.sim.log_event("MAP", "success", f"自定义地图「{map_dict['name']}」已持久化保存到 SQLite")
        return web.json_response({"ok": True, "map_id": map_dict["map_id"]})

    async def handle_export_map(self, request: web.Request) -> web.Response:
        return web.json_response(self.sim.grid.to_dict())

    async def handle_import_map(self, request: web.Request) -> web.Response:
        data = await request.json()
        try:
            self.sim.grid = GridMap.from_dict(data)
            self.sim.traffic.invalidate_map_cache()
            self.sim.tasks.clear()
            self.sim._spawn_initial_fleet()
            self.sim._seed_initial_tasks(4)
            await self.broadcast(self.sim.get_full_state(include_map=True))
            return web.json_response({"ok": True})
        except Exception as exc:
            return web.json_response({"ok": False, "error": str(exc)}, status=400)

    async def handle_sim_control(self, request: web.Request) -> web.Response:
        data = await request.json()
        if "running" in data:
            self.sim.running = bool(data["running"])
        if "e_stop" in data:
            self.sim.e_stop = bool(data["e_stop"])
            if self.sim.e_stop:
                self.sim.log_event("FAULT", "error", "触发全局紧急停止 (GLOBAL E-STOP) — 全场设备锁死")
            else:
                self.sim.log_event("SYSTEM", "success", "全局急停已解除，车队恢复调度")
        if "sim_speed" in data:
            self.sim.sim_speed = max(0.25, min(8.0, float(data["sim_speed"])))
        if "auto_orders" in data:
            self.sim.auto_orders = bool(data["auto_orders"])
        if "algorithm" in data:
            self.sim.algorithm = AlgorithmType(data["algorithm"])
            self.sim.log_event("SYSTEM", "info", f"路径与交通管制引擎已切换为：{self.sim.algorithm.value.upper()}")
        if "strategy" in data:
            self.sim.strategy = DispatchStrategy(data["strategy"])
            self.sim.log_event("DISPATCH", "info", f"任务分配策略已切换为：{self.sim.strategy.value}")
        if "running" in data or "e_stop" in data:
            if self.sim.isaac_mirror_active and self._http_client is not None:
                try:
                    await self._http_client.post(
                        f"http://127.0.0.1:{self.physics_port}/api/physics/control",
                        json={"running": self.sim.running and not self.sim.e_stop},
                        timeout=ClientTimeout(total=0.5),
                    )
                except Exception:
                    pass
        if data.get("reset"):
            self.sim.load_preset(self.sim.grid.map_id)
            await self.broadcast(self.sim.get_full_state(include_map=True))
        return web.json_response({"ok": True, "kpis": self.sim.compute_kpis()})

    async def handle_add_agv(self, request: web.Request) -> web.Response:
        data = await request.json()
        vtype = VehicleType(data.get("vehicle_type", VehicleType.LATENT.value))
        pos = tuple(data["pos"]) if "pos" in data and data["pos"] else None
        agv = self.sim.add_agv(vtype, pos=pos)
        if not agv:
            return web.json_response({"ok": False, "error": "No free spawn point"}, status=400)
        return web.json_response({"ok": True, "agv": agv.to_dict()})

    async def handle_delete_agv(self, request: web.Request) -> web.Response:
        agv_id = request.match_info["agv_id"]
        ok = self.sim.remove_agv(agv_id)
        return web.json_response({"ok": ok})

    async def handle_agv_command(self, request: web.Request) -> web.Response:
        agv_id = request.match_info["agv_id"]
        data = await request.json()
        action = data.get("action", "")
        ok, msg = self.sim.command_agv(agv_id, action, data)
        return web.json_response({"ok": ok, "message": msg}, status=200 if ok else 400)

    async def handle_agv_vda5050(self, request: web.Request) -> web.Response:
        agv_id = request.match_info["agv_id"]
        agv = self.sim.agvs.get(agv_id)
        if not agv:
            return web.json_response({"error": "AGV not found"}, status=404)
        return web.json_response(agv.to_vda5050_state(self.sim.grid.map_id))

    async def handle_create_task(self, request: web.Request) -> web.Response:
        data = await request.json()
        if data.get("random"):
            task = self.sim.create_random_task(source_system=data.get("source_system", "MANUAL"))
        else:
            pickup = (int(data["pickup"][0]), int(data["pickup"][1]))
            dropoff = (int(data["dropoff"][0]), int(data["dropoff"][1]))
            prio = TaskPriority(int(data.get("priority", 2)))
            rv = VehicleType(data["required_vehicle"]) if data.get("required_vehicle") else None
            cargo = None
            if data.get("sku"):
                cargo = CargoItem(
                    cargo_id=data.get("cargo_id", f"PLT-{int(time.time()) % 10000}"),
                    sku=data["sku"],
                    weight_kg=int(data.get("weight_kg", 500)),
                    cargo_type=data.get("cargo_type", "pallet"),
                )
            task = self.sim.create_task(
                pickup=pickup,
                dropoff=dropoff,
                priority=prio,
                required_vehicle=rv,
                cargo=cargo,
                source_system=data.get("source_system", "MANUAL"),
            )
        if not task:
            return web.json_response({"ok": False, "error": "Invalid pickup or dropoff point"}, status=400)
        return web.json_response({"ok": True, "task": task.to_dict()})

    async def handle_batch_tasks(self, request: web.Request) -> web.Response:
        data = await request.json()
        count = max(1, min(30, int(data.get("count", 10))))
        created = []
        for _ in range(count):
            t = self.sim.create_random_task(source_system="WMS-BATCH")
            if t:
                created.append(t.task_id)
        return web.json_response({"ok": True, "count": len(created), "task_ids": created})

    async def handle_cancel_task(self, request: web.Request) -> web.Response:
        task_id = request.match_info["task_id"]
        ok = self.sim.cancel_task(task_id)
        return web.json_response({"ok": ok})

    async def handle_task_history(self, request: web.Request) -> web.Response:
        limit = int(request.query.get("limit", "40"))
        return web.json_response({"tasks": self.sim.storage.get_recent_tasks(limit)})

    async def handle_vda5050_order(self, request: web.Request) -> web.Response:
        """Accepts a VDA 5050 v2.0-style order payload from external WMS/MES clients."""
        data = await request.json()
        nodes = data.get("nodes", [])
        if len(nodes) < 2:
            return web.json_response({"ok": False, "error": "VDA 5050 order requires at least 2 nodes"}, status=400)
        n0, n1 = nodes[0], nodes[-1]
        p0 = (int(round(n0["nodePosition"]["x"] / 1.5)), int(round(n0["nodePosition"]["y"] / 1.5)))
        p1 = (int(round(n1["nodePosition"]["x"] / 1.5)), int(round(n1["nodePosition"]["y"] / 1.5)))
        task = self.sim.create_task(
            pickup=p0,
            dropoff=p1,
            pickup_label=n0.get("nodeId", f"Node-{p0}"),
            dropoff_label=n1.get("nodeId", f"Node-{p1}"),
            priority=TaskPriority.HIGH,
            source_system="VDA5050",
        )
        if not task:
            return web.json_response({"ok": False, "error": "Node coordinates out of bounds or blocked"}, status=400)
        return web.json_response({"ok": True, "orderId": task.task_id, "task": task.to_dict()})

    async def handle_physics_proxy(self, request: web.Request) -> web.Response:
        """Transparently proxy /api/physics/* (including query params) to Isaac Sim bridge."""
        tail = request.match_info["tail"]
        qs = f"?{request.query_string}" if request.query_string else ""
        url = f"http://127.0.0.1:{self.physics_port}/api/physics/{tail}{qs}"
        if not self._http_client:
            return web.json_response({"ok": False, "error": "Physics proxy unavailable"}, status=503)
        try:
            body = await request.read() if request.method in ("POST", "PUT") else None
            async with self._http_client.request(
                request.method,
                url,
                data=body,
                headers={"Content-Type": request.headers.get("Content-Type", "application/json")},
            ) as resp:
                data = await resp.read()
                return web.Response(
                    status=resp.status,
                    body=data,
                    content_type=resp.content_type,
                    headers={"Cache-Control": "no-store"},
                )
        except Exception as exc:
            return web.json_response({"ok": False, "error": f"Physics engine starting or offline: {exc}"}, status=503)

    def run(self) -> None:
        print(f"🚀 AetherRCS AGV Dispatch System listening on http://localhost:{self.port}")
        web.run_app(self.app, host=self.host, port=self.port, print=None)


def main() -> None:
    port = int(os.environ.get("AETHER_PORT", "8765"))
    host = os.environ.get("AETHER_HOST", "0.0.0.0")
    server = AetherServer(host=host, port=port)
    server.run()


if __name__ == "__main__":
    main()

from __future__ import annotations
"""
Debug WebSocket — proxies debug commands between the browser and the ALICA engine.

This module implements:
1. A WebSocket endpoint at /ws/debug
2. A rosbridge client (via roslibpy) that relays commands to the ALICA engine's debug services
3. Streaming of engine snapshots and breakpoint hit events back to the browser
"""

import asyncio
import json
import logging

from fastapi import APIRouter, WebSocket, WebSocketDisconnect

from ..config import settings

router = APIRouter()
logger = logging.getLogger(__name__)


class DebugSession:
    """Manages a single debug session between a browser client and the ALICA engine."""

    def __init__(self, ws: WebSocket):
        self.ws = ws
        self.ros_client = None
        self.attached = False
        self._snapshot_listener = None

    async def connect_rosbridge(self):
        """Connect to rosbridge_websocket for ROS service/topic access."""
        try:
            import roslibpy
            self.ros_client = roslibpy.Ros(
                host=settings.rosbridge_host,
                port=settings.rosbridge_port,
            )
            self.ros_client.run()
            logger.info("Connected to rosbridge at %s:%d",
                        settings.rosbridge_host, settings.rosbridge_port)
            return True
        except Exception as e:
            logger.error("Failed to connect to rosbridge: %s", e)
            await self.ws.send_json({
                "type": "error",
                "payload": {"message": f"Failed to connect to rosbridge: {e}"},
            })
            return False

    def disconnect_rosbridge(self):
        """Disconnect from rosbridge."""
        if self.ros_client:
            try:
                self.ros_client.terminate()
            except Exception:
                pass
            self.ros_client = None

    async def call_service(self, service_name: str, args: dict | None = None) -> dict:
        """Call a ROS service and return the result."""
        if not self.ros_client or not self.ros_client.is_connected:
            return {"error": "Not connected to ROS"}

        import roslibpy
        service = roslibpy.Service(self.ros_client, service_name, "")
        request = roslibpy.ServiceRequest(args or {})

        # Run synchronous call in executor
        loop = asyncio.get_event_loop()
        try:
            result = await loop.run_in_executor(None, service.call, request)
            return result
        except Exception as e:
            logger.error("Service call %s failed: %s", service_name, e)
            return {"error": str(e)}

    def subscribe_topic(self, topic_name: str, callback):
        """Subscribe to a ROS topic."""
        if not self.ros_client or not self.ros_client.is_connected:
            return None

        import roslibpy
        listener = roslibpy.Topic(self.ros_client, topic_name, "")
        listener.subscribe(callback)
        return listener

    async def handle_message(self, data: dict):
        """Handle a message from the browser client."""
        msg_type = data.get("type")

        if msg_type == "attach":
            if not self.ros_client or not self.ros_client.is_connected:
                connected = await self.connect_rosbridge()
                if not connected:
                    return

            result = await self.call_service("/alica_debug/attach")
            if "error" not in result:
                self.attached = True
                await self.ws.send_json({
                    "type": "attached",
                    "payload": {"engineVersion": result.get("version", "unknown")},
                })

                # Subscribe to snapshot topic
                def on_snapshot(msg):
                    asyncio.ensure_future(self.ws.send_json({
                        "type": "snapshot",
                        "payload": msg,
                    }))

                self._snapshot_listener = self.subscribe_topic(
                    "/alica_debug/snapshot", on_snapshot
                )

                # Subscribe to breakpoint_hit topic
                def on_bp_hit(msg):
                    asyncio.ensure_future(self.ws.send_json({
                        "type": "breakpoint_hit",
                        "payload": msg,
                    }))

                self.subscribe_topic("/alica_debug/breakpoint_hit", on_bp_hit)

            else:
                await self.ws.send_json({
                    "type": "error",
                    "payload": {"message": result["error"]},
                })

        elif msg_type == "detach":
            await self.call_service("/alica_debug/detach")
            self.attached = False
            self.disconnect_rosbridge()
            await self.ws.send_json({"type": "detached"})

        elif msg_type == "pause":
            await self.call_service("/alica_debug/pause")
            await self.ws.send_json({"type": "paused"})

        elif msg_type == "resume":
            await self.call_service("/alica_debug/resume")
            await self.ws.send_json({"type": "resumed"})

        elif msg_type == "step":
            await self.call_service("/alica_debug/step")
            await self.ws.send_json({"type": "stepped"})

        elif msg_type == "set_breakpoint":
            payload = data.get("payload", {})
            result = await self.call_service("/alica_debug/set_breakpoint", {
                "type": payload.get("type", ""),
                "target_id": payload.get("targetId", ""),
            })
            if "breakpoint_id" in result:
                await self.ws.send_json({
                    "type": "breakpoint_set",
                    "payload": {"breakpointId": result["breakpoint_id"]},
                })

        elif msg_type == "clear_breakpoint":
            payload = data.get("payload", {})
            await self.call_service("/alica_debug/clear_breakpoint", {
                "breakpoint_id": payload.get("breakpointId", ""),
            })

        elif msg_type == "read_blackboard":
            payload = data.get("payload", {})
            result = await self.call_service("/alica_debug/read_blackboard", {
                "running_plan_id": payload.get("runningPlanId", ""),
            })
            await self.ws.send_json({
                "type": "blackboard_values",
                "payload": {
                    "runningPlanId": payload.get("runningPlanId", ""),
                    "entries": result.get("entries", []),
                },
            })

        elif msg_type == "write_blackboard":
            payload = data.get("payload", {})
            await self.call_service("/alica_debug/write_blackboard", {
                "running_plan_id": payload.get("runningPlanId", ""),
                "key": payload.get("key", ""),
                "value_json": json.dumps(payload.get("value")),
            })

        elif msg_type == "force_transition":
            payload = data.get("payload", {})
            await self.call_service("/alica_debug/force_transition", {
                "transition_id": payload.get("transitionId", ""),
            })

        else:
            await self.ws.send_json({
                "type": "error",
                "payload": {"message": f"Unknown message type: {msg_type}"},
            })


@router.websocket("/ws/debug")
async def debug_websocket(ws: WebSocket):
    """WebSocket endpoint for debug sessions."""
    await ws.accept()
    session = DebugSession(ws)

    try:
        while True:
            data = await ws.receive_json()
            await session.handle_message(data)
    except WebSocketDisconnect:
        logger.info("Debug client disconnected")
    except Exception as e:
        logger.error("Debug WebSocket error: %s", e)
    finally:
        if session.attached:
            try:
                await session.call_service("/alica_debug/detach")
            except Exception:
                pass
        session.disconnect_rosbridge()

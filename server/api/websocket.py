import asyncio
from fastapi import APIRouter, WebSocket, WebSocketDisconnect
from server.models.schemas import TelemetryFrame

router = APIRouter()


def same_origin(connection):
    origin = connection.headers.get("origin")
    scheme = "https" if connection.url.scheme in ("https", "wss") else "http"
    return origin is None or origin == f"{scheme}://{connection.headers.get('host')}"


@router.websocket("/ws/telemetry")
async def telemetry_socket(socket: WebSocket):
    if not socket.client or not socket.app.state.settings.trusts(socket.client.host) or not same_origin(socket):
        await socket.close(code=1008)
        return
    await socket.accept()
    try:
        while True:
            await socket.send_json(TelemetryFrame.model_validate(socket.app.state.robot.snapshot()).model_dump(mode="json"))
            # Receive-side detection ensures a closed tab does not leak a task.
            try:
                await asyncio.wait_for(socket.receive_text(), timeout=0.1)
            except asyncio.TimeoutError:
                pass
    except (WebSocketDisconnect, RuntimeError):
        pass

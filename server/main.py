import asyncio
import logging
import socket
import time
from contextlib import asynccontextmanager
from pathlib import Path

from fastapi import FastAPI, Request
from fastapi.responses import FileResponse, JSONResponse
from fastapi.staticfiles import StaticFiles
from server.api.routes import router
from server.api.websocket import router as ws_router, same_origin
from server.config import Settings
from server.services.robot_service import RobotService

STATIC = Path(__file__).parent / "static"


def _enable_tcp_nodelay():
    """Disable Nagle on Uvicorn client sockets so split header/body writes do not stall 200 ms."""
    try:
        from uvicorn.protocols.http.h11_impl import H11Protocol
    except ImportError:
        return
    if getattr(H11Protocol.connection_made, "_nodelay_patched", False):
        return
    orig = H11Protocol.connection_made

    def connection_made(self, transport):
        sock = transport.get_extra_info("socket")
        if sock is not None:
            try:
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            except OSError:
                pass
        return orig(self, transport)

    connection_made._nodelay_patched = True
    H11Protocol.connection_made = connection_made


def create_app(settings=None, clock=time.monotonic):
    _enable_tcp_nodelay()
    logging.basicConfig(level=logging.INFO, format="%(message)s")
    settings = settings or Settings.from_env()
    robot = RobotService(settings, clock)

    @asynccontextmanager
    async def lifespan(app):
        logging.getLogger("SERVER").info("[SERVER][INFO] Ubuntu gateway started; waiting for ESP32")
        async def expire_commands():
            while True:
                robot.snapshot()
                await asyncio.sleep(0.025)
        task = asyncio.create_task(expire_commands())
        try:
            yield
        finally:
            robot.stop("Server shutdown")
            task.cancel()
            try:
                await task
            except asyncio.CancelledError:
                pass

    app = FastAPI(title="DynamuhSim LAN gateway", version="0.3.0", lifespan=lifespan)
    app.state.settings, app.state.robot = settings, robot
    device_log_at = {}

    @app.middleware("http")
    async def lan_only(request: Request, call_next):
        if not request.client or not settings.trusts(request.client.host):
            return JSONResponse({"detail": "Trusted LAN only"}, status_code=403)
        if request.method not in ("GET", "HEAD", "OPTIONS") and not same_origin(request):
            return JSONResponse({"detail": "Cross-origin control forbidden"}, status_code=403)
        started = time.monotonic()
        response = await call_next(request)
        if request.url.path in ("/api/device/command", "/api/device/telemetry"):
            elapsed_ms = int((time.monotonic() - started) * 1000)
            response.headers["X-Server-Duration-Ms"] = str(elapsed_ms)
            # Do not log headers, tokens, payloads or arbitrary URL query strings.
            key = (request.url.path, response.status_code >= 400)
            now = time.monotonic()
            if (elapsed_ms >= 200 or response.status_code >= 400) and now - device_log_at.get(key, -float("inf")) >= 5:
                device_log_at[key] = now
                logging.getLogger("DEVICE").warning(
                    "[DEVICE][WARN] peer=%s path=%s status=%d handler_ms=%d",
                    request.client.host, request.url.path, response.status_code, elapsed_ms)
        response.headers["Cache-Control"] = "no-store"
        response.headers["X-Content-Type-Options"] = "nosniff"
        response.headers["Content-Security-Policy"] = "default-src 'self'; connect-src 'self'; frame-ancestors 'none'"
        return response

    app.include_router(router)
    app.include_router(ws_router)
    app.mount("/static", StaticFiles(directory=STATIC), name="static")

    @app.get("/", include_in_schema=False)
    async def index():
        return FileResponse(STATIC / "index.html")

    return app

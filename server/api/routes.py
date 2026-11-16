import secrets
from uuid import UUID

from fastapi import APIRouter, Depends, Header, HTTPException, Request
from server.models.schemas import (
    Acknowledgement, Command, DeviceTelemetry, HealthResponse,
    ImuResponse, MotorsResponse, MoveRequest, StatusResponse,
)

router = APIRouter(prefix="/api")


async def device_auth(request: Request, authorization: str = Header(default="")):
    expected = "Bearer " + request.app.state.settings.device_token
    if not secrets.compare_digest(authorization.encode(), expected.encode()):
        raise HTTPException(401, "Invalid device token", headers={"WWW-Authenticate": "Bearer"})


@router.get("/status", response_model=StatusResponse)
async def status(request: Request):
    return request.app.state.robot.snapshot()["status"]


@router.get("/imu", response_model=ImuResponse)
async def imu(request: Request):
    return request.app.state.robot.snapshot()["imu"]


@router.get("/motors", response_model=MotorsResponse)
async def motors(request: Request):
    return request.app.state.robot.snapshot()["motors"]


@router.post("/move", response_model=Command)
async def move(body: MoveRequest, request: Request):
    return request.app.state.robot.move(body)


@router.post("/stop", response_model=Command)
async def stop(request: Request):
    return request.app.state.robot.stop()


@router.get("/health", response_model=HealthResponse)
async def health(request: Request):
    state = request.app.state.robot.snapshot()["status"]
    return {"ok": True, "service": "DynamuhSim Ubuntu gateway", "version": "0.3.0",
            "phase": 3, "firmware_link_implemented": True,
            "uptime_ms": state["uptime_ms"], "error": state["error"]}


@router.get("/device/command", dependencies=[Depends(device_auth)], response_model=Command)
async def command(request: Request, device_session: UUID, require_stop: bool = False):
    return request.app.state.robot.poll(device_session, require_stop=require_stop)


@router.post("/device/telemetry", dependencies=[Depends(device_auth)], response_model=Acknowledgement)
async def telemetry(body: DeviceTelemetry, request: Request):
    return request.app.state.robot.receive(body)

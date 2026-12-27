"""Pydantic request bodies for the REST API."""

from typing import Optional

from pydantic import BaseModel


class ConnectBody(BaseModel):
    port: Optional[str] = None


class FsmJumpBody(BaseModel):
    target: int


class CalibStartBody(BaseModel):
    procedure: int


class CalibRecordBody(BaseModel):
    record: int  # 0 = all records for unity


class ConfigSetBody(BaseModel):
    version: int
    source: str  # "measured" or "unity"
    bytes_b64: str


class LogWipeBody(BaseModel):
    token: str


class PadTemperatureBody(BaseModel):
    celsius: Optional[float] = None  # None returns to the barometer's figure


class StreamSubscribeBody(BaseModel):
    sources: list[int]  # flightlog record type ids. [] to stop stream


class PyroTestModeBody(BaseModel):
    enter: bool


class PyroFireBody(BaseModel):
    charge: int
    token: str


class FlashTargetBody(BaseModel):
    kind: str  # "console" or "dfu"
    port: Optional[str] = None
    serial: Optional[str] = None
    path: Optional[str] = None


class FlashBody(BaseModel):
    target: Optional[FlashTargetBody] = None  # None only builds
    build_role: Optional[str] = None  # "flight" or "ground"
    file_b64: Optional[str] = None
    override: bool = False  # Flash even though the image is not known to match the board


# config::Source (Core/Storage/config_types.h): kMissing=0, kMeasured=1, kUnity=2, kStale=3
SOURCE_TAGS = {"measured": 1, "unity": 2}

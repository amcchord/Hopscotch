"""Host-side tooling for the Hopscotch Bluetooth link (see docs/LINK_PROTOCOL.md).

Main entry points (docs/AGENT_TESTING.md has a worked example):

- `RobotLink` (client.py): bridge session, auth, status, telemetry streams,
  verified saved-run download and link OTA.
- `VirtualTransmitter` (rc.py): 50 Hz virtual RC with safe helpers.
- `BridgeConnection` (transport.py): COBS packet transport to the Core2 bridge.
- `wifi.download_log_bin`: the same verified .bal over Wi-Fi.
"""
from . import protocol
from .client import LiveSample, RobotLink, TelemetryQueue, connect, decode_sample
from .errors import (AuthError, BridgeError, ControlDenied, ControlRevoked, ImageError, LinkClosed,
                     LinkDisconnected, LinkError, LinkTimeout, LogIntegrityError, OtaError, RobotRefused,
                     VersionMismatch)
from .rc import VirtualTransmitter
from .transport import BridgeConnection, detect_port

__all__ = [
    "protocol", "RobotLink", "VirtualTransmitter", "BridgeConnection", "LiveSample", "TelemetryQueue",
    "connect", "decode_sample", "detect_port", "AuthError", "BridgeError", "ControlDenied", "ControlRevoked",
    "ImageError", "LinkClosed", "LinkDisconnected", "LinkError", "LinkTimeout", "LogIntegrityError",
    "OtaError", "RobotRefused", "VersionMismatch",
]

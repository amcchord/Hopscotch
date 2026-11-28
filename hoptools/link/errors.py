"""Typed exceptions for the Hopscotch link host tools."""
from __future__ import annotations

from .protocol import Code, RcReason, Type


def _type_name(value: int | None) -> str:
    if value is None:
        return "request"
    try:
        return Type(value).name
    except ValueError:
        return f"0x{value:02x}"


class LinkError(Exception):
    """Base class for every link failure."""


class LinkClosed(LinkError):
    """The serial/TCP connection to the bridge is closed or failed."""


class LinkDisconnected(LinkError):
    """The bridge reported that the BLE connection to the robot dropped."""


class LinkTimeout(LinkError, TimeoutError):
    """No reply arrived in time."""


class BridgeError(LinkError):
    """The Core2 bridge reported an error or could not be found."""


class VersionMismatch(LinkError):
    """The robot speaks a different link protocol version."""


class AuthError(LinkError):
    """Authentication failed or no token is available."""


class RobotRefused(LinkError):
    """The robot answered a request with a non-Ok Result code."""

    def __init__(self, code: int, text: str = "", for_type: int | None = None):
        self.code = code
        self.text = text
        self.for_type = for_type
        try:
            name = Code(code).name
        except ValueError:
            name = str(code)
        detail = f": {text}" if text else ""
        super().__init__(f"robot refused {_type_name(for_type)} ({name}){detail}")


class ControlDenied(RobotRefused):
    """RcTake was denied, or link control was revoked."""

    def __init__(self, reason: int, text: str = ""):
        self.reason = reason
        try:
            name = RcReason(reason).name.lower()
        except ValueError:
            name = f"reason_{reason}"
        super().__init__(Code.NOT_ALLOWED, text or name, Type.RC_TAKE)
        self.reason_name = name
        self.args = (f"{self.VERB}: {text or name}",)

    VERB = "link control denied"


class ControlRevoked(ControlDenied):
    """Link control was taken back (radio override, timeout, disarm, disconnect...)."""

    VERB = "link control revoked"


class LogIntegrityError(LinkError):
    """A downloaded saved run failed size, CRC-32 or BAL2 checksum verification."""


class ImageError(LinkError, ValueError):
    """A firmware image failed host-side validation."""


class OtaError(LinkError):
    """A firmware update failed or could not be verified."""

"""Test-area camera (UniFi Protect "Project Camera"): snapshots, recordings, telemetry sync.

    from hoptools.camera import ProjectCamera
    cam = ProjectCamera()
    cam.snapshot("output/camera/now.jpg", width=1280)
    with cam.record(label="trial") as rec:      # output/camera/<UTC>Z_trial/video.mkv + recording.json
        rec.note("drive 0.1 sent")

Command line: ``./hop camera --help``. Guide: docs/CAMERA.md.
"""
from .protect import CameraError, CameraInfo, ProjectCamera, ProtectClient, api_key, redact
from .recorder import CameraRecorder, calibrate
from .timing import Telemetry, VideoClock, load_jsonl, load_recording

__all__ = ["CameraError", "CameraInfo", "ProjectCamera", "ProtectClient", "api_key", "redact", "CameraRecorder",
           "calibrate", "Telemetry", "VideoClock", "load_jsonl", "load_recording"]

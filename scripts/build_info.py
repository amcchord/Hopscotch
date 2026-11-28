"""PlatformIO pre-build script: embed the source identity in the firmware.

Defines HOP_GIT_SHA as the 9-character commit, with "+dirty" when tracked files differ
from it. /api/info and the Bluetooth HelloRsp report it, so "what is installed"
is answered by the robot itself rather than by the checkout's HEAD.
"""
import subprocess

Import("env")  # noqa: F821  (provided by PlatformIO/SCons)


def git(*args):
    try:
        return subprocess.run(["git", *args], cwd=env.subst("$PROJECT_DIR"), capture_output=True,  # noqa: F821
                              text=True, timeout=10, check=True).stdout.strip()
    except Exception:
        return ""


sha = git("rev-parse", "--short=9", "HEAD") or "unknown"
if git("status", "--porcelain", "--untracked-files=no"):
    sha += "+dirty"
env.Append(CPPDEFINES=[("HOP_GIT_SHA", env.StringifyMacro(sha))])  # noqa: F821
print(f"Hopscotch build identity: {sha}")

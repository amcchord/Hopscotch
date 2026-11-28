"""PlatformIO post-script: stamp the bridge firmware with its Git identity.

Defines BRIDGE_GIT_SHA (short SHA, "+" when tracked files are modified) for
the project sources only, so library objects are not rebuilt on every commit.
The value is reported in the hello event and on the details page.
"""
import subprocess

Import("env", "projenv")  # noqa: F821  (provided by PlatformIO/SCons)


def git(*args):
    try:
        return subprocess.check_output(
            ["git", *args], cwd=env.subst("$PROJECT_DIR"), stderr=subprocess.DEVNULL  # noqa: F821
        ).decode().strip()
    except Exception:
        return ""


sha = git("rev-parse", "--short=8", "HEAD") or "unknown"
if git("status", "--porcelain", "--untracked-files=no"):
    sha += "+"
projenv.Append(CPPDEFINES=[("BRIDGE_GIT_SHA", env.StringifyMacro(sha))])  # noqa: F821

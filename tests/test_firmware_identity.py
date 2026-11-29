"""hop build refuses to package a binary whose embedded git identity is stale."""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from hoptools.firmware import embedded_identity_check  # noqa: E402
from hoptools.link.errors import ImageError  # noqa: E402

COMMIT = "f5d8b4a89c1ef231b44d8f93868b607d240b6527"


class EmbeddedIdentityTests(unittest.TestCase):
    def test_matching_identity_passes(self):
        embedded_identity_check(b"..HOPSCOTCH_GIT=f5d8b4a89\0..", dict(source_commit=COMMIT, dirty=False))
        embedded_identity_check(b"..HOPSCOTCH_GIT=f5d8b4a89+dirty\0", dict(source_commit=COMMIT, dirty=True))

    def test_images_without_marker_are_not_checked(self):
        embedded_identity_check(b"\xe9 older firmware", dict(source_commit=COMMIT, dirty=False))

    def test_stale_or_dirty_mismatch_is_refused(self):
        for embedded, dirty in ((b"40edc88a4+dirty", False), (b"f5d8b4a89", True), (b"unknown", False)):
            with self.assertRaises(ImageError):
                embedded_identity_check(b"HOPSCOTCH_GIT=" + embedded + b"\0", dict(source_commit=COMMIT, dirty=dirty))


if __name__ == "__main__":
    unittest.main()

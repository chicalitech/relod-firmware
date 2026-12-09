"""Exercise the actual SCons identity hook without requiring a board or SCons."""
import json
from pathlib import Path
import runpy
import tempfile
import unittest
from unittest.mock import patch
import sys

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "scripts"))
import package_firmware


class DisplayBuildTest(unittest.TestCase):
    def identity(self, panel=None, environment="sparkfun_c6"):
        with tempfile.TemporaryDirectory() as tmp:
            build = Path(tmp)
            options = {"board": "sparkfun_esp32c6_thing_plus"}
            if panel is not None:
                options["custom_epd"] = panel
            class BuildEnv:
                added = {}
                def subst(self, value):
                    return {"$PROJECT_DIR": str(REPO / "relod_sparkfun_v8_0"),
                            "$PIOENV": environment, "$BUILD_DIR": str(build)}[value]
                def GetProjectOption(self, key, default=None):
                    return options.get(key, default)
                def Append(self, **kwargs):
                    self.added.update(kwargs)
            env = BuildEnv()
            with patch.object(package_firmware, "source_identity", return_value=("8.1.0", "a" * 40, "dirty")):
                runpy.run_path(str(REPO / "relod_sparkfun_v8_0/extra_scripts/release_identity.py"),
                               init_globals={"env": env, "Import": lambda name: None})
            header = (build / "generated/release_identity_generated.h").read_text()
            values = dict(line.split(" ", 2)[1:] for line in header.splitlines() if line.startswith("#define "))
            return {key: json.loads(value) for key, value in values.items()}, env.added

    def test_existing_build_retains_legacy_profile(self):
        identity, flags = self.identity()
        self.assertEqual(identity["RELOD_HARDWARE_PROFILE"], "relod-6514-v1")
        self.assertEqual(flags["CPPDEFINES"], [("RELOD_EPD_JD79661", 0)])
        self.assertIn("|relod-6514-v1|sparkfun_c6|", identity["RELOD_RELEASE_MARKER"])

    def test_new_panel_identity_and_driver_selection_agree(self):
        for target in ("sparkfun_c6_jd79661", "sparkfun_c6_jd79661_debug"):
            with self.subTest(target=target):
                identity, flags = self.identity("jd79661", target)
                self.assertEqual(identity["RELOD_HARDWARE_PROFILE"], "relod-6514-jd79661-v1")
                self.assertEqual(flags["CPPDEFINES"], [("RELOD_EPD_JD79661", 1)])
                self.assertIn(f"|relod-6514-jd79661-v1|{target}|", identity["RELOD_RELEASE_MARKER"])

    def test_misspelled_panel_fails_instead_of_silently_building_old_driver(self):
        with self.assertRaisesRegex(ValueError, "Unsupported custom_epd"):
            self.identity("jd7966l")


if __name__ == "__main__":
    unittest.main()

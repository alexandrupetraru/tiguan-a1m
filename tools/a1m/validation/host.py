"""Run native tests with an isolated shared-memory params path on macOS."""
import unittest
from tempfile import TemporaryDirectory
from unittest.mock import patch
from openpilot.common.hardware.hw import Paths


if __name__ == "__main__":
  with TemporaryDirectory() as root, patch.object(Paths, 'shm_path', return_value=root):
    loader = unittest.defaultTestLoader
    tests = unittest.TestSuite([loader.discover("openpilot/selfdrive/controls/tests", top_level_dir="."),
                                loader.loadTestsFromNames(["openpilot.a1m.tests.test_integration",
                                                           "openpilot.a1m.tests.test_object_shadow",
                                                           "openpilot.a1m.tests.test_object_coverage",
                                                           "openpilot.a1m.tests.test_longitudinal_audit",
                                                           "openpilot.selfdrive.navigation.tests.test_navigation",
                                                           "openpilot.selfdrive.ui.tests.test_translations",
                                                           "openpilot.common.tests.test_params"])])
    result = unittest.TextTestRunner(verbosity=2).run(tests)
    raise SystemExit(int(not result.wasSuccessful()))

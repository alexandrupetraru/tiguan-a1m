import os
import shutil
import subprocess
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import Mock, patch

from openpilot.system.updated import updated


class TestUpdater(unittest.TestCase):
  def setUp(self):
    root = Path(self.enterContext(TemporaryDirectory()))
    self.remote, self.live, self.overlay, self.final = (root / name for name in ("origin", "live", "overlay", "final"))
    self.marker = self.final / ".overlay_consistent"
    self.enterContext(patch.dict(os.environ, GIT_ALLOW_PROTOCOL="file", GIT_CONFIG_GLOBAL=os.devnull, GIT_CONFIG_NOSYSTEM="1"))
    self.enterContext(patch.multiple(updated, BASEDIR=str(self.live), OVERLAY_MERGED=str(self.overlay), FINALIZED=str(self.final),
                                     AGNOS=False, Params=Mock()))
    self.enterContext(patch.object(os, "sync", create=True))
    self.finalize = self.enterContext(patch.object(updated, "finalize_update", side_effect=self.stage))
    self.branch = "test/updates"
    updated.run(["git", "init", "-b", self.branch, str(self.remote)])
    self.advance()
    for dest in (self.live, self.overlay):
      updated.run(["git", "clone", "--no-hardlinks", str(self.remote), str(dest)])
    self.u = updated.Updater()
    self.u.params.get.side_effect = lambda key: self.branch

  def advance(self):
    updated.run(["git", "-c", "user.name=Test", "-c", "user.email=test@example.com", "commit", "--allow-empty", "-m", "update"], str(self.remote))

  def stage(self):
    if self.final.exists():
      shutil.rmtree(self.final)
    shutil.copytree(self.overlay, self.final)
    self.marker.touch()

  def test_current_skips_download(self):
    self.u.check_for_update()
    with patch.object(updated, "run", wraps=updated.run) as run:
      self.assertFalse(self.u.fetch_update())
      self.assertTrue(all(call.args[0][:2] == ["git", "rev-parse"] for call in run.call_args_list))
    self.finalize.assert_not_called()
    self.u.params.put.assert_not_called()

  def test_new_commit_stages_once(self):
    self.advance()
    self.u.check_for_update()
    self.assertTrue(self.u.update_available)
    self.assertTrue(self.u.fetch_update())
    self.u.check_for_update()
    self.assertTrue(self.u.update_ready)
    self.assertFalse(self.u.fetch_update())
    self.finalize.assert_called_once()
    self.assertNotEqual(self.u.get_commit_hash(str(self.live)), self.u.get_commit_hash(str(self.final)))

  def test_retry_after_interrupted_finalize(self):
    self.advance()
    self.u.check_for_update()
    with patch.object(updated, "finalize_update", side_effect=OSError("interrupted")), self.assertRaises(OSError):
      self.u.fetch_update()
    self.assertFalse(self.marker.exists())
    self.u.check_for_update()
    self.assertTrue(self.u.fetch_update())
    self.assertTrue(self.u.update_ready)

  def test_same_commit_branch_switch_then_cancel(self):
    previous = self.branch
    self.branch = "other"
    updated.run(["git", "branch", self.branch], str(self.remote))
    self.u.check_for_update()
    self.assertTrue(self.u.fetch_update())
    self.assertTrue(self.u.update_ready)
    self.branch = previous
    self.u.check_for_update()
    self.assertFalse(self.marker.exists())
    self.assertFalse(self.u.fetch_update())

  def test_replaced_tip_invalidates_staging(self):
    self.advance()
    self.u.check_for_update()
    self.assertTrue(self.u.fetch_update())
    self.advance()
    self.u.check_for_update()
    self.assertFalse(self.marker.exists())
    self.assertTrue(self.u.update_available)
    self.assertTrue(self.u.fetch_update())
    self.assertTrue(self.u.update_ready)

  def test_tip_moves_during_fetch(self):
    self.advance()
    self.u.check_for_update()
    self.advance()
    with self.assertRaisesRegex(RuntimeError, "changed during fetch"):
      self.u.fetch_update()
    self.finalize.assert_not_called()
    self.u.check_for_update()
    self.assertTrue(self.u.fetch_update())

  def test_selection_changes_during_finalize(self):
    def switch_after_copy():
      self.stage()
      self.branch = "other"

    self.advance()
    updated.run(["git", "branch", "other"], str(self.remote))
    self.u.check_for_update()
    self.finalize.side_effect = switch_after_copy
    with self.assertRaisesRegex(RuntimeError, "does not match"):
      self.u.fetch_update()
    self.assertFalse(self.marker.exists())
    self.assertTrue(self.u.update_available)

  def test_missing_target_and_unreachable_origin_are_errors(self):
    self.branch = "missing"
    with self.assertRaisesRegex(RuntimeError, "missing from origin"):
      self.u.check_for_update()
    self.assertNotIn(self.branch, self.u.branches)
    with self.assertRaisesRegex(RuntimeError, "No remote commit"):
      self.u.fetch_update()
    self.remote.rename(self.remote.with_name("offline"))
    with self.assertRaises(subprocess.CalledProcessError):
      self.u.check_for_update()
    self.assertFalse(self.u.has_internet)
    self.finalize.assert_not_called()

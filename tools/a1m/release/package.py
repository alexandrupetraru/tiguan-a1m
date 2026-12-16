"""Build reversible source deltas and prove both directions against Git trees in disposable indexes."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
import zipfile
from tools.a1m.upstream.audit import BASE, DBC_BASE, audit, git


def delta(folder, base):
  if git('status', '--porcelain', '--untracked-files=no', cwd=folder):
    raise ValueError(f'uncommitted changes under {folder}')
  patch = subprocess.check_output(['git', 'diff', '--binary', '--full-index', '--no-ext-diff', base, 'HEAD'], cwd=folder)
  with TemporaryDirectory() as tmp:
    env = dict(os.environ, GIT_INDEX_FILE=str(Path(tmp) / 'index'))

    def run(*args, data=None):
      return subprocess.check_output(['git', *args], cwd=folder, env=env, input=data).decode().strip()

    run('read-tree', base)
    for flags, ref in (([], 'HEAD'), (['--reverse'], base)):
      run('apply', '--cached', '--binary', *flags, '-', data=patch)
      if run('write-tree') != git('rev-parse', ref + '^{tree}', cwd=folder):
        raise ValueError(f'failed to reconstruct {ref}')
  return patch


def package(path):
  manifest = audit()
  files = {'openpilot.patch': delta('.', BASE), 'opendbc.patch': delta('opendbc_repo', DBC_BASE)}
  manifest.update(opendbc_base=DBC_BASE, live_install=False, rollback_verified='source trees only',
                  sha256={k: hashlib.sha256(v).hexdigest() for k, v in files.items()})
  files['manifest.json'] = json.dumps(manifest, indent=2, sort_keys=True).encode()
  files['README.md'] = Path('docs/a1m/RECOVERY.md').read_bytes()
  with zipfile.ZipFile(path, 'x') as out:
    for name, body in files.items():
      out.writestr(zipfile.ZipInfo(name), body, compress_type=zipfile.ZIP_DEFLATED)
  print(hashlib.sha256(path.read_bytes()).hexdigest(), path)


if __name__ == '__main__':
  parser = argparse.ArgumentParser()
  parser.add_argument("output", type=Path)
  package(parser.parse_args().output)

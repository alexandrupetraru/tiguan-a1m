"""Read-only pin, model and upstream overlap check. Run from repository root."""
import argparse
import hashlib
import json
import subprocess

BASE = '8773a6b3f7a92479638e2e97829a10d067f61e27'
DBC_BASE = '66b4002800e30b0ca28f91f73e7dd872da147c76'


def git(*args, cwd='.'):
  return subprocess.check_output(['git', *args], cwd=cwd).decode().strip()


def links(ref):
  return {line.split()[3]: line.split()[2] for line in git('ls-tree', ref).splitlines() if line.startswith('160000 ')}


def audit(target=BASE):
  dest = git('rev-parse', '--verify', '--end-of-options', target + '^{commit}')
  local = set(git('diff', '--name-only', BASE, 'HEAD').splitlines())
  incoming = set(git('diff', '--name-only', BASE, dest).splitlines())
  upstream = links(dest)
  pins = links('HEAD')
  for path, sha in pins.items():
    if git('rev-parse', 'HEAD', cwd=path) != sha:
      raise ValueError(f'wrong checkout for {path}')
  models = {}
  for name in git('ls-tree', '-r', '--name-only', BASE, 'openpilot/selfdrive/modeld/models').splitlines():
    if not name.endswith(('.pkl', '.onnx')):
      continue
    pointer = git('show', f'{BASE}:{name}')
    sha = pointer.split('oid sha256:')[1].splitlines()[0]
    with open(name, 'rb') as model:
      if hashlib.file_digest(model, 'sha256').hexdigest() != sha:
        raise ValueError(f'wrong model content for {name}')
    models[name] = sha
  return {'base': BASE, 'head': git('rev-parse', 'HEAD'), 'target': dest, 'pins': pins, 'models': models,
          'shared_paths': sorted(local & incoming),
          'dependency_changes': {k: v for k, v in upstream.items() if links(BASE).get(k) != v},
          'removed_dependencies': sorted(links(BASE).keys() - upstream.keys()),
          'requires_review': dest != BASE}


if __name__ == '__main__':
  parser = argparse.ArgumentParser()
  parser.add_argument('target', nargs='?', default=BASE)
  print(json.dumps(audit(parser.parse_args().target), indent=2))

#!/usr/bin/env python3
"""Create a source delivery without exporting runtime files or credentials."""
import argparse
import datetime
import hashlib
import json
import os
from pathlib import Path
import re
import stat
import zipfile

ROOT = Path(__file__).resolve().parents[1]
ROOT_FILES = {
    'README.md', 'CONTRIBUTING.md', 'AGENTS.md', 'CHANGELOG.md', 'package.json',
    'package-lock.json', '.gitignore', 'requirements-dev.txt', 'requirements-video.txt',
    'requirements-windows.txt',
}
SOURCE_DIRS = (
    'm20', 'bridge', 'platform_web', 'models', 'reference', 'tests',
    'windows', 'scripts', 'tools', 'native', 'docs',
)
SKIP_DIRS = {'__pycache__', 'venv', 'node_modules', 'dist', 'userdata', 'screenshots'}
SOURCE_SUFFIXES = {
    '.py', '.cmd', '.command', '.sh', '.ps1', '.cpp', '.h', '.hpp',
    '.js', '.cjs', '.mjs', '.css', '.html', '.md', '.txt', '.svg', '.urdf', '.stl',
}
# New media, models and configuration files must be reviewed before shipping.
ASSETS = {
    'bridge/calibration.example.json', 'docs/images/navigation-demo.png',
    'models/sources.json', 'models/yolo11n.pt', 'models/yolo12n.pt', 'models/ppe.pt',
    'models/samples/persons.jpg', 'reference/people_counter/botsort.yaml',
    'tests/fixtures/video/camera-codec-fixture.mp4',
}
PRIVATE_KEY = re.compile(rb'-----BEGIN (?:[A-Z0-9]+ )*PRIVATE KEY-----')


def _local_name(name):
    lower = name.lower()
    return (lower.startswith(('.', 'id_ed25519', 'id_rsa', 'id_ecdsa', 'id_dsa'))
            or '.local.' in lower or lower in SKIP_DIRS)


def source_files(root=ROOT):
    result = {root / name for name in ROOT_FILES}
    for pattern in ('*.py', '*.cmd', '*.command'):
        result.update(p for p in root.glob(pattern) if not _local_name(p.name))
    for directory in SOURCE_DIRS:
        top = root / directory
        if top.is_symlink():
            continue
        for base, dirs, files in os.walk(top):
            dirs[:] = [name for name in dirs if not _local_name(name)]
            for name in files:
                if _local_name(name):
                    continue
                path = Path(base) / name
                if path.suffix.lower() in SOURCE_SUFFIXES or path.relative_to(root).as_posix() in ASSETS:
                    result.add(path)
    return sorted(p for p in result if not p.is_symlink() and p.is_file())


def _write_member(archive, name, content):
    # ZipFile.writestr(str, data) defaults to 0600. Normalize even when the
    # source was extracted on Windows, where permission bits are unavailable.
    info = zipfile.ZipInfo(name, datetime.datetime.now().timetuple()[:6])
    info.create_system = 3
    mode = 0o755 if name.endswith('.command') else 0o644
    info.external_attr = (stat.S_IFREG | mode) << 16
    archive.writestr(info, content, compress_type=zipfile.ZIP_DEFLATED, compresslevel=6)


def build(destination, root=ROOT):
    destination = Path(destination)
    destination.parent.mkdir(parents=True, exist_ok=True)
    snapshot = []
    for path in source_files(root):
        content = path.read_bytes()
        name = path.relative_to(root).as_posix()
        if PRIVATE_KEY.search(content):
            raise ValueError('Refusing private key material: ' + name)
        snapshot.append((path, name, content, hashlib.sha256(content).hexdigest()))
    manifest = dict(
        format_version=1, package='m20pro-platform-source',
        created_at=datetime.datetime.now(datetime.timezone(datetime.timedelta(hours=8))).isoformat(),
        verification=dict(source_syntax='checked separately', unpacked_demo='checked separately',
                          windows_native='NOT_TESTED'),
        exclusions=['runtime profiles/tokens/private keys', 'real maps', 'logs/camera recordings',
                    'real site replay fixtures', 'venvs', 'node_modules', 'debug handoffs'],
        files=[dict(path=name, bytes=len(content), sha256=digest) for _, name, content, digest in snapshot],
    )
    prefix = 'M20Pro-Platform/'
    with zipfile.ZipFile(destination, 'x') as archive:
        for path, name, content, digest in snapshot:
            if hashlib.sha256(path.read_bytes()).hexdigest() != digest:
                raise RuntimeError('Source changed during packaging: ' + name)
            _write_member(archive, prefix + name, content)
        _write_member(archive, prefix + 'release-manifest.json',
                      json.dumps(manifest, ensure_ascii=False, indent=2))
    digest = hashlib.sha256(destination.read_bytes()).hexdigest()
    destination.with_suffix(destination.suffix + '.sha256').write_text(digest + '  ' + destination.name + '\n')
    print(json.dumps(dict(zip=str(destination.resolve()), files=len(snapshot) + 1,
                          bytes=destination.stat().st_size, sha256=digest), ensure_ascii=False))


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('destination')
    build(parser.parse_args().destination)

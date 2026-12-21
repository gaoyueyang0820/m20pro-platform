import contextlib
import hashlib
import importlib.util
import io
import json
from pathlib import Path
import stat
import tempfile
import unittest
import zipfile

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('delivery_builder', ROOT / 'tools/build_delivery.py')
builder = importlib.util.module_from_spec(spec)
spec.loader.exec_module(builder)


class DeliveryBoundaryTests(unittest.TestCase):
    def test_real_replays_and_runtime_profiles_are_not_source_delivery(self):
        keep = {
            'main.py', '.gitignore', 'tests/fixtures/runtime_replay/guard.cjs',
            'tests/fixtures/video/camera-codec-fixture.mp4', 'tests/test_fake.py',
            'bridge/calibration.example.json', 'models/sources.json',
        }
        exclude = {
            'data/connections.json', 'tests/fixtures/runtime_replay/scan.json',
            'tests/fixtures/video/real.mp4', 'bridge/calibration.local.json',
            'bridge/.private/helper.py', 'm20/.env', 'm20/credentials.key',
            'bridge/robot.pem', 'bridge/id_ed25519.txt', 'tools/venv/main.py',
            'tools/node_modules/index.js', 'm20/__pycache__/state.pyc',
            'platform_web/extra.local.js', 'native/sensing.so', '.dev.py',
        }
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            for name in keep | exclude:
                path = root / name
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_text('{}')
            names = {p.relative_to(root).as_posix() for p in builder.source_files(root)}
            self.assertEqual(keep, names)

    def test_zip_manifest_and_executable_launchers(self):
        with tempfile.TemporaryDirectory() as temp, contextlib.redirect_stdout(io.StringIO()):
            root = Path(temp)
            destination = root / 'package.zip'
            prefix = 'M20Pro-Platform/'
            files = {'启动平台.command': 0o755, 'scripts/macos/demo.command': 0o755, 'm20/main.py': 0o644}
            for name in files:
                path = root / name
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_bytes(b'# fixture\n')
            builder.build(destination, root)
            self.assertEqual(destination.with_suffix('.zip.sha256').read_text().split()[0],
                             hashlib.sha256(destination.read_bytes()).hexdigest())
            with zipfile.ZipFile(destination) as archive:
                self.assertIsNone(archive.testzip())
                manifest = json.loads(archive.read(prefix + 'release-manifest.json'))
                self.assertEqual(set(files), {item['path'] for item in manifest['files']})
                for item in manifest['files']:
                    name = item['path']
                    info = archive.getinfo(prefix + name)
                    self.assertEqual(info.create_system, 3)
                    self.assertEqual(stat.S_IMODE(info.external_attr >> 16), files[name])
                    self.assertEqual(hashlib.sha256(archive.read(info)).hexdigest(), item['sha256'])
            with self.assertRaises(FileExistsError):
                builder.build(destination, root)
            (root / 'm20/main.py').write_bytes(b'-----BEGIN ' + b'PRIVATE KEY-----\n')
            with self.assertRaisesRegex(ValueError, 'private key material'):
                builder.build(root / 'invalid.zip', root)
            self.assertFalse((root / 'invalid.zip').exists())


if __name__ == '__main__':
    unittest.main()

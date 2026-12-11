"""Run optional native-radio checks when idle Spinel ESP32 devices are attached."""
import json
import os
from pathlib import Path
import subprocess
import uuid

import pytest

from hardware_devices import available, configured, discover

ROOT = Path(__file__).resolve().parents[1]


def test_native_hardware():
    requested = configured()
    candidates = discover() if requested is None else requested
    candidates = [device for device in candidates if Path(device['port']).exists()]
    if len(candidates) < 2:
        pytest.skip('Fewer than two native ESP32 USB devices are connected')
    candidates = available(candidates)
    if len(candidates) < 2:
        pytest.skip('Fewer than two idle ESP32 USB devices are available')
    distro = os.environ.get('BRIDGE_TEST_ROS_DISTRO', 'jazzy')
    if distro not in ('humble', 'iron', 'jazzy', 'kilted', 'lyrical'):
        raise ValueError('Unsupported BRIDGE_TEST_ROS_DISTRO')
    image = f'udp-now-proxy:{distro}'
    subprocess.run(['docker', 'build', '--build-arg', f'ROS_DISTRO={distro}',
                    '-f', 'bridge_driver/test/Dockerfile', '-t', image, '.'], cwd=ROOT, check=True)
    evidence = ROOT / '.runtime/hardware-tests' / uuid.uuid4().hex
    evidence.mkdir(parents=True)
    devices = [dict(device, port=f'/dev/bridge-test-{index}') for index, device in enumerate(candidates)]
    mapping = device_mapping(candidates, devices)
    rf_load = os.environ.get('BRIDGE_TEST_ADVERTISEMENT_LOAD', '0')
    command = ['docker', 'run', '--rm', '--network', 'none', *mapping,
               '-e', f'BRIDGE_TEST_ADVERTISEMENT_LOAD={rf_load}',
               '-v', f'{ROOT}:/src:ro', '-v', f'{evidence}:/evidence',
               '-e', 'ESP_NOW_TEST_DEVICES=' + json.dumps(devices), image,
               'bash', '-c', 'source /tmp/ws/install/setup.bash && exec python3 -m pytest '
               '-q -o cache_dir=/tmp/pytest-cache --junitxml=/evidence/junit.xml '
               '/src/esp_now/test/test_native_hardware.py']
    (evidence / 'devices.json').write_text(json.dumps(candidates, indent=2))
    subprocess.run(command, cwd=ROOT, check=True)
    if not json.loads((evidence / 'selection.json').read_text()):
        pytest.skip('Fewer than two compatible native Spinel radios responded')


def device_mapping(sources, targets):
    return [item for source, target in zip(sources, targets)
            for item in ('--device', source['port'] + ':' + target['port'])]

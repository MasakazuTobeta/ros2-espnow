"""Run the full hardware-free test matrix from the checkout root."""
import os
from pathlib import Path
import subprocess
import sys

import pytest


ROOT = Path(__file__).resolve().parents[1]
DISTRIBUTIONS = ('humble', 'iron', 'jazzy', 'kilted', 'lyrical')


def run(*args):
    subprocess.run(args, cwd=ROOT, check=True)


@pytest.mark.parametrize('distro', DISTRIBUTIONS)
def test_transport(distro):
    image = f'udp-now-test:{distro}'
    run('docker', 'build', '--build-arg', f'ROS_DISTRO={distro}', '-t', image, 'udp_now')
    run('docker', 'run', '--rm', '--network', 'none', '-e', 'ROS_LOCALHOST_ONLY=1',
        '-v', f'{ROOT}:/src:ro', image, 'bash', '/src/udp_now/test/run.sh')


@pytest.mark.parametrize('distro', DISTRIBUTIONS)
def test_bridge(distro):
    image = f'udp-now-proxy:{distro}'
    run('docker', 'build', '--build-arg', f'ROS_DISTRO={distro}',
        '-f', 'bridge_driver/test/Dockerfile', '-t', image, '.')
    run('bash', 'bridge_driver/test/run-isolated.sh', image)


@pytest.mark.parametrize('target', ('esp32c3', 'esp32s3', 'esp32c6'))
def test_firmware(target, tmp_path):
    output = Path(os.environ.get('FIRMWARE_ARTIFACT_DIR', tmp_path)).resolve()
    output.mkdir(parents=True, exist_ok=True)
    artifacts = ('bootloader/bootloader.bin', 'partition_table/partition-table.bin',
                 'swarmtalk_firmware.bin', 'flasher_args.json')
    run('docker', 'run', '--rm', '--network', 'none', '-v', f'{ROOT}/firmware:/src:ro',
        '-v', f'{output}:/out', 'espressif/idf:release-v5.4', 'bash', '-ec',
        'cp -a /src /tmp/firmware && cd /tmp/firmware && idf.py set-target "$1" && '
        'idf.py build && cd build && shift && cp -- "$@" /out/', 'bash', target, *artifacts)
    for artifact in artifacts:
        assert (output / Path(artifact).name).stat().st_size > 0


def test_complexity():
    run(sys.executable, '-m', 'lizard', '-C', '10', 'bridge_driver/src', 'firmware/common',
        'udp_now/main.cpp', 'communication/communication/driver.py')

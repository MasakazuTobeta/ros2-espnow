"""Run the full hardware-free test matrix from the checkout root."""
import json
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
    run('docker', 'run', '--rm', '--network', 'none',
        '-v', f'{ROOT}:/src:ro', image, 'bash', '/src/tests/ros-entrypoint.sh',
        'bash', '/src/udp_now/test/run.sh')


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
    profile = ''
    if target == 'esp32c6':
        profile = '-D SDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.spinel;sdkconfig.esp_now;sdkconfig.xiao_c6" '
    artifacts = ('bootloader/bootloader.bin', 'partition_table/partition-table.bin',
                 'swarmtalk_firmware.bin', 'flasher_args.json')
    run('docker', 'run', '--rm', '--network', 'none', '-v', f'{ROOT}/esp_now:/src:ro',
        '-v', f'{output}:/out', 'espressif/idf:release-v5.4', 'bash', '-ec',
        'target="$1" && cp -a /src /tmp/esp_now && cd /tmp/esp_now && '
        'idf.py -B build -D SDKCONFIG=/tmp/sdkconfig-spinel '
        f'{profile}-D IDF_TARGET="$target" build && cd build && shift && cp --parents "$@" /out/ && '
        'grep -qx CONFIG_BRIDGE_ESP_NOW=y /tmp/sdkconfig-spinel && '
        '! grep -Ex "CONFIG_ESP_WIFI_(SOFTAP_SUPPORT|ENTERPRISE_SUPPORT|ENABLE_WPA3_SAE|ENABLE_WPA3_OWE_STA)=y" '
        '/tmp/sdkconfig-spinel && '
        'python3 /src/test/check_watchdog_config.py /tmp/sdkconfig-spinel', 'bash', target, *artifacts)
    manifest = json.loads((output / 'flasher_args.json').read_text())
    assert set(manifest['flash_files'].values()) == set(artifacts[:-1])
    for artifact in manifest['flash_files'].values():
        assert (output / artifact).stat().st_size > 0


def test_complexity():
    run(sys.executable, '-m', 'lizard', '-C', '10', 'bridge_driver/src', 'bridge_driver/tools', 'esp_now/common',
        'esp_now/main', 'udp_now/main.cpp')

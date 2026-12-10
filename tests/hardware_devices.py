"""Identify native Espressif USB devices without opening unrelated serial ports."""
import json
import os
from pathlib import Path
import shlex
import stat
import subprocess


def usb_description(tty, device_root):
    for parent in (tty / 'device').resolve().parents:
        if not (parent / 'idVendor').exists():
            continue
        try:
            vendor = (parent / 'idVendor').read_text().strip()
            product_id = (parent / 'idProduct').read_text().strip()
            product = (parent / 'product').read_text().strip()
            mac = (parent / 'serial').read_text().strip().lower()
            valid_mac = len(bytes.fromhex(mac.replace(':', ''))) == 6
        except (OSError, ValueError):
            return None
        if (vendor, product_id) != ('303a', '1001') or not valid_mac:
            return None
        if 'jtag' not in product.lower() or 'serial' not in product.lower():
            return None
        return dict(port=str(device_root / tty.name), mac=mac, description=product)
    return None


def discover(sysfs=Path('/sys/class/tty'), device_root=Path('/dev')):
    devices = [usb_description(tty, device_root) for tty in sorted(sysfs.glob('tty*'))]
    return [device for device in devices if device and Path(device['port']).exists()]


def process_devices(proc=Path('/proc')):
    used = set()
    for process in proc.glob('[0-9]*'):
        try:
            descriptors = list((process / 'fd').iterdir())
        except OSError:
            continue
        for descriptor in descriptors:
            try:
                info = descriptor.stat()
                if stat.S_ISCHR(info.st_mode):
                    used.add(info.st_rdev)
            except OSError:
                continue
    return used


def container_devices():
    ids = subprocess.check_output(['docker', 'ps', '-q'], text=True).split()
    if not ids:
        return set()
    containers = json.loads(subprocess.check_output(['docker', 'inspect', *ids], text=True))
    return {os.path.realpath(device['PathOnHost']) for container in containers
            for device in (container['HostConfig'].get('Devices') or [])}


def available(devices):
    used = process_devices()
    mapped = container_devices()
    return [device for device in devices if is_available(device, used, mapped)]


def is_available(device, used, mapped):
    try:
        port = Path(device['port'])
        return port.stat().st_rdev not in used and os.path.realpath(port) not in mapped
    except OSError:
        return False


def configured(environ=os.environ):
    ports = shlex.split(environ.get('BRIDGE_TEST_PORTS', ''))
    macs = shlex.split(environ.get('BRIDGE_TEST_MACS', ''))
    if not ports and not macs:
        return None
    if len(ports) != 2 or len(macs) != 2:
        raise ValueError('Specify exactly two BRIDGE_TEST_PORTS and BRIDGE_TEST_MACS')
    macs = [bytes.fromhex(mac.replace(':', '')).hex(':') for mac in macs]
    validate_pair(ports, macs)
    for mac in macs:
        if len(bytes.fromhex(mac.replace(':', ''))) != 6:
            raise ValueError('Expected six-byte device MAC addresses')
    return [dict(port=port, mac=mac.lower()) for port, mac in zip(ports, macs)]


def validate_pair(ports, macs):
    if os.path.realpath(ports[0]) == os.path.realpath(ports[1]) or macs[0] == macs[1]:
        raise ValueError('Hardware tests require two distinct devices')

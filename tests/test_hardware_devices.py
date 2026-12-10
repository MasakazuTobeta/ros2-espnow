"""Hardware discovery uses descriptors and excludes occupied devices."""
import json

import pytest

import hardware_devices as devices


def descriptor_tree(tmp_path, vendor='303a', product='USB JTAG/serial debug unit'):
    usb = tmp_path / 'usb/device'
    interface = usb / 'interface'
    interface.mkdir(parents=True)
    for name, value in dict(idVendor=vendor, idProduct='1001', product=product,
                            serial='10:BD:A3:B0:7C:88').items():
        (usb / name).write_text(value)
    tty = tmp_path / 'sys/ttyACM3'
    tty.mkdir(parents=True)
    (tty / 'device').symlink_to(interface)
    dev = tmp_path / 'dev'
    dev.mkdir()
    (dev / tty.name).touch()
    return tty.parent, dev


def test_descriptor_discovery_and_missing_port(tmp_path):
    sysfs, dev = descriptor_tree(tmp_path)
    found = devices.discover(sysfs, dev)
    assert found == [dict(port=str(dev / 'ttyACM3'), mac='10:bd:a3:b0:7c:88',
                          description='USB JTAG/serial debug unit')]
    (dev / 'ttyACM3').unlink()
    assert devices.discover(sysfs, dev) == []


@pytest.mark.parametrize('vendor,product', [('1234', 'USB JTAG/serial debug unit'), ('303a', 'Other UART')])
def test_unrelated_usb_devices_are_ignored(tmp_path, vendor, product):
    sysfs, dev = descriptor_tree(tmp_path, vendor, product)
    assert devices.discover(sysfs, dev) == []


def test_busy_devices_are_excluded(tmp_path, monkeypatch):
    ports = [tmp_path / name for name in ('local', 'container', 'free')]
    for port in ports:
        port.touch()
    monkeypatch.setattr(devices, 'process_devices', lambda: set())
    monkeypatch.setattr(devices, 'container_devices', lambda: {str(ports[1])})
    items = [dict(port=str(port)) for port in ports]
    assert devices.available(items) == [items[0], items[2]]
    monkeypatch.setattr(devices, 'process_devices', lambda: {0})
    assert devices.available(items) == []


def test_container_mapping_and_null_devices(monkeypatch):
    results = iter(['a b', json.dumps([{'HostConfig': {'Devices': None}},
                                      {'HostConfig': {'Devices': [{'PathOnHost': '/dev/example'}]}}])])
    monkeypatch.setattr(devices.subprocess, 'check_output', lambda *args, **kwargs: next(results))
    assert devices.container_devices() == {'/dev/example'}


def test_explicit_devices_and_validation():
    assert devices.configured({}) is None
    with pytest.raises(ValueError):
        devices.configured({'BRIDGE_TEST_PORTS': '/dev/one'})
    result = devices.configured({'BRIDGE_TEST_PORTS': '/dev/one /dev/two',
                                 'BRIDGE_TEST_MACS': '020000000001 02:00:00:00:00:02'})
    assert result[0]['mac'] == '02:00:00:00:00:01'
    with pytest.raises(ValueError):
        devices.configured({'BRIDGE_TEST_PORTS': '/dev/one /dev/one',
                            'BRIDGE_TEST_MACS': '020000000001 020000000002'})


def test_no_devices_skips_before_docker(monkeypatch):
    import test_hardware
    monkeypatch.setattr(test_hardware, 'configured', lambda: None)
    monkeypatch.setattr(test_hardware, 'discover', lambda: [])
    with pytest.raises(pytest.skip.Exception, match='Fewer than two'):
        test_hardware.test_native_hardware()

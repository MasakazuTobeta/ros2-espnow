"""Reject effective IDF configurations that silently disable watchdog recovery."""
import importlib.util
from pathlib import Path

import pytest


def checker():
    path = Path(__file__).resolve().parents[1] / 'esp_now/test/check_watchdog_config.py'
    spec = importlib.util.spec_from_file_location('watchdog_config', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def configuration(cores):
    return ('CONFIG_ESP_TASK_WDT_EN=y\nCONFIG_ESP_TASK_WDT_INIT=y\n'
            'CONFIG_ESP_TASK_WDT_PANIC=y\nCONFIG_ESP_TASK_WDT_TIMEOUT_S=5\n'
            'CONFIG_ESP_SYSTEM_PANIC_PRINT_REBOOT=y\n'
            f'CONFIG_FREERTOS_NUMBER_OF_CORES={cores}\n' + ''.join(
                f'CONFIG_ESP_TASK_WDT_CHECK_IDLE_TASK_CPU{core}=y\n' for core in range(cores)))


@pytest.mark.parametrize('cores', [1, 2])
def test_all_active_freertos_cores_are_monitored(cores):
    assert checker().validate(configuration(cores)) == cores


@pytest.mark.parametrize('key', ['CONFIG_ESP_TASK_WDT_EN', 'CONFIG_ESP_TASK_WDT_INIT',
                                 'CONFIG_ESP_TASK_WDT_PANIC', 'CONFIG_ESP_SYSTEM_PANIC_PRINT_REBOOT',
                                 'CONFIG_ESP_TASK_WDT_CHECK_IDLE_TASK_CPU1'])
def test_disabled_recovery_or_unmonitored_second_core_is_rejected(key):
    with pytest.raises(ValueError):
        checker().validate(configuration(2).replace(key + '=y', key + '=n'))


def test_unmanaged_lp_program_is_rejected():
    with pytest.raises(ValueError, match='ULP/LP'):
        checker().validate(configuration(1) + 'CONFIG_ULP_COPROC_ENABLED=y\n')

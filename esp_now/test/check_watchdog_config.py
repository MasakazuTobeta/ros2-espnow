"""Validate effective IDF watchdog settings after the native profile is built."""
from pathlib import Path
import sys


def validate(text):
    config = dict(line.split('=', 1) for line in text.splitlines() if line.startswith('CONFIG_'))
    required = dict(CONFIG_ESP_TASK_WDT_EN='y', CONFIG_ESP_TASK_WDT_INIT='y',
                    CONFIG_ESP_TASK_WDT_PANIC='y', CONFIG_ESP_TASK_WDT_TIMEOUT_S='5',
                    CONFIG_ESP_SYSTEM_PANIC_PRINT_REBOOT='y')
    for key, expected in required.items():
        if config.get(key) != expected:
            raise ValueError(f'Unsafe native watchdog setting: {key}')
    cores = int(config['CONFIG_FREERTOS_NUMBER_OF_CORES'])
    if cores not in (1, 2):
        raise ValueError('Unexpected FreeRTOS core count')
    for core in range(cores):
        if config.get(f'CONFIG_ESP_TASK_WDT_CHECK_IDLE_TASK_CPU{core}') != 'y':
            raise ValueError(f'Idle task on core {core} is not monitored')
    if config.get('CONFIG_ULP_COPROC_ENABLED') == 'y':
        raise ValueError('The bridge does not manage ULP/LP application liveness')
    return cores


if __name__ == '__main__':
    count = validate(Path(sys.argv[1]).read_text())
    print(f'Watchdog reset enabled; {count} FreeRTOS idle cores monitored; ULP disabled')

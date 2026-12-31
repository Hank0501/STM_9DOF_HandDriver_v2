"""Cross-link the Keil C source list with Arm GCC and run a hardware-free replay."""
import argparse
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

from elftools.elf.elffile import ELFFile

ROOT = Path(__file__).resolve().parents[1]
MDK = ROOT / 'MDK-ARM'
sys.dont_write_bytecode = True
LIB = ROOT.parent / 'Lib/XM430_STM_Library'
sys.path.insert(0, str(LIB / 'tests'))
from run_arm import execute


def run():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cc', default='arm-none-eabi-gcc')
    cc = parser.parse_args().cc
    project = ET.parse(MDK / 'Hand_driver_v2.uvprojx')
    sources = [(MDK / f.text.replace('\\', '/')).resolve()
               for f in project.findall('.//FilePath') if f.text.endswith('.c')]
    options = ET.parse(MDK / 'Hand_driver_v2.uvoptx')
    option_sources = [(MDK / f.text.replace('\\', '/')).resolve()
                      for f in options.findall('.//PathWithFileName') if f.text.endswith('.c')]
    if sources != option_sources or len(set(sources)) != len(sources):
        raise RuntimeError('Keil C source lists differ or contain duplicates')
    missing = set(ROOT.glob('My_*/*.c')) - set(sources)
    if missing:
        raise RuntimeError(f'Missing Keil sources: {missing}')
    includes = project.find('.//Cads/VariousControls/IncludePath').text.split(';')
    flags = ['-std=c11', '-mcpu=cortex-m4', '-mthumb', '-mfloat-abi=hard',
             '-mfpu=fpv4-sp-d16', '-O2', '-fshort-enums', '-funsigned-char',
             '-Wall', '-Wextra', '-ffunction-sections', '-fdata-sections',
             '-DSTM32F407xx', '-DUSE_HAL_DRIVER', '-I.',
             *['-I' + str((MDK / p).resolve()) for p in includes]]
    libs = ['-nostartfiles', '-Wl,--gc-sections,-e,main', '-specs=nosys.specs', '-lm', '-lc', '-lgcc']
    with tempfile.TemporaryDirectory(prefix='hand-replay-') as temp:
        build = Path(temp)
        def compile_target(name, files, extra=()):
            target = build / (name + '.elf')
            result = subprocess.run([cc, *extra, *flags, *files, *libs, '-o', str(target)],
                                    cwd=ROOT, capture_output=True)
            log = result.stderr.decode(errors='replace')
            if result.returncode:
                sys.stderr.write(log)
                sys.exit(result.returncode)
            for line in log.splitlines():
                if 'warning:' in line and 'not implemented' not in line:
                    print(line)
            return target

        # Keep IRQs normally referenced by the Keil assembly vector table.
        handlers = ['USART6', 'TIM6_DAC', 'CAN1_RX0', 'TIM7', 'DMA2_Stream1', 'DMA2_Stream6', 'EXTI0']
        roots = [f'-Wl,-u,{h}_IRQHandler' for h in handlers] + ['-Wl,-u,SysTick_Handler']
        firmware = compile_target('firmware', [*sources, *roots])
        with firmware.open('rb') as image:
            symbols = ELFFile(image).get_section_by_name('.symtab')
            callbacks = ['HAL_CAN_RxFifo0MsgPendingCallback', 'HAL_TIM_PeriodElapsedCallback',
                         'HAL_GPIO_EXTI_Callback', 'HAL_UART_AbortReceiveCpltCallback',
                         'HAL_UART_TxCpltCallback', 'HAL_UART_ErrorCallback']
            for name in callbacks:
                found = symbols.get_symbol_by_name(name) or []
                if len(found) != 1 or found[0]['st_info']['bind'] != 'STB_GLOBAL':
                    raise RuntimeError(f'Expected one strong definition of {name}')
            # These objects must remain visible by unqualified name after linking.
            watch = [
                'hand_control', 'hand_model_08', 'app_can', 'finger_report', 'myServoList',
                'can_rx_queue', 'can_tx_queue', 'dxl', 'exc_btn_isPressed', 'servoBound',
                'thumb_sys', 'index_sys', 'middle_sys', 'goal_current_list',
                'time_pass', 'cur_ang_list', 'cur_vel_list', 'cur_current_list',
                'hcan1', 'htim2', 'htim6', 'htim7', 'htim13', 'huart6', 'hdma_usart6_rx',
                'hdma_usart6_tx', 'SystemCoreClock', 'AHBPrescTable', 'APBPrescTable',
            ]
            for name in watch:
                found = symbols.get_symbol_by_name(name) or []
                if (len(found) != 1 or found[0]['st_info']['bind'] != 'STB_GLOBAL'
                        or found[0]['st_info']['type'] != 'STT_OBJECT' or not found[0]['st_size']):
                    raise RuntimeError(f'Missing or ambiguous global Watch object: {name}')
        print('PASS firmware C link', len(sources), 'sources, six callbacks and', len(watch), 'Watch objects')

        # Linking checks the global name only. Type-check simple member paths
        # from both Keil Watch windows against the current control context.
        paths = [item.text.split(',')[0] for item in options.findall('.//Ww/ItemText')
                 if item.text and re.fullmatch(r'hand_control(?:\.\w+)+', item.text.split(',')[0])]
        declarations = ['#include "hand_control.h"', 'extern HandControlContext hand_control;']
        checks = [f'_Static_assert(sizeof({path}) > 0, "{path}");' for path in paths]
        subprocess.run([cc, *flags, '-fsyntax-only', '-x', 'c', '-'], cwd=ROOT,
                       input='\n'.join(declarations + checks), text=True, check=True)
        print('PASS', len(paths), 'hand_control Watch member paths')

        # The CAN command layer only needs the hand interface, not the model or HAL.
        subprocess.run([cc, '-std=c11', '-mcpu=cortex-m4', '-mthumb', '-Wall', '-Wextra',
                        '-Werror', '-fsyntax-only', '-IMy_App', '-IMy_Hand', '-IMy_CANBus',
                        'My_App/app_can.c', 'My_App/app_can_codec.c', 'My_App/app_report.c'],
                       cwd=ROOT, check=True)
        print('PASS CAN commands, codec and report scheduling without finger, DXL or HAL headers')

        # These modules must also compile without the board or DXL include paths.
        for folder in ('My_CANBus', 'My_Finger', 'My_TrajGen', 'My_ForceGen'):
            standalone = [p for p in sources if p.parent.name == folder]
            deps = ['-IMy_TrajGen', '-IMy_ForceGen'] if folder == 'My_Finger' else []
            subprocess.run([cc, '-std=c11', '-mcpu=cortex-m4', '-mthumb', '-Wall', '-Wextra',
                            '-Werror', '-r', '-nostdlib', *deps, *standalone,
                            '-o', build / (folder + '.o')], cwd=ROOT, check=True)
        print('PASS standalone CAN queue, finger and generators')
        modules = [p for p in sources if 'Drivers' not in p.parts and 'Core' not in p.parts
                   and p.name != 'app.c']
        fake = LIB / 'tests/hal'
        execute(compile_target('replay', [*modules, fake / 'fake.c', 'tests/test_replay.c'],
                               ['-I' + str(fake), '-Werror']))
        # Rename only the firmware entry point. Link the actual board services and
        # callbacks in main.c against test stubs without running CubeMX startup.
        for config in ([], ['-DAPP_BUTTON_ESTOP_ENABLE=0']):
            print('Board test:', ' '.join(config) or 'default')
            board = build / 'main_board.o'
            subprocess.run([cc, *flags, *config, '-Werror', '-Dmain=firmware_main', '-c',
                            'Core/Src/main.c', '-o', board], cwd=ROOT, check=True)
            execute(compile_target('can', ['My_CANBus/my_canbus.c', board, 'tests/test_can.c'],
                                   [*config, '-Werror']))


if __name__ == '__main__':
    run()

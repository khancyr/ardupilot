#!/usr/bin/env python3
# AP_FLAKE8_CLEAN

'''
Check that the ChibiOS source tables in Tools/ardupilotwaf/chibios_sources.py
match the ChibiOS makefiles they were taken from.

waf builds ChibiOS from those tables, not from the makefiles, so a ChibiOS
update that adds, removes or renames a file has to update the tables too.
For each makefile in the tables, and for every startup and platform makefile
an MCU in libraries/AP_HAL_ChibiOS/hwdef/scripts names, this runs make on
that makefile alone (see check_chibios_sources.mk) and compares the lists it
builds with the table entry, in order.

  Tools/scripts/check_chibios_sources.py             check, exit 1 on a difference
  Tools/scripts/check_chibios_sources.py --generate  print the tables from the makefiles

Needs make and the ChibiOS submodule; no compiler.
'''

import argparse
import glob
import importlib.util
import os
import subprocess
import sys

TOPDIR = os.path.realpath(os.path.join(os.path.dirname(__file__), '..', '..'))
CHIBIOS = 'modules/ChibiOS'
DUMP_MK = os.path.join('Tools', 'scripts', 'check_chibios_sources.mk')
MCU_DIR = os.path.join('libraries', 'AP_HAL_ChibiOS', 'hwdef', 'scripts')

# make variable -> key in a table entry
LISTS = {
    'ALLCSRC': 'csrc',
    'ALLCPPSRC': 'cppsrc',
    'ALLXASMSRC': 'asm',
    'ALLINC': 'inc',
}


def load_tables():
    path = os.path.join(TOPDIR, 'Tools', 'ardupilotwaf', 'chibios_sources.py')
    spec = importlib.util.spec_from_file_location('chibios_sources', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def mcu_makefiles():
    '''the startup and platform makefiles named by the MCU definitions'''
    makefiles = set()
    for path in sorted(glob.glob(os.path.join(TOPDIR, MCU_DIR, 'STM32*.py'))):
        spec = importlib.util.spec_from_file_location('mcu', path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        build = getattr(module, 'build', {})
        for key in ('CHIBIOS_STARTUP_MK', 'CHIBIOS_PLATFORM_MK'):
            if key in build:
                makefiles.add(build[key])
    return makefiles


def dump(makefile):
    '''return {table key: [paths relative to the ChibiOS tree]} for one makefile'''
    out = subprocess.run(
        ['make', '-s', '-f', DUMP_MK, 'CHIBIOS=' + CHIBIOS, 'MK=' + makefile, 'print'],
        cwd=TOPDIR, capture_output=True, text=True)
    if out.returncode != 0:
        raise RuntimeError('make failed for %s:\n%s' % (makefile, out.stderr))
    lists = {}
    for line in out.stdout.splitlines():
        name, _, value = line.partition('=')
        if name not in LISTS:
            raise RuntimeError('%s sets %s, which the tables do not cover' % (makefile, name))
        paths = [os.path.relpath(p, CHIBIOS) for p in value.split()]
        if paths:
            lists[LISTS[name]] = paths
    return lists


def generate(makefiles):
    print('MAKEFILES = {')
    for makefile in sorted(makefiles):
        print("    '%s': {" % makefile)
        for key, paths in dump(makefile).items():
            print("        '%s': (" % key)
            for path in paths:
                print("            '%s'," % path)
            print('        ),')
        print('    },')
    print('}')


def check(tables, makefiles):
    errors = []
    for makefile in sorted(makefiles):
        if makefile not in tables.MAKEFILES:
            errors.append('%s: no table entry' % makefile)
            continue
        want = dump(makefile)
        have = {k: list(v) for k, v in tables.MAKEFILES[makefile].items()}
        for key in sorted(set(want) | set(have)):
            w, h = want.get(key, []), have.get(key, [])
            if w == h:
                continue
            missing = [p for p in w if p not in h]
            extra = [p for p in h if p not in w]
            msg = '%s: %s differs' % (makefile, key)
            if missing:
                msg += '\n    missing from the table: ' + ' '.join(missing)
            if extra:
                msg += '\n    not in the makefile: ' + ' '.join(extra)
            if not missing and not extra:
                msg += ' (order)'
            errors.append(msg)
    for makefile in sorted(set(tables.MAKEFILES) - set(makefiles)):
        errors.append('%s: table entry for a makefile nothing uses' % makefile)
    return errors


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--generate', action='store_true',
                        help='print the MAKEFILES table from the ChibiOS makefiles')
    args = parser.parse_args()

    if not os.path.exists(os.path.join(TOPDIR, CHIBIOS, 'os')):
        sys.exit('ChibiOS submodule missing: git submodule update --init %s' % CHIBIOS)

    tables = load_tables()
    makefiles = set(tables.COMPONENT_MAKEFILES) | mcu_makefiles()
    if args.generate:
        generate(makefiles)
        return
    errors = check(tables, makefiles)
    for e in errors:
        print(e)
    if errors:
        print('\nUpdate Tools/ardupilotwaf/chibios_sources.py: '
              'Tools/scripts/check_chibios_sources.py --generate prints the tables')
        sys.exit(1)
    print('ChibiOS source tables match %u makefiles' % len(makefiles))


if __name__ == '__main__':
    main()

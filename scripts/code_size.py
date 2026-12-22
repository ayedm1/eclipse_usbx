#!/usr/bin/env python3
"""Compare USBX object-section sizes between two Linux profile builds."""
import json
import re
import subprocess
import sys
from pathlib import Path

SECTIONS = ('.text', '.rodata', '.data', '.bss')


def profiles(root):
    """Read the profile list from the regression CMake project."""
    text = (root / 'test/cmake/usbx/CMakeLists.txt').read_text(encoding='utf-8')
    block = text.split('set(BUILD_CONFIGURATIONS', 1)[1].split(')', 1)[0]
    return re.findall(r'[a-z_]*build[a-z_]*', block)


def section_sizes(root, profile):
    """Return sections keyed by source path for USBX common object files."""
    object_root = (root / 'test/cmake/usbx/build' / profile / 'usbx' /
                   'CMakeFiles/usbx.dir')
    objects = sorted((object_root / 'common').rglob('*.o'))
    if not objects:
        raise ValueError(f'No USBX common objects found for {profile} in {object_root}')
    output = subprocess.run(
        ['size', '-A', *(str(path) for path in objects)],
        check=True, capture_output=True, text=True,
    ).stdout
    return parse_size_output(output, object_root)


def parse_size_output(output, object_root):
    """Parse GNU size's per-file section table for USBX common objects."""
    sizes = {}
    current = None
    for line in output.splitlines():
        stripped = line.strip()
        if stripped.endswith(':'):
            name = stripped[:-1].strip()
            try:
                current = Path(name).resolve().relative_to(object_root.resolve())
            except ValueError:
                current = None
            if current is not None:
                source = current.as_posix()
                if not source.startswith('common/') or not source.endswith('.c.o'):
                    current = None
                else:
                    current = Path(source[:-2])
                    sizes[current.as_posix()] = {section: 0 for section in SECTIONS}
            continue
        fields = stripped.split()
        if current is None or len(fields) < 2:
            continue
        section = fields[0]
        if section in SECTIONS or any(section.startswith(item + '.') for item in SECTIONS):
            try:
                count = int(fields[1], 10)
            except ValueError as error:
                raise ValueError(f'Invalid size output for {current}: {line}') from error
            key = next(item for item in SECTIONS if section.startswith(item))
            sizes[current.as_posix()][key] += count
    if not sizes:
        raise ValueError(f'Could not parse USBX object sizes in {object_root}')
    return sizes


def footprint(files):
    """Calculate unlinked object Flash and RAM approximations."""
    flash = sum(section['.text'] + section['.rodata'] + section['.data']
                for section in files.values())
    ram = sum(section['.data'] + section['.bss'] for section in files.values())
    return {'flash': flash, 'ram': ram}


def compare(baseline, head):
    """Compare common profiles and retain per-source section deltas."""
    baseline_profiles = profiles(baseline)
    head_profiles = profiles(head)
    common_profiles = [profile for profile in head_profiles
                       if profile in baseline_profiles]
    if not common_profiles:
        raise ValueError('The baseline and PR have no matching build profiles')
    result = {
        'baseline_profiles': baseline_profiles,
        'head_profiles': head_profiles,
        'profiles': {},
        'files': {},
    }
    per_file_deltas = {}
    for profile in common_profiles:
        before = section_sizes(baseline, profile)
        after = section_sizes(head, profile)
        before_total = footprint(before)
        after_total = footprint(after)
        result['profiles'][profile] = {
            'flash': after_total['flash'] - before_total['flash'],
            'ram': after_total['ram'] - before_total['ram'],
        }
        for source in set(before) | set(after):
            left = before.get(source, {section: 0 for section in SECTIONS})
            right = after.get(source, {section: 0 for section in SECTIONS})
            old_size = footprint({'object': left})
            new_size = footprint({'object': right})
            delta = {
                'flash': new_size['flash'] - old_size['flash'],
                'ram': new_size['ram'] - old_size['ram'],
            }
            if delta['flash'] or delta['ram']:
                per_file_deltas.setdefault(source, {})[profile] = delta
    result['files'] = per_file_deltas
    return result


def main():
    if len(sys.argv) != 4:
        raise SystemExit('Usage: code_size.py BASELINE_ROOT HEAD_ROOT OUTPUT_JSON')
    baseline, head = Path(sys.argv[1]).resolve(), Path(sys.argv[2]).resolve()
    result = compare(baseline, head)
    result['baseline_commit'] = subprocess.run(
        ['git', '-C', str(baseline), 'rev-parse', 'HEAD'],
        check=True, capture_output=True, text=True,
    ).stdout.strip()
    result['head_commit'] = subprocess.run(
        ['git', '-C', str(head), 'rev-parse', 'HEAD'],
        check=True, capture_output=True, text=True,
    ).stdout.strip()
    Path(sys.argv[3]).write_text(json.dumps(result, sort_keys=True), encoding='utf-8')


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Validate a code-size artifact and render a bounded PR comment."""
import json
import re
import sys
from pathlib import Path

PROFILE = re.compile(r'[a-z_]*build[a-z_]*\Z')
SOURCE = re.compile(r'common/[A-Za-z0-9_./-]+\.c\Z')
MAX_FILES = 40
MAX_PROFILES = 100
MAX_REPORT_BYTES = 2 * 1024 * 1024


def integer(value):
    return isinstance(value, int) and not isinstance(value, bool)


def render(report):
    profiles = report.get('profiles')
    files = report.get('files')
    if not isinstance(profiles, dict) or not isinstance(files, dict):
        raise ValueError('Missing profile or file results')
    if len(profiles) > MAX_PROFILES or len(files) > 5000:
        raise ValueError('Report exceeds the supported result limits')
    baseline = report.get('baseline_commit')
    head = report.get('head_commit')
    if not all(isinstance(commit, str) and re.fullmatch(r'[0-9a-f]{40}', commit)
               for commit in (baseline, head)):
        raise ValueError('Invalid commit identifiers')

    lines = [
        '<!-- usbx-code-size -->',
        '## Code size (approximate Linux object sizes)',
        '',
        f'Baseline: [`{baseline[:7]}`]({commit_url(baseline)})  ',
        f'PR: [`{head[:7]}`]({commit_url(head)})',
        '',
        'Compared GCC Linux USBX objects from matching regression profiles. '
        'Flash ≈ `.text + .rodata + .data`; RAM ≈ `.data + .bss`. '
        'These are unlinked host-object estimates, not target firmware measurements.',
        '',
        '| Profile | Flash Δ (bytes) | RAM Δ (bytes) |',
        '| --- | ---: | ---: |',
    ]
    for name in sorted(profiles):
        delta = profiles[name]
        if not PROFILE.fullmatch(name) or not valid_delta(delta):
            raise ValueError('Invalid profile result')
        lines.append(f'| `{name}` | {signed(delta["flash"])} | {signed(delta["ram"])} |')
    if not profiles:
        lines.append('| No matching profiles | — | — |')

    file_rows = []
    for source, by_profile in files.items():
        if not SOURCE.fullmatch(source) or not isinstance(by_profile, dict):
            raise ValueError('Invalid source result')
        values = []
        for profile, delta in by_profile.items():
            if profile not in profiles or not valid_delta(delta):
                raise ValueError('Invalid per-profile source result')
            values.append((profile, delta))
        if not values:
            continue
        flash = [(delta['flash'], profile) for profile, delta in values]
        ram = [(delta['ram'], profile) for profile, delta in values]
        file_rows.append((
            source,
            min(flash, key=lambda item: item[0]),
            max(flash, key=lambda item: item[0]),
            min(ram, key=lambda item: item[0]),
            max(ram, key=lambda item: item[0]),
        ))
    file_rows.sort(key=lambda row: row[0])
    if file_rows:
        lines.extend([
            '',
            'Per-file change range across profiles where that file was built:',
            '',
            '| Source | Flash Δ min | Flash Δ max | RAM Δ min | RAM Δ max |',
            '| --- | ---: | ---: | ---: | ---: |',
        ])
        for source, flash_min, flash_max, ram_min, ram_max in file_rows[:MAX_FILES]:
            lines.append(
                f'| `{source}` | {signed(flash_min[0])} (`{flash_min[1]}`) '
                f'| {signed(flash_max[0])} (`{flash_max[1]}`) '
                f'| {signed(ram_min[0])} (`{ram_min[1]}`) '
                f'| {signed(ram_max[0])} (`{ram_max[1]}`) |'
            )
        if len(file_rows) > MAX_FILES:
            lines.extend(['', f'First {MAX_FILES} of {len(file_rows)} changed files shown.'])
    lines.extend(['', '¹ Host object sizes exclude linking, target-specific options and garbage collection.'])
    return '\n'.join(lines) + '\n'


def commit_url(commit):
    return f'https://github.com/{repository}/commit/{commit}'


def valid_delta(delta):
    return (isinstance(delta, dict) and
            all(integer(delta.get(key)) for key in ('flash', 'ram')))


def signed(value):
    return f'{value:+,}'


if __name__ == '__main__':
    if len(sys.argv) != 3:
        raise SystemExit('Usage: post_code_size.py REPORT_JSON OUTPUT_MARKDOWN')
    repository = __import__('os').environ.get('GITHUB_REPOSITORY', '')
    if not re.fullmatch(r'[A-Za-z0-9_.-]+/[A-Za-z0-9_.-]+', repository):
        raise SystemExit('Invalid GITHUB_REPOSITORY')
    try:
        if Path(sys.argv[1]).stat().st_size > MAX_REPORT_BYTES:
            raise ValueError('Report exceeds the supported size limit')
        data = json.loads(Path(sys.argv[1]).read_text(encoding='utf-8'))
        markdown = render(data)
    except (OSError, json.JSONDecodeError, ValueError) as error:
        raise SystemExit(f'Invalid code-size report: {error}') from error
    Path(sys.argv[2]).write_text(markdown, encoding='utf-8')

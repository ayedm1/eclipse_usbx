#!/usr/bin/env python3
"""Focused tests for code-size parsing and PR-comment validation."""
import importlib.util
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, ROOT / path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


code_size = load('code_size', 'code_size.py')
post_code_size = load('post_code_size', 'post_code_size.py')


class CodeSizeTests(unittest.TestCase):
    def test_size_output_maps_split_sections_to_source(self):
        with tempfile.TemporaryDirectory() as directory:
            object_root = Path(directory)
            path = object_root / 'common/core/src/example.c.o'
            output = (
                f'{path}  :\n'
                'section           size   addr\n'
                '.text                10      0\n'
                '.rodata               3      0\n'
                '.rodata.str1.1        2      0\n'
                '.data                 4      0\n'
                '.bss                  5      0\n'
                '\n'
            )
            result = code_size.parse_size_output(output, object_root)
            self.assertEqual(result, {
                'common/core/src/example.c': {
                    '.text': 10, '.rodata': 5, '.data': 4, '.bss': 5,
                },
            })

    def test_footprint_separates_flash_and_ram(self):
        objects = {
            'common/core/src/file.c.o': {
                '.text': 10, '.rodata': 3, '.data': 2, '.bss': 5,
            },
        }
        self.assertEqual(code_size.footprint(objects), {'flash': 15, 'ram': 7})

    def test_comment_rejects_untrusted_markdown_paths(self):
        report = {
            'baseline_commit': 'a' * 40,
            'head_commit': 'b' * 40,
            'profiles': {'default_build_coverage': {'flash': 8, 'ram': -2}},
            'files': {'common/core/src/ok.c': {
                'default_build_coverage': {'flash': 8, 'ram': -2},
            }},
        }
        post_code_size.repository = 'eclipse-threadx/usbx'
        output = post_code_size.render(report)
        self.assertIn('+8', output)
        self.assertIn('-2', output)
        report['files'] = {'common/core/src/`@all`|.c': {
            'default_build_coverage': {'flash': 0, 'ram': 0},
        }}
        with self.assertRaises(ValueError):
            post_code_size.render(report)

    def test_comment_rejects_invalid_deltas(self):
        report = {
            'baseline_commit': 'a' * 40,
            'head_commit': 'b' * 40,
            'profiles': {'default_build_coverage': {'flash': True, 'ram': 0}},
            'files': {},
        }
        post_code_size.repository = 'eclipse-threadx/usbx'
        with self.assertRaises(ValueError):
            post_code_size.render(report)


if __name__ == '__main__':
    unittest.main()

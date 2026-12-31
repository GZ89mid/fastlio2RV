#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Reject platform-specific dependencies in a portable build."""
from pathlib import Path
import argparse
import json
import os
import re
import shlex
import subprocess


def output(*cmd):
    return subprocess.check_output(cmd, env=dict(os.environ, LC_ALL='C'), text=True)


def require(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def audit(build, node):
    linked = output('ldd', node)
    require('not found' not in linked, 'unresolved library')
    require(not re.search(r'lib(?:spert|k3_pool|spinekernel|k3_vgicp|gtsam)', linked, re.I),
            'unexpected accelerator or backend dependency')
    entries = json.loads((build / 'compile_commands.json').read_text())
    require(entries, 'empty compile database')
    for unit in entries:
        args = shlex.split(unit['command'])
        require(not any(arg.startswith(('-DFASTLIO_K3_FRONT', '-DFASTLIO_SPINE_FILTER'))
                        for arg in args), 'unexpected accelerator flag')
    print(f"CPU build verified: {len(entries)} translation units, no accelerator runtime")


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('build', type=Path)
    p.add_argument('node', type=Path)
    a = p.parse_args()
    audit(a.build.resolve(), a.node.resolve())

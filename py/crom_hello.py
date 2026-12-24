#!/usr/bin/env python3
# Copyright 2026 Intelligent Robotics Lab
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""An extension of crom (D-107): ``crom hello``.

A program called ``crom-<name>``, on the PATH or installed by a package (this one, by
crom_examples), adds ``crom <name>``. crom gives it the domain it works in (CROM_DOMAIN,
CROM_DOMAIN_DIR) and itself (CROM_CLI), and every command that looks at the system says
what it says as JSON too: this one reads ``crom ps --json`` and greets each component.
"""

import json
import os
import subprocess
import sys


def main():
    if '--help' in sys.argv[1:]:
        print('Says hello to every component of the domain (an example of an extension)')
        return 0
    crom = os.environ.get('CROM_CLI', 'crom')
    done = subprocess.run([crom, 'ps', '--json'], capture_output=True, text=True, timeout=30)
    if done.returncode != 0:
        print(f'crom hello: crom ps said: {done.stderr.strip()}', file=sys.stderr)
        return 1
    ps = json.loads(done.stdout)
    # One line per component: its activities (/component:name) are its own lines in crom ps.
    nodes = [n for n in ps['nodes'] if n['alive'] and ':' not in n['node']]
    domain = os.environ.get('CROM_DOMAIN', '?')
    if not nodes:
        print(f'Nobody to say hello to in domain {domain}')
        return 0
    for node in nodes:
        cycle = node['cycle']
        doing = f"running at {1 / cycle['period']:g} Hz" if cycle and cycle['period'] else 'without cycles'
        print(f"Hello, {node['node']} ({node['where']}, {doing})")
    print(f'{len(nodes)} components in domain {domain}')
    return 0


if __name__ == '__main__':
    sys.exit(main())

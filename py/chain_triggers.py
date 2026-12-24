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

"""A stage that runs at once when another one has new data: ``ros2 run crom_examples chain_triggers_py``.

A sensor looked at a hundred times per second has new data in one cycle of every three.
An estimator that would run ten times per second by itself also runs in the very cycle
the sensor says it has news, and never more than twenty times per second::

    100 Hz (a chain):      sensor (raises "news"), then estimator (10 Hz, on "news", at most 20 Hz)

News that come too soon wait for the first cycle the estimator may run in; a cycle run for
the news puts the next one by the clock a whole period away.

    chain_triggers_py          until Ctrl-C
    chain_triggers_py 100      stop after 100 cycles of the chain

``crom trace stats`` shows ``/estimator:triggered`` and ``/estimator:deferred``: the cycles run
for the news, and the news that had to wait.
"""

import sys

import crom


def main():
    numbers = [int(a) for a in sys.argv[1:] if a.isdigit() and int(a) > 0]
    sensor = crom.Component('sensor')
    estimator = crom.Component('estimator')
    # The cycle of the chain (the sensor runs in all of them), that of the latest data,
    # how many there were, and how many estimates.
    counts = {'now': 0, 'latest': 0, 'news': 0, 'estimates': 0}

    chain = crom.Chain('estimate', hz=100.0, max_cycles=numbers[0] if numbers else None)
    news = chain.trigger('news')

    def read(cycle):
        counts['now'] = cycle.number
        if cycle.number % 3 == 0:
            counts['latest'] = cycle.number
            counts['news'] += 1
            news.raise_()

    def estimate(_cycle):
        counts['estimates'] += 1
        print(
            f'Cycle {counts["now"]}: the estimator works on the data of cycle {counts["latest"]}',
            flush=True)

    chain.add(sensor, read, raises=[news])
    chain.add(estimator, estimate, hz=10.0, on=[news], at_most=20.0)
    whole, _stages = chain.run_alone()
    print(
        f'Stopped: {whole.steps} cycles, {counts["estimates"]} estimates on {counts["news"]} news',
        flush=True)


if __name__ == '__main__':
    crom.init()
    main()

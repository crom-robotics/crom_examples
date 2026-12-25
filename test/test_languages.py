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

"""The same talker and listener in Rust, C++, Python and Ada: every pair talks, and each of
them talks with the ROS 2 demo nodes through cromd."""

import fcntl
import json
import os
import pathlib
import re
import shutil
import signal
import socket
import struct
import subprocess
import time

import pytest

SUFFIXES = {'rust': '', 'cpp': '_cpp', 'python': '_py', 'ada': '_ada'}
# The languages the build says it has; they must all be there. Ada is optional in a build.
LANGUAGES = {
    name: SUFFIXES[name]
    for name in os.environ.get('CROM_TEST_LANGUAGES', 'rust:cpp:python').split(':')}
TIMEOUT = 30.0
# TypeScript, where it was built (it needs Node): not in LANGUAGES, it has fewer examples.
TYPESCRIPT = {'typescript': '_ts'} if os.environ.get('CROM_TEST_TYPESCRIPT', '1') == '1' else {}
# The languages with services, actions and parameters: Rust, C++, Python and TypeScript.
WITH_TYPESCRIPT = {**{name: suffix for name, suffix in LANGUAGES.items() if name != 'ada'}, **TYPESCRIPT}
# What Ada has of the services, actions, parameters and transforms (D-126), as it gets them.
ADA_HAS = {'services', 'parameters', 'actions', 'tf'}


def speaking(feature):
    """The languages (and the suffix of their programs) that have `feature`."""
    return {name: suffix for name, suffix in {**LANGUAGES, **TYPESCRIPT}.items()
            if name != 'ada' or feature in ADA_HAS}


SERVICE_SUFFIXES = speaking('services')
SERVICE_LANGUAGES = list(SERVICE_SUFFIXES)
ACTION_SUFFIXES = speaking('actions')
ACTION_LANGUAGES = list(ACTION_SUFFIXES)


def executable(package, name):
    # Where the build says the programs are; otherwise, in the packages of the environment.
    candidates = [
        pathlib.Path(d) / name
        for d in os.environ.get('CROM_TEST_PROGRAM_DIRS', '').split(os.pathsep)
        if d and pathlib.Path(d).name == package]
    for variable in ('AMENT_PREFIX_PATH', 'CONDA_PREFIX'):
        for prefix in os.environ.get(variable, '').split(os.pathsep):
            if prefix:
                candidates.append(pathlib.Path(prefix) / 'lib' / package / name)
    for path in candidates:
        if path.is_file():
            return str(path)
    return None


def required(package, name):
    path = executable(package, name)
    assert path is not None, (
        f'{package}/{name} not found (CROM_TEST_PROGRAM_DIRS='
        f'{os.environ.get("CROM_TEST_PROGRAM_DIRS")}, '
        f'AMENT_PREFIX_PATH={os.environ.get("AMENT_PREFIX_PATH")})')
    return path


class Processes:
    """Programs started by a test, each in its own process group and killed at the end."""

    def __init__(self, tmp_path):
        self.tmp_path = tmp_path
        self.running = []
        self.by_tag = {}

    def start(self, tag, command, env):
        log = open(self.tmp_path / f'{tag}.log', 'w')
        process = subprocess.Popen(
            command, env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        self.running.append((process, log))
        self.by_tag[tag] = process
        return self.tmp_path / f'{tag}.log'

    def kill(self, tag):
        """Kill one program, as a crash would."""
        process = self.by_tag[tag]
        try:
            os.killpg(process.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        process.wait()

    def interrupt(self, tag, timeout=10.0):
        """Send SIGINT to one program, as Ctrl-C does, and return its exit status."""
        process = self.by_tag[tag]
        process.send_signal(signal.SIGINT)
        return process.wait(timeout=timeout)

    def stop(self):
        for process, log in self.running:
            try:
                # Its own group, and nothing else: the pid we started.
                os.killpg(process.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            process.wait()
            log.close()
        self.running = []


@pytest.fixture
def processes(tmp_path):
    p = Processes(tmp_path)
    yield p
    p.stop()


def heard(log):
    return [line for line in log.read_text(errors='replace').splitlines() if 'I heard' in line]


def wait_until(condition, what, logs=()):
    deadline = time.monotonic() + TIMEOUT
    while time.monotonic() < deadline:
        if condition():
            return
        time.sleep(0.05)
    details = '\n'.join(f'--- {log.name}\n{log.read_text(errors="replace")[-600:]}' for log in logs)
    raise AssertionError(f'timed out waiting for {what}\n{details}')


def domain_env(shm_dir, domain_id):
    env = dict(os.environ)
    # The daemon is started by the tests that want one, never as a side effect.
    env.update(
        ROS_DOMAIN_ID=str(domain_id), CROM_SHM_DIR=str(shm_dir), PYTHONUNBUFFERED='1',
        CROM_AUTOSTART='0',
        # The security of the user (crom security enable) is not that of the tests: off,
        # unless a test sets its own.
        CROM_SECURITY_DIR=str(pathlib.Path(shm_dir) / 'no-security'))
    for name in ('ZENOH_SESSION_CONFIG_URI', 'ZENOH_ROUTER_CONFIG_URI'):
        env.pop(name, None)
    return env


def daemon_running(shm_dir):
    # The daemon of a domain keeps this file locked for as long as it lives. Asked
    # without taking the lock (F_OFD_GETLK), so that the daemon is never disturbed.
    try:
        with open(pathlib.Path(shm_dir) / '.cromd.lock', 'r+') as lock:
            probe = struct.pack('hhqqi', fcntl.F_WRLCK, os.SEEK_SET, 0, 0, 0)
            answer = fcntl.fcntl(lock, fcntl.F_OFD_GETLK, probe)
            return struct.unpack('hhqqi', answer)[0] != fcntl.F_UNLCK
    except FileNotFoundError:
        return False


def test_every_pair_of_languages_talks_through_shared_memory(processes):
    # Every pair at once, each in its own shared memory directory. No daemon, no network.
    pairs = {}
    dirs = []
    for (talker, t_suffix), (listener, l_suffix) in (
            (t, l) for t in LANGUAGES.items() for l in LANGUAGES.items()):
        shm = pathlib.Path(f'/dev/shm/crom-pairs-{os.getpid()}-{talker}-{listener}')
        shutil.rmtree(shm, ignore_errors=True)
        dirs.append(shm)
        env = domain_env(shm, 20)
        log = processes.start(
            f'listener-{talker}-{listener}', [required('crom_examples', 'listener' + l_suffix)], env)
        processes.start(
            f'talker-{talker}-{listener}', [required('crom_examples', 'talker' + t_suffix)], env)
        pairs[(talker, listener)] = log
    try:
        for (talker, listener), log in pairs.items():
            wait_until(
                lambda log=log: len(heard(log)) >= 3,
                f'the {listener} listener to hear the {talker} talker', [log])
            numbers = [int(line.split('Hello World: ')[1].rstrip(']')) for line in heard(log)]
            assert numbers == list(range(numbers[0], numbers[0] + len(numbers))), (
                f'{talker} -> {listener}: lost or reordered: {numbers}')
    finally:
        processes.stop()
        for shm in dirs:
            shutil.rmtree(shm, ignore_errors=True)


@pytest.mark.skipif(not TYPESCRIPT, reason='CROM for TypeScript was not built (no Node)')
def test_typescript_talks_with_every_language_through_shared_memory(processes):
    # D-120: TypeScript is not yet in every example; its talker and listener with each language.
    others = dict(LANGUAGES)
    pairs, dirs = {}, []
    for talker, listener in [(t, 'typescript') for t in others] + [('typescript', other) for other in others] + [
            ('typescript', 'typescript')]:
        suffix = lambda language: '_ts' if language == 'typescript' else others[language]  # noqa: E731
        shm = pathlib.Path(f'/dev/shm/crom-ts-pairs-{os.getpid()}-{talker}-{listener}')
        shutil.rmtree(shm, ignore_errors=True)
        dirs.append(shm)
        env = domain_env(shm, 21)
        log = processes.start(
            f'ts-listener-{talker}-{listener}', [required('crom_examples', 'listener' + suffix(listener))], env)
        processes.start(
            f'ts-talker-{talker}-{listener}', [required('crom_examples', 'talker' + suffix(talker))], env)
        pairs[(talker, listener)] = log
    try:
        for (talker, listener), log in pairs.items():
            wait_until(
                lambda log=log: len(heard(log)) >= 3,
                f'the {listener} listener to hear the {talker} talker', [log])
            numbers = [int(line.split('Hello World: ')[1].rstrip(']')) for line in heard(log)]
            assert numbers == list(range(numbers[0], numbers[0] + len(numbers))), (
                f'{talker} -> {listener}: lost or reordered: {numbers}')
    finally:
        processes.stop()
        for shm in dirs:
            shutil.rmtree(shm, ignore_errors=True)


def test_a_guarded_listener_in_every_language_takes_only_what_carries_its_check(processes):
    # Integrity (D-110): the plain talker carries no check, and is refused; the checked one is heard.
    for language, suffix in {**LANGUAGES, **TYPESCRIPT}.items():
        shm = pathlib.Path(f'/dev/shm/crom-checked-{os.getpid()}-{language}')
        shutil.rmtree(shm, ignore_errors=True)
        env = domain_env(shm, 21)
        try:
            guard = processes.start(
                f'guarded_listener_{language}', [required('crom_examples', 'guarded_listener' + suffix)], env)
            plain = processes.start(f'talker_for_{language}', [required('crom_examples', 'talker')], env)
            refusal = 'refused 1 message(s) of /chatter: it carries no check'
            wait_until(
                lambda: refusal in guard.read_text(errors='replace'),
                f'the {language} guarded listener to refuse what carries no check', [guard, plain])
            assert heard(guard) == [], f'the {language} guarded listener heard an unsigned talker'
            checked = processes.start(
                f'checked_talker_{language}', [required('crom_examples', 'checked_talker' + suffix)], env)
            wait_until(
                lambda: len(heard(guard)) >= 3, f'the {language} guarded listener to hear the checked talker',
                [guard, checked])
            assert all('Checked hello: ' in line for line in heard(guard)), heard(guard)
            info = subprocess.run(
                [required('bin', 'crom'), 'topic', 'info', '/chatter'], env=env, capture_output=True,
                text=True, timeout=TIMEOUT)
            assert ', checked, refused ' in info.stdout and '/guarded_listener' in info.stdout, info.stdout
        finally:
            processes.stop()
            shutil.rmtree(shm, ignore_errors=True)


def test_a_dead_mans_handle_in_every_language_stops_the_driver_when_the_operator_lets_go(processes):
    # Aud-8: the teleop's orders are good for 300 ms; the driver declares nothing, and still
    # stops once the last one is older. Each language drives the other's teleop too.
    for language, suffix in {**LANGUAGES, **TYPESCRIPT}.items():
        shm = pathlib.Path(f'/dev/shm/crom-deadman-{os.getpid()}-{language}')
        shutil.rmtree(shm, ignore_errors=True)
        env = domain_env(shm, 22)
        try:
            driver = processes.start(
                f'deadman_driver_{language}', [required('crom_examples', 'deadman' + suffix), 'driver'], env)
            wait_until(
                lambda: len(lines_with(driver, 'no valid order, stopped')) >= 2,
                f'the {language} driver to wait stopped', [driver])
            teleop = processes.start(
                f'deadman_teleop_{language}',
                [required('crom_examples', 'deadman' + suffix), 'teleop', '15'], env)
            wait_until(
                lambda: len(lines_with(driver, 'Driver: forward 0.5')) >= 3,
                f'the {language} driver to follow the orders', [driver, teleop])
            wait_until(
                lambda: 'the operator let go after 15 orders' in teleop.read_text(errors='replace'),
                f'the {language} operator to let go', [teleop])
            after = len(driver.read_text(errors='replace').splitlines())
            # Within the 300 ms and a cycle of the driver, it stops: the teleop is still there.
            wait_until(
                lambda: any('no valid order, stopped' in line
                            for line in driver.read_text(errors='replace').splitlines()[after:]),
                f'the {language} driver to stop once the last order is past its 300 ms', [driver, teleop])
            lines = driver.read_text(errors='replace').splitlines()
            last_order = max(i for i, line in enumerate(lines) if 'forward 0.5' in line)
            assert all('stopped' in line for line in lines[last_order + 1:]), lines[last_order:]
        finally:
            processes.stop()
            shutil.rmtree(shm, ignore_errors=True)


def test_a_topic_grows_when_a_message_does_not_fit_and_a_fixed_one_refuses_it(processes):
    # memory: the same notes on an elastic topic and on a fixed one of 2 KiB, in every
    # language; crom topic info says how often the elastic one was made again.
    for language, suffix in {**LANGUAGES, **TYPESCRIPT}.items():
        path = executable('crom_examples', 'memory' + suffix)
        if path is None:
            assert language == 'ada', f'memory{suffix} not found'
            continue
        shm = pathlib.Path(f'/dev/shm/crom-memory-{os.getpid()}-{language}')
        shutil.rmtree(shm, ignore_errors=True)
        env = domain_env(shm, 23)
        try:
            log = processes.start(f'memory_{language}', [path], env)
            wait_until(lambda: len(lines_with(log, 'A note of')) >= 4, f'four notes in {language}', [log])
            rooms = [int(line.split('room for ')[1].split()[0]) for line in lines_with(log, 'A note of')][:4]
            # 1509, 3009, 4509 and 6009 characters: 4 KiB to start, then 8 KiB.
            assert rooms == [4096, 4096, 8192, 8192], (language, rooms)
            fixed = [line.strip() for line in log.read_text(errors='replace').splitlines() if '/notes_fixed' in line]
            assert fixed[0] == '/notes_fixed took it too', (language, fixed)
            assert all('refused it: it never grows past 2048 bytes' in line for line in fixed[1:4]), (language, fixed)
            info = subprocess.run(
                [required('bin', 'crom'), 'topic', 'info', '/notes'], env=env, capture_output=True,
                text=True, timeout=30)
            assert 'grows, made again once' in info.stdout, (language, info.stdout, info.stderr)
            fixed_info = subprocess.run(
                [required('bin', 'crom'), 'topic', 'info', '/notes_fixed'], env=env, capture_output=True,
                text=True, timeout=30)
            assert 'capacity 2048 B, fixed' in fixed_info.stdout, (language, fixed_info.stdout)
        finally:
            processes.stop()
            shutil.rmtree(shm, ignore_errors=True)


def lines_with(log, text):
    return [line for line in log.read_text(errors='replace').splitlines() if text in line]


def test_a_relay_in_every_language_runs_only_on_fresh_data_and_stops_in_order(processes):
    # The relay hands its loop to CROM: two cycles per second on /chatter, with data at
    # most 2.5 s old. One relay per language, each with its own talker and directory.
    # Each step pretends to work for 30 ms, in a stretch with a name of its own.
    logs, dirs, envs = {}, [], {}
    for language, suffix in {**LANGUAGES, **TYPESCRIPT}.items():
        shm = pathlib.Path(f'/dev/shm/crom-relay-{os.getpid()}-{language}')
        shutil.rmtree(shm, ignore_errors=True)
        dirs.append(shm)
        envs[language] = domain_env(shm, 22)
        logs[language] = processes.start(
            f'relay-{language}', [required('crom_examples', 'relay' + suffix), '30'], envs[language])
        processes.start(f'talker-{language}', [required('crom_examples', 'talker')], envs[language])
    try:
        # With a talker, the step runs: new data in some cycles, the same again in others.
        for language, log in logs.items():
            wait_until(
                lambda log=log: len(lines_with(log, '(new)')) >= 2 and lines_with(log, '(again)'),
                f'the {language} relay to run on the data of the talker', [log])
        # What every relay executes is traced without asking, and can be looked at.
        for language in logs:
            # The step of the relay is its activity "relay"; in TypeScript, without activities
            # yet, its main cycles.
            step = '/relay' if language == 'typescript' else '/relay:relay'

            def stats(language=language):
                done = subprocess.run(
                    [required('bin', 'crom'), 'trace', 'stats'], env=envs[language],
                    capture_output=True, text=True, timeout=TIMEOUT)
                assert done.returncode == 0, f'{language}: {done.stdout}{done.stderr}'
                return done, {line.split()[0]: line.split() for line in done.stdout.splitlines()[1:]}
            # A step is in the trace once it has ended.
            wait_until(
                lambda: int(stats()[1].get(step, [0, 0])[1]) >= 3,
                f'three steps of the {language} relay in its trace', [logs[language]])
            done, rows = stats()
            # Two steps per second.
            assert 1.8 <= float(rows[step][2]) <= 2.2, f'{language}:\n{done.stdout}'
            # And the stretch the step marked: once per step, about 30 ms each.
            work = rows.get(step + ':work')
            assert work and int(work[1]) >= 3, f'{language}:\n{done.stdout}'
            assert work[4] == 'ms' and 29.0 <= float(work[3]) <= 60.0, f'{language}:\n{done.stdout}'
        # The talker dies. Once its last message is too old, the step stops running.
        for language in logs:
            processes.kill(f'talker-{language}')
        time.sleep(4.0)
        quiet = {language: len(lines_with(log, 'heard')) for language, log in logs.items()}
        time.sleep(1.5)
        for language, log in logs.items():
            assert len(lines_with(log, 'heard')) == quiet[language], (
                f'the {language} relay ran its step on stale data:\n{log.read_text()[-600:]}')
        # A talker is back: the step runs again, and knows how many cycles were held.
        # (A relay that started before its talker already said so once.)
        before = {language: len(lines_with(log, 'fresh data after')) for language, log in logs.items()}
        for language in logs:
            processes.start(
                f'talker-again-{language}', [required('crom_examples', 'talker')], envs[language])
        for language, log in logs.items():
            wait_until(
                lambda log=log, language=language: (
                    len(lines_with(log, 'fresh data after')) > before[language]
                    and len(lines_with(log, 'heard')) > quiet[language]),
                f'the {language} relay to run again', [log])
            held = int(lines_with(log, 'fresh data after')[-1].split('after ')[1].split()[0])
            assert held >= 3, f'{language}: {held} held cycles'
        # Ctrl-C: the relay finishes its cycle, says what happened and leaves in order.
        for language, log in logs.items():
            assert processes.interrupt(f'relay-{language}') == 0, (
                f'the {language} relay did not end in order:\n{log.read_text()[-600:]}')
            summary = lines_with(log, 'Stopped:')
            assert len(summary) == 1, f'{language}:\n{log.read_text()[-600:]}'
            steps, held = int(summary[0].split()[1]), int(summary[0].split()[3])
            assert steps >= 4 and held >= 3, f'{language}: {summary[0]}'
            # What it wrote is gone with it: nothing is left for the daemon to clean.
            leftovers = [p.name for p in dirs[list(logs).index(language)].glob('*relay*.data')]
            assert leftovers == [], f'{language}: {leftovers}'
    finally:
        processes.stop()
        for shm in dirs:
            shutil.rmtree(shm, ignore_errors=True)


def test_a_metronome_in_every_language_with_and_without_real_time(tmp_path):
    # A thousand cycles per second for one second, and how steady they were. Real time
    # is asked for where the language offers it, and taken where the machine allows it.
    shm = pathlib.Path(f'/dev/shm/crom-metronome-{os.getpid()}')
    shutil.rmtree(shm, ignore_errors=True)
    env = domain_env(shm, 25)
    try:
        for language, suffix in {**LANGUAGES, **TYPESCRIPT}.items():
            for arguments in (['1'], ['rt', '1']):
                done = subprocess.run(
                    [required('crom_examples', 'metronome' + suffix)] + arguments, env=env,
                    capture_output=True, text=True, timeout=TIMEOUT)
                what = f'{language} {arguments}:\n{done.stdout}{done.stderr}'
                assert done.returncode == 0, what
                lines = done.stdout.splitlines()
                # Rust, C++ and Ada watch their allocations (D-139): in real time, their
                # steps made none.
                if language in ('rust', 'cpp', 'ada') and 'rt' in arguments:
                    assert lines[3:] == ['0 allocated in real-time steps'], what
                    lines = lines[:3]
                assert lines[0] == '1000 Hz for 1 s...' and len(lines) == 3, what
                if 'rt' not in arguments:
                    assert lines[1] == 'Ordinary scheduling', what
                elif language in ('python', 'typescript'):
                    name = 'Python' if language == 'python' else 'TypeScript'
                    assert lines[1] == f'Real time is not offered in {name}: ordinary scheduling', what
                else:
                    # A cycle of 1 ms has priority 80 everywhere.
                    assert lines[1] == 'Real time, priority 80' or lines[1].startswith(
                        'Real time is not allowed here'), what
                words = lines[2].split()
                assert words[1:5] == ['cycles:', 'latest', 'start', words[4]] and words[5] == 'us,', what
                # Every cycle is accounted for: run, or skipped because the machine was busy.
                assert int(words[0]) == 1000, what
                assert int(words[4]) >= 0 and 'late,' in words and words[-1] == 'skipped', what
    finally:
        shutil.rmtree(shm, ignore_errors=True)


def test_a_real_time_step_that_allocates_is_counted_and_said():
    # metronome rt allocate: every step of a real-time cycle allocates, and its watcher sees
    # each one (crom::rt::Watching in Rust, libcrom_watch in C++ and Ada); said while it runs.
    shm = pathlib.Path(f'/dev/shm/crom-metronome-alloc-{os.getpid()}')
    shutil.rmtree(shm, ignore_errors=True)
    env = domain_env(shm, 25)
    try:
        for language, suffix in {n: s for n, s in LANGUAGES.items() if n in ('rust', 'cpp', 'ada')}.items():
            done = subprocess.run(
                [required('crom_examples', 'metronome' + suffix), 'rt', '1', 'allocate'], env=env,
                capture_output=True, text=True, timeout=TIMEOUT)
            what = f'{language}:\n{done.stdout}{done.stderr}'
            assert done.returncode == 0, what
            lines = done.stdout.splitlines()
            steps = int(lines[2].split()[0])
            # One allocation per step at least (a language may make more than one).
            allocated = int(lines[3].split()[0])
            assert lines[3].endswith(' allocated in real-time steps') and allocated >= steps > 0, what
            assert 'allocation(s) in real-time steps' in done.stdout + done.stderr, what
    finally:
        shutil.rmtree(shm, ignore_errors=True)


def test_a_watchdog_in_every_language_stops_a_cycle_that_misses_its_deadline_or_never_ends():
    # From cycle 20 on, one step in two is too slow: 3 misses in 5 cycles stop it, as early
    # as cycle 24; asked only to warn, it runs its 60 cycles and says so, once.
    shm = pathlib.Path(f'/dev/shm/crom-watchdog-{os.getpid()}')
    shutil.rmtree(shm, ignore_errors=True)
    env = domain_env(shm, 156)
    try:
        for language, suffix in {**LANGUAGES, **TYPESCRIPT}.items():
            for arguments in ([], ['warn']):
                done = subprocess.run(
                    [required('crom_examples', 'watchdog' + suffix)] + arguments, env=env,
                    capture_output=True, text=True, timeout=TIMEOUT)
                what = f'{language} {arguments}:\n{done.stdout}{done.stderr}'
                assert done.returncode == 0, what
                lines = done.stdout.splitlines()
                assert len(lines) == 1, what
                words = lines[0].split()
                steps, late = int(words[-4]), int(words[-2].strip('('))
                warnings = [w for w in done.stderr.splitlines() if 'over their deadline of 10ms' in w]
                assert len(warnings) == 1 and warnings[0].startswith('[WARN] ['), what
                assert '[/watchdog]: ' in warnings[0], what
                if arguments:
                    assert lines[0].startswith('Stopped: its cycles were done, after 60 steps'), what
                    assert late >= 20, what
                    assert 'ERROR' not in done.stderr, what
                else:
                    assert lines[0].startswith('Stopped: the deadline was missed too often, after '), what
                    assert 3 <= late and steps <= 24, what
                    assert 'deadline: 3 of the last 5 cycles over 10ms: stopped' in done.stderr, what
            # Step 10 never ends: the watcher ends the process (70) half a second later.
            began = time.monotonic()
            done = subprocess.run(
                [required('crom_examples', 'watchdog' + suffix), 'stuck'], env=env,
                capture_output=True, text=True, timeout=TIMEOUT)
            took = time.monotonic() - began
            what = f'{language} stuck:\n{done.stdout}{done.stderr}'
            assert done.returncode == 70, what
            assert done.stdout == '', what
            assert '[/watchdog]: stuck in its step for' in done.stderr, what
            assert 'the process ends (70)' in done.stderr, what
            assert took < 8, what
    finally:
        shutil.rmtree(shm, ignore_errors=True)


def test_a_watchdog_in_every_language_stops_when_the_daemon_it_saw_is_gone(processes):
    # Aud-9: the daemon runs, the watchdog sees it; the daemon dies, and two seconds after
    # its beat is not believed any more (a second), the watchdog stops, saying why.
    for language, suffix in {**LANGUAGES, **TYPESCRIPT}.items():
        shm = pathlib.Path(f'/dev/shm/crom-daemon-lost-{os.getpid()}-{language}')
        shutil.rmtree(shm, ignore_errors=True)
        env = domain_env(shm, 158)
        try:
            cromd = processes.start(f'cromd_{language}', [required('crom', 'cromd')], env)
            wait_until(lambda: (shm / '.lifelines.watch').exists(), 'the daemon to beat', [cromd])
            watchdog = processes.start(
                f'watchdog_daemon_{language}', [required('crom_examples', 'watchdog' + suffix), 'daemon'], env)
            time.sleep(1.5)
            assert processes.by_tag[f'watchdog_daemon_{language}'].poll() is None, watchdog.read_text()
            began = time.monotonic()
            processes.kill(f'cromd_{language}')
            wait_until(lambda: 'Stopped: the daemon of the domain was gone' in watchdog.read_text(errors='replace'),
                       f'the {language} watchdog to stop without its daemon', [watchdog])
            took = time.monotonic() - began
            text = watchdog.read_text(errors='replace')
            assert 2.5 <= took < 8, f'{took}\n{text}'
            assert 'the daemon of the domain is gone for 2s' in text and ': stopped' in text, text
        finally:
            processes.stop()
            shutil.rmtree(shm, ignore_errors=True)


def test_a_lockstep_in_every_language_counts_the_cycles_of_each_second():
    # On the clock of the system: steps of 150 ms cannot keep 10 Hz, and cycles are
    # skipped; steps of 20 ms can, and each second has its ten. (With Gazebo driven in
    # lockstep, the first has ten too: tried by hand, see the README.)
    shm = pathlib.Path(f'/dev/shm/crom-lockstep-{os.getpid()}')
    shutil.rmtree(shm, ignore_errors=True)
    env = domain_env(shm, 157)
    try:
        for language, suffix in {**LANGUAGES, **TYPESCRIPT}.items():
            for work, full in (('150', False), ('20', True)):
                done = subprocess.run(
                    [required('crom_examples', 'lockstep' + suffix), work, '3'], env=env,
                    capture_output=True, text=True, timeout=TIMEOUT)
                what = f'{language} {work} ms:\n{done.stdout}{done.stderr}'
                assert done.returncode == 0, what
                lines = done.stdout.splitlines()
                seconds = [line.split() for line in lines if line.startswith('Second ')]
                # Three seconds from a start inside one: two or three whole ones said.
                assert 2 <= len(seconds) <= 3 and len(seconds) == len(lines) - 1, what
                for words in seconds:
                    assert words[3:] == ['cycles,', words[4], 's', 'of', 'wall', 'time'], what
                    assert (int(words[2]) == 10) == full and 5 <= int(words[2]) <= 10, what
                    assert abs(float(words[4]) - 1.0) < 0.2, what
                last = lines[-1].split()
                assert last[0] == 'Stopped:' and last[2:] == ['steps,', last[3], 'skipped'], what
                assert (int(last[3]) == 0) == full, what
    finally:
        shutil.rmtree(shm, ignore_errors=True)


MODES_SYSTEM = pathlib.Path(__file__).resolve().parent.parent / 'modes.system.yaml'


def crom_says(env, *words, cwd=None):
    return subprocess.run(
        [required('bin', 'crom'), *words], env=env, cwd=cwd, capture_output=True, text=True, timeout=120)


@pytest.mark.skipif(shutil.which('ros2') is None, reason='crom mode load runs the processes with ros2 run')
def test_the_modes_of_a_robot_in_every_language_change_by_request_and_by_rules(processes, tmp_path):
    # The parts of the robot in different languages each time; the pilot in each language
    # that has parameters (Ada has none yet).
    other = 'ada' if 'ada' in LANGUAGES else 'rust'
    casts = [
        {'lidar': 'rust', 'camera': 'cpp', 'pilot': 'python', 'stopper': other},
        {'lidar': other, 'camera': 'python', 'pilot': 'cpp', 'stopper': 'rust'},
        {'lidar': 'python', 'camera': other, 'pilot': 'rust', 'stopper': 'cpp'},
    ] + ([{'lidar': 'typescript', 'camera': 'rust', 'pilot': 'typescript', 'stopper': 'python'}] if TYPESCRIPT else [])
    suffixes = {**LANGUAGES, **TYPESCRIPT}
    port = free_port()
    for n, cast in enumerate(casts):
        shm = pathlib.Path(f'/dev/shm/crom-modes-{os.getpid()}-{n}')
        shutil.rmtree(shm, ignore_errors=True)
        env = domain_env(shm, 158 + n)
        router_env = dict(env, ZENOH_CONFIG_OVERRIDE=(
            f'listen/endpoints=["tcp/127.0.0.1:{port}"];scouting/multicast/enabled=false'))
        env['ZENOH_CONFIG_OVERRIDE'] = (
            f'connect/endpoints=["tcp/127.0.0.1:{port}"];scouting/multicast/enabled=false')
        env['CROM_ZENOH_ROUTER'] = f'tcp/127.0.0.1:{port}'
        # The file of the example, with the parts in the languages of this cast.
        text = MODES_SYSTEM.read_text()
        for part, language in cast.items():
            text = re.sub(rf'run: ros2 run crom_examples rover\w* {part}\n',
                          f'run: ros2 run crom_examples rover{suffixes[language]} {part}\n', text)
        system = tmp_path / f'modes{n}.system.yaml'
        system.write_text(text)
        what = f'{cast}'
        try:
            router = processes.start(f'router{n}', [required('rmw_zenoh_cpp', 'rmw_zenohd')], router_env)
            time.sleep(1.0)
            cromd = processes.start(f'cromd{n}', [required('crom', 'cromd')], env)
            logs = {part: processes.start(
                        f'{part}{n}', [required('crom_examples', 'rover' + suffixes[language]), part], env)
                    for part, language in cast.items()}
            done = crom_says(env, 'mode', 'load', str(system), cwd=tmp_path)
            assert done.returncode == 0, what + done.stdout + done.stderr
            assert 'fine: 0 errors, 0 warnings' in done.stdout, done.stdout

            def mode_line():
                return crom_says(env, 'mode').stdout.split('\n')[0]

            wait_until(lambda: mode_line() == 'mode: nominal (start)', 'nominal', [cromd])
            pilot = logs['pilot']
            wait_until(lambda: 'driving at 1 m/s, with the camera' in pilot.read_text(), 'driving', [pilot])
            assert crom_says(env, 'ps').stdout.startswith('mode: nominal (start)\n'), what

            # Asked: degraded, the camera off, the pilot slower; and back.
            done = crom_says(env, 'mode', 'set', 'degraded')
            assert (done.returncode, done.stdout) == (0, 'degraded: reached\n'), what + done.stderr
            wait_until(lambda: 'driving at 0.3 m/s, without the camera' in pilot.read_text(), 'slower', [pilot])
            done = crom_says(env, 'mode', 'set', 'nominal')
            assert (done.returncode, done.stdout) == (0, 'nominal: reached\n'), what + done.stderr
            done = crom_says(env, 'mode', 'set', 'flying')
            assert done.returncode != 0 and "no mode 'flying'" in done.stderr, what

            # The camera gone: degraded by its rule. The lidar gone: the robot stops.
            processes.kill(f'camera{n}')
            wait_until(lambda: mode_line().startswith('mode: degraded (rule lost /camera: its process is gone'),
                       'degraded by its rule', [cromd])
            processes.kill(f'lidar{n}')
            wait_until(lambda: mode_line().startswith('mode: safe_stop (rule stale /scan 300ms: nothing new for'),
                       'safe by its rule', [cromd])
            stopper = logs['stopper']
            wait_until(lambda: 'holding the robot still' in stopper.read_text(), 'the stopper', [stopper])
            # Up only by request, and not without the lidar: safe again, and why.
            done = crom_says(env, 'mode', 'set', 'nominal')
            assert done.returncode != 0, what
            assert 'nominal: not reached: in safe_stop (failed going to nominal: /' in done.stderr, done.stderr

            # The history: every change, its cause and its end.
            log = crom_says(env, 'mode', 'log').stdout
            changes = [line.split('  ')[1] for line in log.splitlines() if not line.startswith('    ')]
            assert changes == [
                '(none) -> nominal', 'nominal -> degraded', 'degraded -> nominal', 'nominal -> degraded',
                'degraded -> safe_stop', 'safe_stop -> nominal', '(none) -> safe_stop'], what + log
            assert 'rule lost /camera: its process is gone  reached' in log, log
            assert 'safe_stop -> nominal  crom mode set (' in log and 'failed in' in log, log

            # A node of ROS 2 reads the mode, latched.
            if n == 0 and shutil.which('ros2'):
                echo = subprocess.run(
                    ['ros2', 'topic', 'echo', '--once', '/crom/mode', 'std_msgs/msg/String'],
                    env=dict(env, RMW_IMPLEMENTATION='rmw_zenoh_cpp'), capture_output=True, text=True,
                    timeout=60)
                assert 'data: safe_stop' in echo.stdout, echo.stdout + echo.stderr

            done = crom_says(env, 'mode', 'clear')
            assert done.returncode == 0, done.stderr
        finally:
            processes.stop()
            shutil.rmtree(shm, ignore_errors=True)


@pytest.mark.skipif(shutil.which('ros2') is None, reason='crom mode load runs the processes with ros2 run')
def test_a_mode_manager_in_every_language_brings_the_robot_back(processes, tmp_path):
    # The rules only go down: without its lidar the robot stops and stays stopped. The
    # manager, a component that uses the modes from its code, brings it back when it can.
    system = tmp_path / 'modes.system.yaml'
    system.write_text(MODES_SYSTEM.read_text())
    for n, (language, suffix) in enumerate({**LANGUAGES, **TYPESCRIPT}.items()):
        shm = pathlib.Path(f'/dev/shm/crom-manager-{os.getpid()}-{n}')
        shutil.rmtree(shm, ignore_errors=True)
        env = domain_env(shm, 162 + n)
        try:
            cromd = processes.start(f'cromd{n}', [required('crom', 'cromd')], env)
            rover = {'lidar': '', 'camera': '_cpp', 'pilot': '_py', 'stopper': ''}
            for part, program in rover.items():
                processes.start(f'{part}{n}', [required('crom_examples', 'rover' + program), part], env)
            done = crom_says(env, 'mode', 'load', str(system), cwd=tmp_path)
            assert done.returncode == 0, done.stdout + done.stderr

            def mode_line():
                return crom_says(env, 'mode').stdout.split('\n')[0]

            wait_until(lambda: mode_line() == 'mode: nominal (start)', 'nominal', [cromd])
            manager = processes.start(
                f'manager{n}', [required('crom_examples', 'mode_manager' + suffix)], env)
            # The lidar gone: stopped by its rule; the manager tries, and it cannot yet.
            processes.kill(f'lidar{n}')
            wait_until(lambda: mode_line().startswith('mode: safe_stop (rule stale /scan'), 'safe', [cromd])
            wait_until(lambda: 'not yet, in safe_stop (failed going to nominal: /lidar' in manager.read_text(),
                       f'the {language} manager to try', [manager, cromd])
            # The lidar back: the manager brings the robot back to nominal.
            processes.start(f'lidar{n}b', [required('crom_examples', 'rover'), 'lidar'], env)
            # Asked with a reason, which the cause says (D-121).
            wait_until(lambda: mode_line() == 'mode: nominal (/mode_manager: three cycles in safe_stop)',
                       'nominal again', [manager, cromd])
            wait_until(lambda: 'back in nominal' in manager.read_text(), f'the {language} manager to say it',
                       [manager])
            assert 'in safe_stop, trying nominal' in manager.read_text(), language
        finally:
            processes.stop()
            shutil.rmtree(shm, ignore_errors=True)


@pytest.mark.skipif(shutil.which('ros2') is None, reason='crom mode load runs the processes with ros2 run')
def test_faults_made_on_purpose_make_the_modes_react(processes, tmp_path):
    # crom fault on the rover: its modes react as declared. Only the processes that accept
    # faults (CROM_FAULTS=1) see them.
    system = tmp_path / 'modes.system.yaml'
    system.write_text(MODES_SYSTEM.read_text())
    shm = pathlib.Path(f'/dev/shm/crom-faults-{os.getpid()}')
    shutil.rmtree(shm, ignore_errors=True)
    # With its black box on (D-109), kept where the test looks.
    env = dict(domain_env(shm, 166), CROM_BLACKBOX_DIR=str(tmp_path / 'box'))
    taking = dict(env, CROM_FAULTS='1')
    try:
        done = crom_says(env, 'blackbox', 'on')
        assert done.returncode == 0, done.stdout + done.stderr
        cromd = processes.start('cromd', [required('crom', 'cromd')], env)
        parts = {'lidar': ('', taking), 'camera': ('_cpp', taking), 'pilot': ('_py', taking), 'stopper': ('', env)}
        for part, (program, part_env) in parts.items():
            processes.start(part, [required('crom_examples', 'rover' + program), part], part_env)
        done = crom_says(env, 'mode', 'load', str(system), cwd=tmp_path)
        assert done.returncode == 0, done.stdout + done.stderr

        def mode_line():
            return crom_says(env, 'mode').stdout.split('\n')[0]

        wait_until(lambda: mode_line() == 'mode: nominal (start)', 'nominal', [cromd])
        # The lidar stops publishing for 2 s: the robot stops, by its rule.
        done = crom_says(env, 'fault', '/scan', 'stop', '2s')
        assert done.returncode == 0 and done.stdout.startswith('fault: /scan stop'), done.stdout + done.stderr
        assert '/scan  stop (seed 1), ' in crom_says(env, 'fault', 'list').stdout
        wait_until(lambda: mode_line().startswith('mode: safe_stop (rule stale /scan 300ms'), 'safe', [cromd])
        lidar = processes.by_tag['lidar']
        wait_until(lambda: 'fault injected (stop): /scan not published' in
                   (tmp_path / 'lidar.log').read_text(), 'the lidar to say it', [tmp_path / 'lidar.log'])
        # Over: back up, by request.
        time.sleep(2.2)
        done = crom_says(env, 'mode', 'set', 'nominal')
        assert done.returncode == 0, done.stdout + done.stderr
        # The camera killed: degraded, by its rule; its process ended by SIGKILL.
        done = crom_says(env, 'fault', '/camera', 'kill')
        assert done.returncode == 0, done.stderr
        camera = processes.by_tag['camera']
        camera.wait(timeout=10)
        assert camera.returncode == -9, camera.returncode
        wait_until(lambda: mode_line().startswith('mode: degraded (rule lost /camera: its process is gone'),
                   'degraded', [cromd])
        # A process that does not accept faults never sees them.
        done = crom_says(env, 'fault', '/stopper', 'kill')
        assert done.returncode == 0, done.stderr
        time.sleep(1.0)
        assert processes.by_tag['stopper'].poll() is None, 'killed without accepting faults'
        assert crom_says(env, 'fault', 'clear').stdout == 'no faults\n'
        assert lidar.poll() is None
        # The black box tells it all: the faults, the changes of mode, the camera that died;
        # and keeps an incident of each grave one.
        told = crom_says(env, 'blackbox', '--since', '1m').stdout
        for said in ['fault: fault injected (stop): /scan not published', '] [cromd] mode: nominal -> safe_stop',
                     '] [cromd] mode: nominal -> degraded', 'died without closing']:
            assert said in told, f'{said!r} not in {told}'
        wait_until(lambda: crom_says(env, 'blackbox', 'incidents').stdout.count('.crombox') >= 1,
                   'an incident', [cromd])
    finally:
        processes.stop()
        shutil.rmtree(shm, ignore_errors=True)


def test_a_rover_part_that_dies_is_started_again_and_lost_when_it_does_not_come_back(processes, tmp_path):
    # Supervised restart (D-112): the camera of the rover, declared in restart:, killed. The
    # test starts it again as systemd would: one restart, the mode stays. Killed once more and
    # left down: lost after its grace, and the modes react.
    system = tmp_path / 'modes.system.yaml'
    system.write_text(MODES_SYSTEM.read_text())
    shm = pathlib.Path(f'/dev/shm/crom-restart-{os.getpid()}')
    shutil.rmtree(shm, ignore_errors=True)
    env = domain_env(shm, 167)
    taking = dict(env, CROM_FAULTS='1')
    try:
        cromd = processes.start('cromd', [required('crom', 'cromd')], env)
        parts = {'lidar': ('', env), 'camera': ('_cpp', taking), 'pilot': ('_py', env), 'stopper': ('', env)}
        for part, (program, part_env) in parts.items():
            processes.start(part, [required('crom_examples', 'rover' + program), part], part_env)
        for what in ('restart', 'mode'):
            done = crom_says(env, what, 'load', str(system), cwd=tmp_path)
            assert done.returncode == 0, done.stdout + done.stderr

        def mode_line():
            return crom_says(env, 'mode').stdout.split('\n')[0]

        def restarts():
            return crom_says(env, 'restart').stdout

        wait_until(lambda: mode_line() == 'mode: nominal (start)', 'nominal', [cromd])
        wait_until(lambda: '0 restart(s) in the window' in restarts(), 'the camera looked after', [cromd])
        # Killed, and started again at once: put back to work, counted; the mode stays.
        assert crom_says(env, 'fault', '/camera', 'kill').returncode == 0
        processes.by_tag['camera'].wait(timeout=10)
        processes.start('camera_again', [required('crom_examples', 'rover_cpp'), 'camera'], taking)
        wait_until(lambda: '1 restart(s) in the window' in restarts(), 'the restart to be counted', [cromd])
        assert crom_says(env, 'lifecycle', 'get', '/camera').stdout.strip() == 'active'
        assert mode_line() == 'mode: nominal (start)', mode_line()
        assert 'restart: /camera 1 of 1 in 60 s' in crom_says(env, 'ps').stdout
        # Killed again, and left down: lost once its 3 s are over; degraded, by its rule.
        assert crom_says(env, 'fault', '/camera', 'kill').returncode == 0
        processes.by_tag['camera_again'].wait(timeout=10)
        wait_until(lambda: 'lost (its process did not come back in 3 s)' in restarts(), 'the camera lost', [cromd])
        wait_until(lambda: mode_line().startswith('mode: degraded (rule lost /camera: its restarts gave up'),
                   'degraded', [cromd])
        log = (tmp_path / 'cromd.log').read_text(errors='replace')
        # Seen already at work, or still in its first state and taken to work by cromd: which
        # depends on when cromd looks; counted the same.
        back = ['cromd: restart: /camera came back at work (its process was started again): 1 of 1',
                'cromd: restart: /camera put back to work (its process came back): 1 of 1']
        assert any(said in log for said in back), f'neither of {back!r} in the log of cromd'
        said = 'cromd: restart: /camera is lost: its process did not come back in 3 s'
        assert said in log, f'{said!r} not in the log of cromd'
    finally:
        processes.stop()
        shutil.rmtree(shm, ignore_errors=True)


def test_crom_hello_is_an_extension_of_crom_installed_by_this_package(processes):
    # crom-hello, installed in lib/crom_examples, makes `crom hello` (D-107).
    shm = pathlib.Path(f'/dev/shm/crom-hello-{os.getpid()}')
    shutil.rmtree(shm, ignore_errors=True)
    env = domain_env(shm, 167)
    try:
        processes.start('relay', [required('crom_examples', 'relay')], env)
        wait_until(lambda: 'Hello, /relay' in crom_says(env, 'hello').stdout, 'crom hello to greet the relay')
        done = crom_says(env, 'hello')
        assert done.returncode == 0, done.stderr
        assert 'Hello, /relay (local, running at 2 Hz)' in done.stdout, done.stdout
        assert done.stdout.rstrip().endswith('1 components in domain 167'), done.stdout
        assert 'Says hello to every component' in crom_says(env, 'help').stdout
    finally:
        processes.stop()
        shutil.rmtree(shm, ignore_errors=True)


def test_a_command_of_crom_can_be_written_again_as_an_extension(processes):
    # crom-topics is `crom topic list` written with the public API only (D-125 Ext-8): the
    # two say the same, with and without the types, and the extension is no component.
    shm = pathlib.Path(f'/dev/shm/crom-topics-{os.getpid()}')
    shutil.rmtree(shm, ignore_errors=True)
    env = domain_env(shm, 168)
    try:
        processes.start('talker', [required('crom_examples', 'talker')], env)
        processes.start('relay', [required('crom_examples', 'relay')], env)
        wait_until(lambda: '/relay' in crom_says(env, 'topic', 'list').stdout, 'the topics of the relay')
        for words in (['topic', 'list'], ['topic', 'list', '-t']):
            ours, theirs = crom_says(env, *words), crom_says(env, 'topics', *words[2:])
            assert theirs.returncode == 0, theirs.stderr
            assert theirs.stdout == ours.stdout and ours.stdout, f'{words}:\n{ours.stdout}---\n{theirs.stdout}'
        assert '/crom_topics' not in crom_says(env, 'node', 'list').stdout
        assert 'The topics of the domain' in crom_says(env, 'help').stdout
    finally:
        processes.stop()
        shutil.rmtree(shm, ignore_errors=True)


# Sequences of components, in every language (Ada: Crom.Activities.Sequence).
SEQUENCE_LANGUAGES = LANGUAGES
# The example with code for its transitions (heater) has no Ada version.
NOT_ADA_LANGUAGES = {name: suffix for name, suffix in LANGUAGES.items() if name != 'ada'}


def test_a_pipeline_in_one_process_runs_in_the_order_it_was_given():
    # Sensor, filter and controller in one process. In that order a reading reaches the
    # controller in the cycle it was taken; the other way round, two cycles later.
    for language, suffix in SEQUENCE_LANGUAGES.items():
        for arguments, age in ((['12'], 0), (['reverse', '12'], 2)):
            shm = pathlib.Path(f'/dev/shm/crom-pipeline-{os.getpid()}-{language}-{age}')
            shutil.rmtree(shm, ignore_errors=True)
            try:
                done = subprocess.run(
                    [required('crom_examples', 'chain_pipeline' + suffix)] + arguments,
                    env=domain_env(shm, 30), capture_output=True, text=True, timeout=TIMEOUT)
                what = f'{language} {arguments}:\n{done.stdout}{done.stderr}'
                assert done.returncode == 0, what
                lines = done.stdout.splitlines()
                work = [line for line in lines if 'the controller works on reading' in line]
                assert lines[-1].startswith('Stopped: 12 cycles, longest '), what
                # Every cycle from the first one that has something to work on.
                assert len(work) == 12 - age, what
                for number, line in enumerate(work, start=1 + age):
                    expected = (
                        f'Cycle {number}: the controller works on reading {number - age} '
                        f'({age} cycles old)')
                    assert line == expected, what
            finally:
                shutil.rmtree(shm, ignore_errors=True)


ORDERED_SYSTEM = pathlib.Path(__file__).resolve().parent.parent / 'ordered.system.yaml'


def run_ordered(env, languages, cycles=30):
    # The camera, the smoother and the pilot, each in its process and language; what the
    # pilot said (and, after it, what the other two said on stderr) and the ages it saw, in ms.
    camera, smoother, pilot = (
        required('crom_examples', 'ordered' + {**LANGUAGES, **TYPESCRIPT}[language]) for language in languages)
    others = [
        subprocess.Popen([program, role, str(cycles + 10)], env=env, stdout=subprocess.DEVNULL,
                         stderr=subprocess.PIPE, text=True)
        for program, role in ((camera, 'camera'), (smoother, 'smoother'))]
    try:
        done = subprocess.run(
            [pilot, 'pilot', str(cycles)], env=env, capture_output=True, text=True, timeout=TIMEOUT)
    finally:
        said = []
        for other, role in zip(others, ('camera', 'smoother')):
            other.kill()
            _, err = other.communicate(timeout=10)
            said.append(f'[{role}, exit {other.returncode}] {err.strip()}')
    ages = [int(line.split(' a reading ')[1].split(' ms')[0])
            for line in done.stdout.splitlines() if 'the pilot works on a reading' in line]
    done.stderr += '\n' + '\n'.join(said)
    return done, ages


@pytest.mark.skipif(shutil.which('ros2') is None, reason='crom check runs the processes with ros2 run')
def test_an_order_declared_in_the_system_file_runs_processes_of_any_language_in_it(tmp_path):
    # Three plain components in three processes; the order is in ordered.system.yaml only.
    shm = pathlib.Path(f'/dev/shm/crom-ordered-{os.getpid()}')
    shutil.rmtree(shm, ignore_errors=True)
    env = domain_env(shm, 31)
    try:
        # crom check proves the camera and the smoother (real time, 5 ms of budget each) fit on
        # processor 0, and bounds the chain with the order: the smoother starts at the end of
        # the camera's 20 ms and answers in 10 (its 5 ms and the camera's, same priority).
        done = subprocess.run(
            [required('bin', 'crom'), 'schedule', 'set', str(ORDERED_SYSTEM)], cwd=tmp_path, env=env,
            capture_output=True, text=True, timeout=120)
        assert done.returncode == 0, done.stdout + done.stderr
        assert 'chain raw_to_smooth (/raw \u2192 /smoother \u2192 /smooth): at most 30ms (limit 50ms)' in done.stdout, (
            done.stdout)
        assert 'processor 0 of this_computer: 2 real-time activities, utilization 0.10' in done.stdout, done.stdout
        assert '/smoother  C 5ms (budget), T 100ms, D 20ms: R 10ms' in done.stdout, done.stdout
        assert '/smoother  order sense_to_drive #2, +20 ms' in done.stdout, done.stdout
        # Each language for the three, and the three of the file mixed.
        mixed = [('rust', 'cpp', 'python')] + ([('typescript', 'python', 'rust')] if TYPESCRIPT else [])
        for languages in [(language,) * 3 for language in {**LANGUAGES, **TYPESCRIPT}] + mixed:
            done, ages = run_ordered(env, languages)
            what = f'{languages}:\n{done.stdout}{done.stderr}\n{ages}'
            assert done.returncode == 0, what
            assert len(ages) >= 20, what
            # Every reading is of the same period of the machine (younger than one), taken by
            # the camera at its start and seen by the pilot 40 ms later.
            assert all(30 <= age < 100 for age in ages), what
            assert 38 <= sorted(ages)[len(ages) // 2] <= 50, what
    finally:
        subprocess.run(
            [required('bin', 'crom'), 'schedule', 'clear'], env=env, capture_output=True, timeout=30)
        shutil.rmtree(shm, ignore_errors=True)


def test_a_component_with_a_fast_loop_and_a_slow_one():
    # A controller that plans in its main cycles and commands in others, half as often as
    # the sensor of its fast sequence reads.
    # In TypeScript, three runs instead of a chain of steps (every step in the thread of Node).
    for language, suffix in {**SEQUENCE_LANGUAGES, **TYPESCRIPT}.items():
        shm = pathlib.Path(f'/dev/shm/crom-two-rates-{os.getpid()}-{language}')
        shutil.rmtree(shm, ignore_errors=True)
        try:
            done = subprocess.run(
                [required('crom_examples', 'two_rates' + suffix), '6'],
                env=domain_env(shm, 36), capture_output=True, text=True, timeout=TIMEOUT)
            what = f'{language}:\n{done.stdout}{done.stderr}'
            assert done.returncode == 0, what
            lines = done.stdout.splitlines()
            plans = [line for line in lines if line.startswith('Plan ')]
            numbers = [int(line.split(':')[0].split()[1]) for line in plans]
            # One cycle after another up to the sixth; the first may come while the component
            # is still becoming active (held, without a step), as on a loaded machine.
            assert numbers and numbers[0] <= 2 and numbers == list(range(numbers[0], 7)), what
            words = lines[-1].split()
            assert words[:1] == ['Stopped:'] and words[2] == 'plans,' and words[-1] == 'readings', what
            stopped_plans, commands, readings = int(words[1]), int(words[3]), int(words[6])
            assert stopped_plans == len(numbers), what
            # Six plans at 5 Hz are a second: about a hundred readings, and never more
            # than one command for every two of them.
            assert readings >= 50, what
            assert readings // 4 <= commands <= readings // 2 + 2, what
        finally:
            shutil.rmtree(shm, ignore_errors=True)


def test_a_stage_runs_at_once_when_another_one_has_new_data():
    # A trigger of a sequence (D-144): the estimator runs in the cycles the sensor has news,
    # at most 20 times per second, and not only at its 10 Hz. Not in TypeScript.
    for language, suffix in LANGUAGES.items():
        shm = pathlib.Path(f'/dev/shm/crom-on-new-data-{os.getpid()}-{language}')
        shutil.rmtree(shm, ignore_errors=True)
        try:
            done = subprocess.run(
                [required('crom_examples', 'chain_triggers' + suffix), '100'],
                env=domain_env(shm, 37), capture_output=True, text=True, timeout=TIMEOUT)
            what = f'{language}:\n{done.stdout}{done.stderr}'
            assert done.returncode == 0, what
            lines = done.stdout.splitlines()
            words = lines[-1].split()
            assert words[:1] == ['Stopped:'] and words[2] == 'cycles,' and words[-1] == 'news', what
            cycles, estimates, news = int(words[1]), int(words[3]), int(words[6])
            assert cycles == 100 and news == 33, what
            ran = [line.split() for line in lines if line.startswith('Cycle ')]
            assert len(ran) == estimates, what
            # A second: more often than its 10 Hz, and never more than its 20.
            assert 14 <= estimates <= 21, what
            # Every estimate but the first (by the clock, before any data) is on data of
            # that cycle or, when the news had to wait, of at most five cycles before.
            for line in ran[1:]:
                in_cycle, of_cycle = int(line[1].rstrip(':')), int(line[-1])
                assert 0 <= in_cycle - of_cycle <= 5, what
            numbers = [int(line[1].rstrip(':')) for line in ran]
            assert all(later - sooner >= 5 for sooner, later in zip(numbers, numbers[1:])), what
        finally:
            shutil.rmtree(shm, ignore_errors=True)


def test_a_stage_on_data_sees_each_scan_soon_after_it_is_published():
    # A trigger by data (D-156): the sequence of 5 Hz wakes up for each scan of its lidar (every
    # 130 ms), instead of looking at it at its next cycle, up to 200 ms later. Not in TypeScript.
    for language, suffix in LANGUAGES.items():
        shm = pathlib.Path(f'/dev/shm/crom-on-data-{os.getpid()}-{language}')
        shutil.rmtree(shm, ignore_errors=True)
        try:
            done = subprocess.run(
                [required('crom_examples', 'chain_on_data' + suffix), '10'],
                env=domain_env(shm, 38), capture_output=True, text=True, timeout=TIMEOUT)
            what = f'{language}:\n{done.stdout}{done.stderr}'
            assert done.returncode == 0, what
            lines = done.stdout.splitlines()
            words = lines[-1].split()
            # Ten cycles of the clock, and those woken by data besides.
            assert words[:1] == ['Stopped:'] and int(words[1]) >= 10, what
            seen = [float(line.split()[2]) for line in lines if line.startswith('Scan seen ')]
            # Two seconds of scans every 130 ms: about fifteen, each seen within milliseconds.
            assert len(seen) >= 10, what
            assert all(late < 50.0 for late in seen), what
        finally:
            shutil.rmtree(shm, ignore_errors=True)


def test_a_robot_configures_itself_again_without_ending_its_run():
    # Work with no step in progress and a rate that is asked again (D-147): a second at
    # 5 Hz and a second at 20 Hz, in one chain that never ends. Not in TypeScript.
    for language, suffix in LANGUAGES.items():
        shm = pathlib.Path(f'/dev/shm/crom-reconfigure-{os.getpid()}-{language}')
        shutil.rmtree(shm, ignore_errors=True)
        try:
            done = subprocess.run(
                [required('crom_examples', 'run_reconfigure' + suffix), '200'],
                env=domain_env(shm, 37), capture_output=True, text=True, timeout=TIMEOUT)
            what = f'{language}:\n{done.stdout}{done.stderr}'
            assert done.returncode == 0, what
            assert 'Configured again' in done.stdout, what
            words = done.stdout.splitlines()[-1].split()
            assert words[:1] == ['Stopped:'], what
            cycles, before, after = int(words[1]), int(words[3]), int(words[-2])
            assert cycles == 200 and 4 <= before <= 6 and 18 <= after <= 21, what
        finally:
            shutil.rmtree(shm, ignore_errors=True)


def test_a_component_with_two_activities():
    # Each activity in a thread CROM makes; when one ends, the other ends with it.
    for language, suffix in {**LANGUAGES, **TYPESCRIPT}.items():
        shm = pathlib.Path(f'/dev/shm/crom-activities-{os.getpid()}-{language}')
        shutil.rmtree(shm, ignore_errors=True)
        try:
            done = subprocess.run(
                [required('crom_examples', 'activities' + suffix), '5'],
                env=domain_env(shm, 37), capture_output=True, text=True, timeout=TIMEOUT)
            what = f'{language}:\n{done.stdout}{done.stderr}'
            assert done.returncode == 0, what
            lines = done.stdout.splitlines()
            plans = [line for line in lines if line.startswith('Plan ')]
            assert [line.split(':')[0] for line in plans] == [f'Plan {n}' for n in range(1, 6)], what
            words = lines[-1].split()
            assert words[0] == 'Stopped:' and words[1] == '5' and words[-1] == 'commands', what
            # Five plans at 10 Hz are half a second: about 200 commands at 500 Hz.
            assert int(words[3]) >= 100, what
            # The notice of plan 3 reached control once.
            notices = [line for line in lines if line.startswith('Control: brake at command ')]
            assert len(notices) == 1, what
        finally:
            shutil.rmtree(shm, ignore_errors=True)


def test_a_component_written_as_a_class_in_every_language():
    # D-157: a class (a struct in Rust, a derived type in Ada) whose step is a method.
    for language, suffix in {**LANGUAGES, **TYPESCRIPT}.items():
        shm = pathlib.Path(f'/dev/shm/crom-inheritance-{os.getpid()}-{language}')
        shutil.rmtree(shm, ignore_errors=True)
        try:
            done = subprocess.run(
                [required('crom_examples', 'run_timer' + suffix), '11'],
                env=domain_env(shm, 40), capture_output=True, text=True, timeout=TIMEOUT)
            what = f'{language}:\n{done.stdout}{done.stderr}'
            assert done.returncode == 0, what
            said = [line for line in done.stderr.splitlines() + done.stdout.splitlines() if '[my_crom_node]: ' in line]
            assert len(said) == 1 and 'cycle 10, x = 11' in said[0], what
            assert '11 steps' in done.stdout or 'steps=11' in done.stdout, what
        finally:
            shutil.rmtree(shm, ignore_errors=True)


def test_several_components_run_together_in_every_language():
    # Two components given to one run: the camera stops after 20 images, and the run ends.
    for language, suffix in {**LANGUAGES, **TYPESCRIPT}.items():
        shm = pathlib.Path(f'/dev/shm/crom-run-components-{os.getpid()}-{language}')
        shutil.rmtree(shm, ignore_errors=True)
        try:
            done = subprocess.run(
                [required('crom_examples', 'run_components' + suffix), '20'],
                env=domain_env(shm, 45), capture_output=True, text=True, timeout=TIMEOUT)
            what = f'{language}:\n{done.stdout}{done.stderr}'
            assert done.returncode == 0, what
            looked = [line for line in done.stdout.splitlines() if line.startswith('Detector: looked at image ')]
            assert len(looked) >= 15, what
            assert 'Stopped: 20 images, ' in done.stdout, what
        finally:
            shutil.rmtree(shm, ignore_errors=True)


def test_a_program_with_a_loop_of_its_own_in_every_language():
    # The alternative to an activity: its own loop waits for /chatter and drains it.
    for language, suffix in {**LANGUAGES, **TYPESCRIPT}.items():
        shm = pathlib.Path(f'/dev/shm/crom-own-loop-{os.getpid()}-{language}')
        shutil.rmtree(shm, ignore_errors=True)
        env = domain_env(shm, 46)
        talker = subprocess.Popen(
            [required('crom_examples', 'talker')], env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        try:
            done = subprocess.run(
                [required('crom_examples', 'run_own_loop' + suffix), '3'],
                env=env, capture_output=True, text=True, timeout=TIMEOUT)
            what = f'{language}:\n{done.stdout}{done.stderr}'
            assert done.returncode == 0, what
            heard = [line for line in done.stdout.splitlines() if line.startswith('I heard: [Hello World: ')]
            assert len(heard) >= 3, what
        finally:
            talker.terminate()
            talker.wait(timeout=10)
            shutil.rmtree(shm, ignore_errors=True)


def test_a_class_whose_activities_are_its_methods_in_every_language():
    # D-157: two activities of one component, each step a method of it.
    for language, suffix in {**LANGUAGES, **TYPESCRIPT}.items():
        shm = pathlib.Path(f'/dev/shm/crom-inheritance-activities-{os.getpid()}-{language}')
        shutil.rmtree(shm, ignore_errors=True)
        try:
            done = subprocess.run(
                [required('crom_examples', 'run_activities' + suffix), '2'],
                env=domain_env(shm, 41), capture_output=True, text=True, timeout=TIMEOUT)
            what = f'{language}:\n{done.stdout}{done.stderr}'
            assert done.returncode == 0, what
            text = done.stdout + done.stderr
            reports = [line.split('[my_crom_node]: ')[1] for line in text.splitlines() if '[my_crom_node]: report' in line]
            assert [r.split(',')[0] for r in reports] == ['report 1', 'report 2'], what
            # A second at 10 Hz between the two reports: x grew by about ten.
            first, second = (float(r.split('x = ')[1]) for r in reports)
            assert 5 <= second - first <= 15, what
        finally:
            shutil.rmtree(shm, ignore_errors=True)


def test_a_class_with_a_life_cycle_starts_again_when_activated_in_every_language(processes):
    # D-157: x goes back to 0.0 each time the component becomes active.
    for language, suffix in {**LANGUAGES, **TYPESCRIPT}.items():
        shm = pathlib.Path(f'/dev/shm/crom-inheritance-lifecycle-{os.getpid()}-{language}')
        shutil.rmtree(shm, ignore_errors=True)
        env = domain_env(shm, 42)

        def crom_command(*arguments, env=env):
            done = subprocess.run(
                [required('bin', 'crom'), 'lifecycle', *arguments], env=env,
                capture_output=True, text=True, timeout=TIMEOUT)
            return done.returncode, (done.stdout + done.stderr).strip()

        try:
            tag = f'inheritance-lifecycle-{language}'
            log = processes.start(tag, [required('crom_examples', 'inheritance_lifecycle' + suffix), '40'], env)
            # A step must have counted before the restart, or x keeps up with the cycles.
            wait_until(lambda: len(lines_with(log, 'cycle ')) >= 1, f'the {language} class to count', [log])
            assert crom_command('set', '/my_crom_node', 'deactivate')[0] == 0
            assert crom_command('set', '/my_crom_node', 'activate')[0] == 0
            assert processes.by_tag[tag].wait(timeout=20) == 0
            text = log.read_text()
            assert text.count('active: x = 0.0') == 2, f'{language}:\n{text}'
            # After the second activation it counts from 0.0 again: x is less than the cycle.
            last = lines_with(log, 'cycle ')[-1].split('[my_crom_node]: ')[1]
            cycle, x = int(last.split(',')[0].split()[1]), float(last.split('x = ')[1])
            assert x < cycle, f'{language}:\n{text}'
        finally:
            processes.stop()
            shutil.rmtree(shm, ignore_errors=True)


def test_a_costmap_guarded_between_two_activities():
    # Large state in place (D-98): not in Python, whose lock already serializes everything.
    for language, suffix in {n: s for n, s in LANGUAGES.items() if n != 'python'}.items():
        shm = pathlib.Path(f'/dev/shm/crom-costmap-{os.getpid()}-{language}')
        shutil.rmtree(shm, ignore_errors=True)
        try:
            done = subprocess.run(
                [required('crom_examples', 'costmap_guard' + suffix), '5'],
                env=domain_env(shm, 38), capture_output=True, text=True, timeout=TIMEOUT)
            what = f'{language}:\n{done.stdout}{done.stderr}'
            assert done.returncode == 0, what
            lines = done.stdout.splitlines()
            maps = [line for line in lines if line.startswith('Map ')]
            assert [line.split(':')[0] for line in maps] == [f'Map {n}' for n in range(1, 6)], what
            assert [line.split(': ')[1].split(',')[0] for line in maps] == [
                f'row {n} painted' for n in range(5)], what
            words = lines[-1].split()
            assert words[:3] == ['Stopped:', '5', 'rows,'], what
            # Five rows at 5 Hz are a second: about 100 checks at 100 Hz.
            checks = int(words[3])
            assert checks >= 50, what
            # Every row and every check used it once.
            used = int(words[words.index('used') + 1])
            assert used == 5 + checks, what
            # The most it is held is declared (D-139): painting a row never takes 1 ms.
            assert lines[-1].endswith('held over its most 0 times'), what
        finally:
            shutil.rmtree(shm, ignore_errors=True)


def test_a_supervisor_in_every_language_sees_and_asks_another_component(processes):
    # D-123: what crom ps and crom top read, and crom lifecycle set does, from a program.
    for language, suffix in {**LANGUAGES, **TYPESCRIPT}.items():
        shm = pathlib.Path(f'/dev/shm/crom-supervisor-{os.getpid()}-{language}')
        shutil.rmtree(shm, ignore_errors=True)
        env = domain_env(shm, 39)
        try:
            processes.start(f'talker-sup-{language}', [required('crom_examples', 'talker')], env)
            relay = processes.start(f'relay-sup-{language}', [required('crom_examples', 'relay')], env)
            done = subprocess.run(
                [required('crom_examples', 'supervisor' + suffix)],
                env=env, capture_output=True, text=True, timeout=TIMEOUT)
            what = f'{language}:\n{done.stdout}{done.stderr}'
            assert done.returncode == 0, what
            lines = done.stdout.splitlines()
            # Its cycles: the one that drives its life cycle and the one of its activity.
            assert lines[0] == '/relay: active, 2 cycle(s), the first at 2.0 Hz', what
            words = lines[1].split()
            assert lines[1].startswith('/relay (topic): 1 writer(s), ') and 1.0 <= float(words[4]) <= 3.0, what
            assert lines[2:] == ['deactivate: done', '/relay: inactive', 'activate: done'], what
            # The relay went on after it: back at work.
            wait_until(lambda: len(lines_with(relay, '(new)')) + len(lines_with(relay, '(again)')) >= 1,
                       f'the relay of {language} at work', [relay])
        finally:
            for tag in (f'talker-sup-{language}', f'relay-sup-{language}'):
                if tag in processes.by_tag:
                    processes.kill(tag)
            shutil.rmtree(shm, ignore_errors=True)


def test_a_heater_in_every_language_is_taken_through_its_life_from_outside(processes):
    # A component that starts unconfigured and is told what to do with `crom lifecycle`.
    for language, suffix in {**NOT_ADA_LANGUAGES, **TYPESCRIPT}.items():
        shm = pathlib.Path(f'/dev/shm/crom-heater-{os.getpid()}-{language}')
        shutil.rmtree(shm, ignore_errors=True)
        env = domain_env(shm, 32)

        def crom_command(*arguments, env=env):
            done = subprocess.run(
                [required('bin', 'crom'), 'lifecycle', *arguments], env=env,
                capture_output=True, text=True, timeout=TIMEOUT)
            return done.returncode, (done.stdout + done.stderr).strip()

        try:
            log = processes.start(
                f'heater-{language}', [required('crom_examples', 'heater' + suffix)], env)
            wait_until(
                lambda: crom_command('get', '/heater') == (0, 'unconfigured'),
                f'the {language} heater to be there, unconfigured', [log])
            # The component, where it runs, its process and its state.
            assert crom_command('list')[1].split()[-4:] == ['/heater', 'local', str(
                processes.by_tag[f'heater-{language}'].pid), 'unconfigured']
            # What does not start from where it is is refused, and nothing runs.
            code, text = crom_command('set', '/heater', 'activate')
            assert code == 1 and 'cannot activate from there' in text, text
            assert crom_command('set', '/heater', 'configure') == (0, '/heater: unconfigured -> inactive')
            assert crom_command('set', '/heater', 'activate') == (0, '/heater: inactive -> active')
            wait_until(
                lambda: len(lines_with(log, 'degrees')) >= 4, f'the {language} heater to heat', [log])
            assert crom_command('set', '/heater', 'deactivate') == (0, '/heater: active -> inactive')
            heated = len(lines_with(log, 'Cycle'))
            # Its own code refuses to clean up while hot: it stays inactive.
            code, text = crom_command('set', '/heater', 'cleanup')
            assert code == 1 and text.endswith('/heater refused to cleanup: it stays inactive'), text
            assert crom_command('get', '/heater') == (0, 'inactive')
            time.sleep(1.2)
            assert len(lines_with(log, 'Cycle')) == heated, 'a step ran while inactive'
            assert crom_command('set', '/heater', 'shutdown') == (0, '/heater: inactive -> finalized')
            assert processes.by_tag[f'heater-{language}'].wait(timeout=10) == 0
            text = log.read_text()
            order = [
                'Waiting to be configured', 'Configured: the target is 23.0 degrees',
                'Activated: heating', 'Cycle 1: 20.8 degrees', 'Deactivated: not heating',
                'Refusing to clean up: still at', 'Shutting down', 'Stopped: ']
            positions = [text.find(piece) for piece in order]
            assert all(p >= 0 for p in positions) and positions == sorted(positions), (
                f'{language}:\n{text}')
            # What it says about its life goes through its logger, in the format of ROS 2.
            lines = [line for line in text.splitlines() if '[heater]: ' in line]
            assert len(lines) >= 6 and all(line.startswith(('[INFO] [', '[WARN] [')) for line in lines), text
            assert any(line.startswith('[WARN] [') and 'Refusing to clean up' in line for line in lines), text
            code, text = crom_command('get', '/heater')
            assert code == 1 and "no component called '/heater' runs cycles" in text, text
        finally:
            processes.stop()
            shutil.rmtree(shm, ignore_errors=True)


def test_a_group_in_every_language_lives_as_one_and_in_order(processes):
    # A robot that leads its base and its arm: their code runs in order, all or none going
    # up, and the group is taken through its life from outside by asking the leader.
    for language, suffix in {**LANGUAGES, **TYPESCRIPT}.items():
        shm = pathlib.Path(f'/dev/shm/crom-group-{os.getpid()}-{language}')
        shutil.rmtree(shm, ignore_errors=True)
        env = domain_env(shm, 33)

        def crom_command(*arguments, env=env):
            done = subprocess.run(
                [required('bin', 'crom'), 'lifecycle', *arguments], env=env,
                capture_output=True, text=True, timeout=TIMEOUT)
            return done.returncode, (done.stdout + done.stderr).strip()

        try:
            log = processes.start(
                f'group-{language}', [required('crom_examples', 'group' + suffix)], env)
            # The cycles tried to activate it and the arm said no: all of it stays inactive.
            wait_until(
                lambda: 'refused (calibrated now)' in log.read_text() and
                crom_command('get', '/robot') == (0, 'inactive'),
                f'the {language} group to be inactive', [log])
            # Its members are not asked: the life cycle is the leader's.
            assert crom_command('set', '/arm', 'activate')[0] == 1
            assert crom_command('set', '/robot', 'activate') == (0, '/robot: inactive -> active')
            wait_until(
                lambda: len(lines_with(log, 'robot: cycle')) >= 2, f'the {language} robot to work', [log])
            assert crom_command('set', '/robot', 'shutdown') == (0, '/robot: active -> finalized')
            assert processes.by_tag[f'group-{language}'].wait(timeout=10) == 0
            members = [
                line.strip() for line in log.read_text().splitlines()
                if line.startswith(('base: ', 'arm: '))]
            assert members == [
                'base: configure', 'arm: configure',
                'base: activate', 'arm: activate', 'arm: not calibrated yet: refused (calibrated now)',
                'base: deactivate',
                'base: activate', 'arm: activate',
                'arm: shutdown', 'base: shutdown'], f'{language}: {members}'
            text = log.read_text()
            positions = [text.find(piece) for piece in (
                'robot: configure', 'Waiting to be activated', 'robot: cycle 1', 'Stopped: ')]
            assert all(p >= 0 for p in positions) and positions == sorted(positions), (
                f'{language}:\n{text}')
        finally:
            processes.stop()
            shutil.rmtree(shm, ignore_errors=True)


def test_a_cruise_in_every_language_takes_and_changes_its_parameters(processes):
    # A component with parameters, given a value when it starts and told others with
    # `crom param` while it runs: no daemon, no network.
    for language, suffix in speaking('parameters').items():
        shm = pathlib.Path(f'/dev/shm/crom-cruise-{os.getpid()}-{language}')
        shutil.rmtree(shm, ignore_errors=True)
        env = domain_env(shm, 34)
        cruise = [required('crom_examples', 'cruise' + suffix), '--ros-args', '-p']

        def crom_param(*arguments, env=env):
            done = subprocess.run(
                [required('bin', 'crom'), 'param', *arguments], env=env,
                capture_output=True, text=True, timeout=TIMEOUT)
            return done.returncode, (done.stdout + done.stderr).strip()

        try:
            tag = f'cruise-{language}'
            log = processes.start(tag, cruise + ['max_speed:=0.5'], env)
            wait_until(
                lambda: lines_with(log, 'Cruising at 0.5 m/s'),
                f'the {language} cruise to start at the speed it was given', [log])
            assert lines_with(log, '4 wheels, at most 0.5 m/s'), log.read_text()
            assert crom_param('list') == (0, '/cruise:\n  label\n  max_speed\n  wheels')
            assert crom_param('get', '/cruise', 'max_speed') == (0, '0.5')
            assert crom_param('get', '/cruise', 'label') == (0, 'Cruising')
            assert crom_param('describe', '/cruise', 'max_speed', 'wheels') == (
                0, 'max_speed: double, 0 to 2\n  How fast to go, in m/s\nwheels: integer, read only')

            assert crom_param('set', '/cruise', 'max_speed', '1.5') == (0, '/cruise: max_speed = 1.5')
            wait_until(
                lambda: lines_with(log, 'Cruising at 1.5 m/s'),
                f'the {language} cruise to go at the new speed', [log])
            assert len(lines_with(log, 'max_speed is now 1.5 m/s')) == 1, log.read_text()
            # What breaks what the component declared is refused before it reaches it.
            code, text = crom_param('set', '/cruise', 'max_speed', '9')
            assert code == 1 and text.endswith("must be between 0 and 2: 9 is not"), text
            code, text = crom_param('set', '/cruise', 'max_speed', 'fast')
            assert code == 1 and text.endswith('is of type double, not string'), text
            code, text = crom_param('set', '/cruise', 'wheels', '3')
            assert code == 1 and text.endswith('it is read only'), text
            assert crom_param('set', '/cruise', 'label', 'Rolling along')[0] == 0
            wait_until(
                lambda: lines_with(log, 'Rolling along at 1.5 m/s'),
                f'the {language} cruise to say its new label', [log])
            assert crom_param('get', '/cruise', 'max_speed') == (0, '1.5')
            assert len(lines_with(log, 'max_speed is now')) == 1, log.read_text()
            assert not lines_with(log, ' at 9 m/s'), log.read_text()
            # Ctrl-C ends it in order.
            assert processes.interrupt(tag) == 0
            assert lines_with(log, 'Stopped: '), log.read_text()
            code, text = crom_param('get', '/cruise', 'max_speed', '--timeout', '0.3')
            assert code == 1 and 'has no parameters' in text, text

            # A value given at the start that breaks the limits: it does not start.
            done = subprocess.run(
                cruise + ['max_speed:=9'], env=env, capture_output=True, text=True, timeout=TIMEOUT)
            assert done.returncode == 1, done.stdout + done.stderr
            assert 'must be between 0 and 2: 9 is not' in done.stderr, done.stderr
            assert 'Cycle' not in done.stdout, done.stdout

            # The same values from a file, as ROS 2 programs take them; then one more
            # on the command line, which is given later and wins.
            program = pathlib.Path(required('crom_examples', 'cruise' + suffix))
            file = program.parents[2] / 'share' / 'crom_examples' / 'params' / 'cruise.params.yaml'
            from_file = [str(program), '--ros-args', '--params-file', str(file)]
            log = processes.start(f'file-{language}', from_file + ['-p', 'wheels:=3'], env)
            wait_until(
                lambda: lines_with(log, 'Strolling at 0.75 m/s'),
                f'the {language} cruise to take its parameters from the file', [log])
            assert lines_with(log, '3 wheels, at most 0.75 m/s'), log.read_text()
            assert processes.interrupt(f'file-{language}') == 0
            # Told where its parameters are, it does not start without them.
            done = subprocess.run(
                from_file[:-1] + ['/nowhere/cruise.yaml'], env=env, capture_output=True, text=True,
                timeout=TIMEOUT)
            assert done.returncode == 1, done.stdout + done.stderr
            assert 'cannot read the file' in done.stderr, done.stderr
        finally:
            processes.stop()
            shutil.rmtree(shm, ignore_errors=True)


@pytest.mark.parametrize('server', ACTION_LANGUAGES)
def test_an_action_is_served_and_asked(processes, server):
    # The action of the ROS 2 tutorials, between CROM components: no daemon, no network.
    # The server of each language is asked by the client of every language.
    shm = pathlib.Path(f'/dev/shm/crom-action-{os.getpid()}')
    shutil.rmtree(shm, ignore_errors=True)
    env = domain_env(shm, 35)
    suffixes = ACTION_SUFFIXES
    languages = list(suffixes)
    clients = {
        name: [required('crom_examples', 'fibonacci_action_client' + suffixes[name])]
        for name in languages}

    def ask(*arguments, client=None):
        return subprocess.run(
            (client or clients['rust']) + [str(a) for a in arguments], env=env,
            capture_output=True, text=True, timeout=TIMEOUT)

    try:
        log = processes.start(
            'server', [required('crom_examples', 'fibonacci_action_server' + suffixes[server])],
            env)
        for other in languages[1:]:
            done = ask(4, client=clients[other])
            assert done.returncode == 0, done.stdout + done.stderr
            assert done.stdout.splitlines()[-1] == 'Result: 0 1 1 2 3 5', done.stdout
            done = ask(40, 3, client=clients[other])
            assert done.returncode == 0, done.stdout + done.stderr
            assert done.stdout.splitlines()[-1].startswith('Canceled, with: 0 1 1 2 3'), done.stdout
            done = ask(-1, client=clients[other])
            assert done.returncode == 1 and 'rejected' in done.stderr, done.stdout + done.stderr
        done = ask(6)
        assert done.returncode == 0, done.stdout + done.stderr
        lines = done.stdout.splitlines()
        assert lines[0] == 'Sending goal: order 6', done.stdout
        # One piece of news per number, each one number longer, and the result at the end.
        news = [line for line in lines if line.startswith('Feedback: ')]
        assert news == [
            'Feedback: ' + ' '.join(str(n) for n in [0, 1, 1, 2, 3, 5, 8, 13][:length])
            for length in range(3, 9)], done.stdout
        assert lines[-1] == 'Result: 0 1 1 2 3 5 8 13', done.stdout
        # A goal the server does not take.
        done = ask(-1)
        assert done.returncode == 1 and 'the server rejected the goal' in done.stderr, done.stderr
        # A long one, stopped after three pieces of news.
        done = ask(40, 3)
        assert done.returncode == 0, done.stdout + done.stderr
        lines = done.stdout.splitlines()
        assert 'Asking the server to stop' in lines, done.stdout
        assert lines[-1].startswith('Canceled, with: 0 1 1 2 3'), done.stdout
        assert len(lines[-1].split()) < 20, done.stdout
        # One after the other: the server is free again as soon as a goal ends.
        for n in (3, 4, 5):
            done = ask(n)
            assert done.returncode == 0, done.stdout + done.stderr
            assert len(done.stdout.splitlines()[-1].split()) == n + 3, done.stdout
        others = len(languages) - 1
        assert len(lines_with(log, 'Working on a goal')) == 5 + 2 * others, log.read_text()
        assert len(lines_with(log, 'Stopped after')) == 1 + others, log.read_text()
        assert len(lines_with(log, 'Goal reached')) == 4 + others, log.read_text()
        # The action is listed as one; what it is made of is not shown.
        crom = required('bin', 'crom')
        listed = subprocess.run(
            [crom, 'action', 'list', '-t'], env=env, capture_output=True, text=True, timeout=TIMEOUT)
        assert listed.stdout == '/fibonacci [example_interfaces/action/Fibonacci]\n', listed.stdout
        for what in ('service', 'topic'):
            shown = subprocess.run(
                [crom, what, 'list'], env=env, capture_output=True, text=True, timeout=TIMEOUT)
            assert '_action' not in shown.stdout and '_crom_' not in shown.stdout, shown.stdout
    finally:
        processes.stop()
        shutil.rmtree(shm, ignore_errors=True)


def where(log, frame='moon'):
    """Return the (x, y) a tf_listener printed, and whether each was a guess ahead."""
    found = []
    for line in lines_with(log, f'{frame} is at ('):
        x, y, _ = line.split('(')[1].split(')')[0].split(',')
        found.append((float(x), float(y), 'a little ahead' in line))
    return found


TF_SUFFIXES = speaking('tf')
TF_LANGUAGES = list(TF_SUFFIXES)


@pytest.mark.parametrize('teller', TF_LANGUAGES)
def test_transforms_are_told_and_asked(processes, teller):
    # A planet goes round the origin, a moon hangs from it: one component tells where
    # they are, and one in each language asks. No daemon, no network.
    shm = pathlib.Path(f'/dev/shm/crom-tf-{os.getpid()}')
    shutil.rmtree(shm, ignore_errors=True)
    env = domain_env(shm, 36)
    try:
        told = processes.start(
            'broadcaster', [required('crom_examples', 'tf_broadcaster' + TF_SUFFIXES[teller])], env)
        for language in TF_LANGUAGES:
            listener = required('crom_examples', 'tf_listener' + TF_SUFFIXES[language])
            log = processes.start(f'listener_{language}', [listener], env)
            wait_until(
                lambda: len(where(log)) >= 4, f'the {language} listener to find the moon',
                [log, told])
            seen = where(log)
            # The moon is half a metre from a planet that is two from the origin, and moves.
            for x, y, _ in seen:
                assert 1.4 < (x * x + y * y) ** 0.5 < 2.6, seen
            assert len({(x, y) for x, y, _ in seen}) == len(seen), seen
            # "Now" is ahead of the last transform told: an answer says that it is a guess.
            # When it is depends on how the two processes' cycles fall (under load the first
            # answers may come just in time): waited for, not demanded of the first ones.
            wait_until(
                lambda: any(ahead for _, _, ahead in where(log)),
                f'the {language} listener to say an answer is a guess', [log, told])
            # Frames that are not there: said, cycle after cycle, without waiting.
            other = processes.start(f'nowhere_{language}', [listener, 'world', 'nowhere'], env)
            wait_until(
                lambda: len(lines_with(
                    other, "not known yet: frame 'nowhere' does not exist")) >= 2,
                f'the {language} listener to say that a frame is missing', [other])
        # The topics of TF are topics like any other.
        topics = subprocess.run(
            [required('bin', 'crom'), 'topic', 'list', '-t'], env=env, capture_output=True,
            text=True, timeout=TIMEOUT)
        assert '/tf [tf2_msgs/msg/TFMessage]' in topics.stdout, topics.stdout
        assert '/tf_static [tf2_msgs/msg/TFMessage]' in topics.stdout, topics.stdout
    finally:
        processes.stop()
        shutil.rmtree(shm, ignore_errors=True)


def recorded(text, topic='/chatter'):
    """Return how many messages of a topic `crom bag` says there are."""
    for line in text.splitlines():
        words = line.replace('Topics:', '').split()
        if words and words[0] == topic:
            return int(words[-1])
    raise AssertionError(f'{topic} is not in:\n{text}')


def test_what_a_system_says_is_recorded_and_played_back(processes):
    # A talker is recorded for a while. Later, with the talker gone, the recording is
    # played to a listener, which hears what the talker said. No daemon, no network.
    shm = pathlib.Path(f'/dev/shm/crom-bag-{os.getpid()}')
    shutil.rmtree(shm, ignore_errors=True)
    env = domain_env(shm, 37)
    crom = required('bin', 'crom')
    file = str(processes.tmp_path / 'run.mcap')
    try:
        talker = processes.start('talker', [required('crom_examples', 'talker')], env)
        record = processes.start('record', [crom, 'bag', 'record', '-o', file, '/chatter'], env)
        wait_until(
            lambda: lines_with(record, 'Recording /chatter [example_interfaces/msg/String]'),
            'the recorder to find the topic', [record, talker])
        time.sleep(3.2)
        # Ctrl-C ends the recording in order: the file is closed, and it says what it holds.
        assert processes.interrupt('record') == 0, record.read_text()
        written = lines_with(record, 'messages of 1 topics written to')
        assert written, record.read_text()
        count = int(written[0].split()[0])
        assert 3 <= count <= 6, record.read_text()
        processes.kill('talker')

        info = subprocess.run(
            [crom, 'bag', 'info', file], env=env, capture_output=True, text=True, timeout=TIMEOUT)
        assert info.returncode == 0, info.stderr
        assert f'Messages:  {count}\n' in info.stdout, info.stdout
        assert recorded(info.stdout) == count
        assert 'Cut short' not in info.stdout

        # A recording is never written over.
        again = subprocess.run(
            [crom, 'bag', 'record', '-o', file, '/chatter', '--duration', '0.1'], env=env,
            capture_output=True, text=True, timeout=TIMEOUT)
        assert again.returncode != 0 and 'cannot write' in again.stderr, again

        listener = processes.start('listener', [required('crom_examples', 'listener')], env)
        time.sleep(0.5)
        began = time.monotonic()
        play = run_to_the_end([crom, 'bag', 'play', file], env, [listener])
        assert play.returncode == 0, play.stderr
        assert f'{count} messages of 1 topics played' in play.stdout, play.stdout
        # With the pace it was recorded at: one message per second.
        assert time.monotonic() - began >= count - 1.5
        wait_until(lambda: len(heard(listener)) >= count, 'the listener to hear it', [listener])
        said_then = [line.split('I heard: ')[1] for line in heard(listener)]
        assert len(said_then) == count, said_then
        numbers = [int(text.strip('[]').split(': ')[1]) for text in said_then]
        assert numbers == list(range(numbers[0], numbers[0] + count)), said_then
    finally:
        processes.stop()
        shutil.rmtree(shm, ignore_errors=True)


def clock_says(crom, env):
    done = subprocess.run([crom, 'clock'], env=env, capture_output=True, text=True, timeout=TIMEOUT)
    assert done.returncode == 0, done.stderr
    return done.stdout


def record_the_moon(processes, crom, env, file):
    """Record a planet and its moon going round for a while, and leave nothing running."""
    told = processes.start('broadcaster', [required('crom_examples', 'tf_broadcaster')], env)
    time.sleep(0.5)
    made = run_to_the_end([crom, 'bag', 'record', '-o', file, '-a', '--duration', '3'], env, [told])
    assert made.returncode == 0, made.stderr
    assert recorded(made.stdout, '/tf') >= 100 and recorded(made.stdout, '/tf_static') == 1, made.stdout
    processes.kill('broadcaster')


@pytest.mark.parametrize('language', TF_LANGUAGES)
def test_a_recording_played_with_its_clock_is_the_time_of_everybody(processes, language):
    # Transforms are recorded. Played back later with the clock, a component that asks
    # where the moon is "now" gets an answer: its now is the time of the recording.
    shm = pathlib.Path(f'/dev/shm/crom-clock-{os.getpid()}')
    shutil.rmtree(shm, ignore_errors=True)
    env = domain_env(shm, 38)
    crom = required('bin', 'crom')
    file = str(processes.tmp_path / 'moon.mcap')
    try:
        record_the_moon(processes, crom, env, file)
        assert clock_says(crom, env).startswith('Source: system\n')
        log = processes.start(
            'listener', [required('crom_examples', 'tf_listener' + TF_SUFFIXES[language])], env)
        time.sleep(0.5)
        play = processes.start('play', [crom, 'bag', 'play', file, '--clock'], env)
        wait_until(lambda: len(where(log)) >= 3, 'the listener to find the moon', [log, play])
        said_now = clock_says(crom, env)
        assert said_now.startswith('Source: replay\n') and 'Pace:   1 times' in said_now, said_now
        wait_until(lambda: lines_with(play, 'topics played'), 'the recording to end', [play])
        for x, y, _ in where(log):
            assert 1.4 < (x * x + y * y) ** 0.5 < 2.6, log.read_text()
        # When it ends, time is the one of the system again.
        assert clock_says(crom, env).startswith('Source: system\n')
        # Played without the clock, the transforms of then say nothing about now.
        found = len(where(log))
        again = run_to_the_end([crom, 'bag', 'play', file], env, [log])
        assert again.returncode == 0, again.stderr
        time.sleep(0.6)
        assert len(where(log)) == found, log.read_text()
        assert lines_with(log, 'would be a guess into the future'), log.read_text()
    finally:
        processes.stop()
        shutil.rmtree(shm, ignore_errors=True)


@pytest.mark.parametrize('language', TF_LANGUAGES)
def test_a_recording_played_in_lockstep_gives_the_same_every_time(processes, language):
    # Three seconds of transforms, played in lockstep as fast as the listener can follow:
    # it takes a fraction of the time, the listener misses nothing, and played again it
    # prints the same again, digit by digit.
    shm = pathlib.Path(f'/dev/shm/crom-lockstep-{os.getpid()}')
    shutil.rmtree(shm, ignore_errors=True)
    env = domain_env(shm, 39)
    crom = required('bin', 'crom')
    file = str(processes.tmp_path / 'moon.mcap')
    try:
        record_the_moon(processes, crom, env, file)
        log = processes.start(
            'listener', [required('crom_examples', 'tf_listener' + TF_SUFFIXES[language])], env)
        time.sleep(0.6)
        seen = []
        for _ in range(3):
            before = len(where(log))
            began = time.monotonic()
            play = run_to_the_end(
                [crom, 'bag', 'play', file, '--lockstep', '--rate', '1000', '--delay', '0'], env,
                [log])
            assert play.returncode == 0, play.stderr
            assert 'in lockstep with the components' in play.stdout, play.stdout
            # Three seconds of recording, two cycles per second of it, in much less.
            assert time.monotonic() - began < 2.0, play.stdout
            time.sleep(0.3)
            seen.append(where(log)[before:])
        assert 5 <= len(seen[0]) <= 7, log.read_text()
        for x, y, _ in seen[0]:
            assert 1.4 < (x * x + y * y) ** 0.5 < 2.6, log.read_text()
        assert seen[1] == seen[0] and seen[2] == seen[0], seen
        assert clock_says(crom, env).startswith('Source: system\n')
    finally:
        processes.stop()
        shutil.rmtree(shm, ignore_errors=True)


@pytest.mark.parametrize('server', SERVICE_LANGUAGES)
def test_a_service_is_served_and_asked(processes, server):
    # The service of the ROS 2 demos, between CROM components: no daemon, no network.
    shm = pathlib.Path(f'/dev/shm/crom-service-{os.getpid()}')
    shutil.rmtree(shm, ignore_errors=True)
    env = domain_env(shm, 33)
    clients = {
        name: [required('crom_examples', 'add_two_ints_client' + SERVICE_SUFFIXES[name])]
        for name in SERVICE_LANGUAGES}
    try:
        log = processes.start(
            'server', [required('crom_examples', 'add_two_ints_server' + SERVICE_SUFFIXES[server])], env)
        asked = 0
        for client in clients.values():
            # The last one wraps around, as the sum of two 64-bit numbers does.
            for a, b, total in ((2, 3, 5), (-7, 7, 0), (2**40, 1, 2**40 + 1), (2**63 - 1, 1, -2**63)):
                done = subprocess.run(
                    client + [str(a), str(b)], env=env, capture_output=True, text=True,
                    timeout=TIMEOUT)
                assert done.returncode == 0, done.stdout + done.stderr
                assert done.stdout.strip() == f'Result of add_two_ints: {total}', done.stdout
                asked += 1
        # Several clients at once, of every language: each one gets its own answer.
        several = [
            subprocess.Popen(
                clients[SERVICE_LANGUAGES[n % len(SERVICE_LANGUAGES)]] + [str(n), '1000'], env=env,
                stdout=subprocess.PIPE, text=True)
            for n in range(9)]
        for n, running in enumerate(several):
            out, _ = running.communicate(timeout=TIMEOUT)
            assert running.returncode == 0 and out.strip() == f'Result of add_two_ints: {n + 1000}', out
        asked += len(several)
        assert len(lines_with(log, 'Incoming request')) == asked, log.read_text()
        # The service is listed as one; the topics it is made of are not shown.
        listed = subprocess.run(
            [required('bin', 'crom'), 'service', 'list', '-t'], env=env, capture_output=True,
            text=True, timeout=TIMEOUT)
        assert listed.stdout == '/add_two_ints [example_interfaces/srv/AddTwoInts]\n', listed.stdout
        topics = subprocess.run(
            [required('bin', 'crom'), 'topic', 'list'], env=env, capture_output=True, text=True,
            timeout=TIMEOUT)
        assert '_crom_' not in topics.stdout, topics.stdout
    finally:
        processes.stop()
        shutil.rmtree(shm, ignore_errors=True)


def run_to_the_end(command, env, logs):
    """Run a program that ends by itself; if it does not, say what the others were doing."""
    try:
        return subprocess.run(command, env=env, capture_output=True, text=True, timeout=TIMEOUT)
    except subprocess.TimeoutExpired as late:
        details = '\n'.join(
            f'--- {log.name}\n{log.read_text(errors="replace")[-1500:]}' for log in logs)
        raise AssertionError(
            f'{command[0]} did not end in {TIMEOUT} s: {late.stdout} {late.stderr}\n{details}')


def said(done):
    """What a tool of ROS 2 printed, without what its Zenoh session says about itself."""
    lines = (done.stdout + done.stderr).splitlines()
    return '\n'.join(line for line in lines if 'zenoh::' not in line).strip()


def free_port():
    with socket.socket() as s:
        s.bind(('127.0.0.1', 0))
        return s.getsockname()[1]


@pytest.mark.skipif(
    executable('rmw_zenoh_cpp', 'rmw_zenohd') is None or executable('demo_nodes_cpp', 'talker') is None,
    reason='needs rmw_zenoh_cpp and demo_nodes_cpp')
def test_every_language_talks_with_ros_2_nodes(processes):
    port = free_port()
    shm = pathlib.Path(f'/dev/shm/crom-ros-{os.getpid()}')
    shutil.rmtree(shm, ignore_errors=True)
    env = domain_env(shm, 21)
    env.update(
        RMW_IMPLEMENTATION='rmw_zenoh_cpp', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
        CROM_ZENOH_ROUTER=f'tcp/127.0.0.1:{port}', ROS_LOG_DIR=str(processes.tmp_path / 'ros_log'))
    router_env = dict(env, ZENOH_CONFIG_OVERRIDE=(
        f'listen/endpoints=["tcp/127.0.0.1:{port}"];scouting/multicast/enabled=false'))
    env['ZENOH_CONFIG_OVERRIDE'] = (
        f'connect/endpoints=["tcp/127.0.0.1:{port}"];scouting/multicast/enabled=false')
    try:
        router = processes.start('router', [required('rmw_zenoh_cpp', 'rmw_zenohd')], router_env)
        time.sleep(2.0)
        cromd = processes.start('cromd', [required('crom', 'cromd')], env)
        time.sleep(0.5)

        # A ROS 2 talker is heard by the listener of every language at once.
        processes.start('ros_talker', [required('demo_nodes_cpp', 'talker')], env)
        logs = {
            language: processes.start(
                f'listener_{language}', [required('crom_examples', 'listener' + suffix)], env)
            for language, suffix in LANGUAGES.items()}
        for language, log in logs.items():
            wait_until(
                lambda log=log: len(heard(log)) >= 2,
                f'the {language} listener to hear the ROS 2 talker', [log, cromd, router])
        processes.stop()

        # And the talker of every language is heard by a ROS 2 listener. Nobody starts the
        # daemon here: the talker does, as the first component of its domain, and the
        # daemon leaves by itself once the talker is gone.
        auto = dict(env, CROM_AUTOSTART='1', CROM_CROMD=required('crom', 'cromd'), CROM_IDLE_EXIT='1')
        for language, suffix in LANGUAGES.items():
            shutil.rmtree(shm, ignore_errors=True)
            router = processes.start('router', [required('rmw_zenoh_cpp', 'rmw_zenohd')], router_env)
            time.sleep(2.0)
            ros_listener = processes.start(
                f'ros_listener_{language}', [required('demo_nodes_cpp', 'listener')], env)
            assert not daemon_running(shm)
            processes.start(f'talker_{language}', [required('crom_examples', 'talker' + suffix)], auto)
            wait_until(lambda: daemon_running(shm), f'the {language} talker to start the daemon')
            wait_until(
                lambda: len(heard(ros_listener)) >= 2,
                f'the ROS 2 listener to hear the {language} talker',
                [ros_listener, shm / '.cromd.log', router])
            processes.stop()
            wait_until(lambda: not daemon_running(shm), 'the daemon to leave with its last component')
    finally:
        processes.stop()
        # A daemon started on demand is not ours to kill: it leaves by itself.
        deadline = time.monotonic() + TIMEOUT
        while daemon_running(shm) and time.monotonic() < deadline:
            time.sleep(0.1)
        shutil.rmtree(shm, ignore_errors=True)


@pytest.mark.skipif(
    executable('rmw_zenoh_cpp', 'rmw_zenohd') is None or executable('demo_nodes_cpp', 'talker') is None,
    reason='needs rmw_zenoh_cpp and demo_nodes_cpp')
def test_a_remap_while_running_reaches_the_nodes_of_rclcpp(processes):
    # Hot remapping from outside, with rclcpp nodes on the other side: a talker of every
    # language moved to /chatter2, where a demo listener hears it; and a listener of every
    # language moved to /chatter2, where a demo talker publishes.
    port = free_port()
    shm = pathlib.Path(f'/dev/shm/crom-ros-remap-{os.getpid()}')
    shutil.rmtree(shm, ignore_errors=True)
    env = domain_env(shm, 26)
    env.update(
        RMW_IMPLEMENTATION='rmw_zenoh_cpp', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
        CROM_ZENOH_ROUTER=f'tcp/127.0.0.1:{port}', ROS_LOG_DIR=str(processes.tmp_path / 'ros_log'))
    router_env = dict(env, ZENOH_CONFIG_OVERRIDE=(
        f'listen/endpoints=["tcp/127.0.0.1:{port}"];scouting/multicast/enabled=false'))
    env['ZENOH_CONFIG_OVERRIDE'] = (
        f'connect/endpoints=["tcp/127.0.0.1:{port}"];scouting/multicast/enabled=false')
    try:
        router = processes.start('router', [required('rmw_zenoh_cpp', 'rmw_zenohd')], router_env)
        time.sleep(2.0)
        cromd = processes.start('cromd', [required('crom', 'cromd')], env)
        time.sleep(0.5)
        ros_listener = processes.start(
            'ros_listener', [required('demo_nodes_cpp', 'listener'), '--ros-args', '-r', 'chatter:=chatter2'], env)
        for language, suffix in {**LANGUAGES, **TYPESCRIPT}.items():
            # One writer of /chatter2 at a time, so that who is heard is who was moved.
            processes.start(f'talker_{language}', [required('crom_examples', 'talker' + suffix)], env)
            listener = processes.start(f'listener_{language}', [required('crom_examples', 'listener' + suffix)], env)
            wait_until(lambda: len(heard(listener)) >= 1, f'the {language} listener on /chatter', [listener])
            # The talker, to /chatter2: the demo listener hears it there.
            before = len(heard(ros_listener))
            done = crom_says(env, 'remap', '/talker', '/chatter:=/chatter2')
            assert done.returncode == 0, f'{language}: {done.stdout}{done.stderr}'
            wait_until(lambda: len(heard(ros_listener)) >= before + 2,
                       f'the demo listener to hear the {language} talker on /chatter2', [ros_listener, cromd, router])
            processes.kill(f'talker_{language}')
            # The listener, to /chatter2, where a demo talker of rclcpp is the only writer now.
            ros_talker = f'ros_talker_{language}'
            processes.start(
                ros_talker, [required('demo_nodes_cpp', 'talker'), '--ros-args', '-r', 'chatter:=chatter2'], env)
            done = crom_says(env, 'remap', '/listener', '/chatter:=/chatter2')
            assert done.returncode == 0, f'{language}: {done.stdout}{done.stderr}'
            before = len(heard(listener))
            wait_until(lambda: len(heard(listener)) >= before + 2,
                       f'the {language} listener to hear the demo talker on /chatter2', [listener, cromd])
            processes.kill(ros_talker)
            processes.kill(f'listener_{language}')
    finally:
        processes.stop()
        shutil.rmtree(shm, ignore_errors=True)


@pytest.mark.skipif(
    executable('rmw_zenoh_cpp', 'rmw_zenohd') is None or executable('demo_nodes_cpp', 'listener') is None,
    reason='needs rmw_zenoh_cpp and demo_nodes_cpp')
def test_a_local_topic_is_heard_here_and_never_by_ros_2(processes):
    # The local talker of every language, with a listener of this machine and a ROS 2 one
    # on the same topic: the first hears it, the second never does, though cromd is there.
    port = free_port()
    shm = pathlib.Path(f'/dev/shm/crom-local-{os.getpid()}')
    env = domain_env(shm, 22)
    env.update(
        RMW_IMPLEMENTATION='rmw_zenoh_cpp', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
        CROM_ZENOH_ROUTER=f'tcp/127.0.0.1:{port}', ROS_LOG_DIR=str(processes.tmp_path / 'ros_log'))
    router_env = dict(env, ZENOH_CONFIG_OVERRIDE=(
        f'listen/endpoints=["tcp/127.0.0.1:{port}"];scouting/multicast/enabled=false'))
    env['ZENOH_CONFIG_OVERRIDE'] = (
        f'connect/endpoints=["tcp/127.0.0.1:{port}"];scouting/multicast/enabled=false')
    try:
        for language, suffix in {**LANGUAGES, **TYPESCRIPT}.items():
            shutil.rmtree(shm, ignore_errors=True)
            router = processes.start('router', [required('rmw_zenoh_cpp', 'rmw_zenohd')], router_env)
            time.sleep(2.0)
            cromd = processes.start('cromd', [required('crom', 'cromd')], env)
            ros_listener = processes.start(
                f'ros_listener_{language}', [required('demo_nodes_cpp', 'listener')], env)
            here = processes.start(f'listener_{language}', [required('crom_examples', 'listener')], env)
            talker = processes.start(
                f'local_talker_{language}', [required('crom_examples', 'local_talker' + suffix)], env)
            wait_until(
                lambda: len(heard(here)) >= 3, f'a listener here to hear the {language} local talker',
                [here, talker, cromd])
            # Long enough for cromd to have bridged it, had it been allowed to.
            time.sleep(3.0)
            assert heard(ros_listener) == [], f'the {language} local talker was heard by ROS 2'
            assert '/chatter of /local_talker stays on this machine' in cromd.read_text(errors='replace')
            processes.stop()
    finally:
        processes.stop()
        shutil.rmtree(shm, ignore_errors=True)


@pytest.mark.skipif(
    executable('rmw_zenoh_cpp', 'rmw_zenohd') is None
    or executable('demo_nodes_cpp', 'add_two_ints_server') is None
    or executable('demo_nodes_cpp', 'add_two_ints_client') is None,
    reason='needs rmw_zenoh_cpp and demo_nodes_cpp')
def test_services_are_asked_and_served_across_ros_2(processes):
    port = free_port()
    shm = pathlib.Path(f'/dev/shm/crom-ros-service-{os.getpid()}')
    shutil.rmtree(shm, ignore_errors=True)
    env = domain_env(shm, 22)
    env.update(
        RMW_IMPLEMENTATION='rmw_zenoh_cpp', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
        CROM_ZENOH_ROUTER=f'tcp/127.0.0.1:{port}', ROS_LOG_DIR=str(processes.tmp_path / 'ros_log'))
    router_env = dict(env, ZENOH_CONFIG_OVERRIDE=(
        f'listen/endpoints=["tcp/127.0.0.1:{port}"];scouting/multicast/enabled=false'))
    env['ZENOH_CONFIG_OVERRIDE'] = (
        f'connect/endpoints=["tcp/127.0.0.1:{port}"];scouting/multicast/enabled=false')
    ros_client = [required('demo_nodes_cpp', 'add_two_ints_client')]
    try:
        router = processes.start('router', [required('rmw_zenoh_cpp', 'rmw_zenohd')], router_env)
        time.sleep(2.0)
        cromd = processes.start(
            'cromd', [required('crom', 'cromd')], dict(env, CROM_STATS_PERIOD='1'))
        time.sleep(0.5)

        # The server of every language answers a ROS 2 client, which asks for 2 + 3.
        for language in SERVICE_LANGUAGES:
            tag = f'server_{language}'
            server = processes.start(
                tag, [required('crom_examples', 'add_two_ints_server' + SERVICE_SUFFIXES[language])], env)
            for _ in range(2):
                done = run_to_the_end(ros_client, env, [server, cromd, router])
                heard_back = done.stdout + done.stderr
                assert 'Result of add_two_ints: 5' in heard_back, (
                    f'{language}: {heard_back}\n{server.read_text()}\n{cromd.read_text()}')
            assert len(lines_with(server, 'Incoming request')) == 2, server.read_text()
            # It leaves in order, and its service leaves with it before the next one comes.
            assert processes.interrupt(tag) == 0
            wait_until(
                lambda: not list(shm.glob('**/*_crom_reply*')),
                f'the service of the {language} server to be gone', [server, cromd])

        # And a ROS 2 server answers the client of every language.
        ros_server = processes.start(
            'ros_server', [required('demo_nodes_cpp', 'add_two_ints_server')], env)
        asked = 0
        for language in SERVICE_LANGUAGES:
            client = [required('crom_examples', 'add_two_ints_client' + SERVICE_SUFFIXES[language])]
            for a, b in ((20, 22), (-5, 3)):
                done = run_to_the_end(
                    client + [str(a), str(b)], env, [ros_server, cromd, router])
                assert done.returncode == 0, (
                    f'{language}: {done.stdout}{done.stderr}\n{ros_server.read_text()}\n'
                    f'{cromd.read_text()}')
                assert done.stdout.strip() == f'Result of add_two_ints: {a + b}', done.stdout
                asked += 1
        wait_until(
            lambda: len(lines_with(ros_server, 'Incoming request')) == asked,
            'the ROS 2 server to have served every request', [ros_server, cromd, router])
    finally:
        processes.stop()
        shutil.rmtree(shm, ignore_errors=True)


def has_ros2_lifecycle():
    prefixes = os.environ.get('AMENT_PREFIX_PATH', '').split(os.pathsep)
    return shutil.which('ros2') is not None and any(
        (pathlib.Path(prefix) / 'share' / 'ros2lifecycle').is_dir() for prefix in prefixes if prefix)


@pytest.mark.skipif(
    executable('rmw_zenoh_cpp', 'rmw_zenohd') is None or not has_ros2_lifecycle(),
    reason='needs rmw_zenoh_cpp and ros2 lifecycle')
def test_a_heater_in_every_language_is_driven_with_the_tools_of_ros_2(processes):
    # The same component, told what to do by `ros2 lifecycle`: it is a managed node of
    # ROS 2 for whoever looks from there.
    port = free_port()
    shm = pathlib.Path(f'/dev/shm/crom-ros-life-{os.getpid()}')
    shutil.rmtree(shm, ignore_errors=True)
    env = domain_env(shm, 23)
    env.update(
        RMW_IMPLEMENTATION='rmw_zenoh_cpp', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
        CROM_ZENOH_ROUTER=f'tcp/127.0.0.1:{port}', ROS_LOG_DIR=str(processes.tmp_path / 'ros_log'))
    router_env = dict(env, ZENOH_CONFIG_OVERRIDE=(
        f'listen/endpoints=["tcp/127.0.0.1:{port}"];scouting/multicast/enabled=false'))
    env['ZENOH_CONFIG_OVERRIDE'] = (
        f'connect/endpoints=["tcp/127.0.0.1:{port}"];scouting/multicast/enabled=false')
    try:
        router = processes.start('router', [required('rmw_zenoh_cpp', 'rmw_zenohd')], router_env)
        time.sleep(2.0)
        cromd = processes.start('cromd', [required('crom', 'cromd')], env)
        time.sleep(0.5)
        first = True
        for language, suffix in {**NOT_ADA_LANGUAGES, **TYPESCRIPT}.items():
            tag = f'heater-{language}'
            log = processes.start(tag, [required('crom_examples', 'heater' + suffix)], env)
            logs = [log, cromd, router]

            def ros2(*arguments, logs=logs):
                done = run_to_the_end(
                    [shutil.which('ros2'), 'lifecycle', *arguments, '--no-daemon'], env, logs)
                return said(done)

            wait_until(
                lambda: lines_with(log, 'Waiting to be configured'),
                f'the {language} heater to be there', logs)
            if first:
                # Listed among the managed nodes, with what it can do from where it is.
                wait_until(
                    lambda: '/heater' in ros2('nodes').split(), 'the heater among the nodes', logs)
                assert ros2('get', '/heater') == 'unconfigured [1]'
                listed = ros2('list', '/heater')
                assert '- configure [1]' in listed and '- shutdown [5]' in listed, listed
                assert 'activate' not in listed, listed
            wait_until(
                lambda: 'Transitioning successful' in ros2('set', '/heater', 'configure'),
                f'the {language} heater to be configured from ROS 2', logs)
            assert 'Transitioning successful' in ros2('set', '/heater', 'activate')
            wait_until(
                lambda: len(lines_with(log, 'degrees')) >= 4, f'the {language} heater to heat', logs)
            assert ros2('get', '/heater') == 'active [3]'
            if first:
                assert 'Transitioning successful' in ros2('set', '/heater', 'deactivate')
                # Its own code refuses to clean up while hot: ROS 2 is told, and it stays.
                assert 'Transitioning failed' in ros2('set', '/heater', 'cleanup')
                assert ros2('get', '/heater') == 'inactive [2]'
            assert 'Transitioning successful' in ros2('set', '/heater', 'shutdown')
            assert processes.by_tag[tag].wait(timeout=10) == 0
            assert lines_with(log, 'Shutting down'), log.read_text()
            wait_until(
                lambda: not list(shm.glob('**/*_crom_reply*')),
                f'the services of the {language} heater to be gone', logs)
            first = False
    finally:
        processes.stop()
        shutil.rmtree(shm, ignore_errors=True)


def has_ros2(package):
    prefixes = os.environ.get('AMENT_PREFIX_PATH', '').split(os.pathsep)
    return shutil.which('ros2') is not None and any(
        (pathlib.Path(prefix) / 'share' / package).is_dir() for prefix in prefixes if prefix)


@pytest.mark.skipif(
    executable('rmw_zenoh_cpp', 'rmw_zenohd') is None or not has_ros2('ros2param'),
    reason='needs rmw_zenoh_cpp and ros2 param')
def test_the_parameters_of_a_cruise_are_those_of_a_ros_2_node(processes):
    # The same component, asked and told by `ros2 param`.
    port = free_port()
    shm = pathlib.Path(f'/dev/shm/crom-ros-param-{os.getpid()}')
    shutil.rmtree(shm, ignore_errors=True)
    env = domain_env(shm, 24)
    env.update(
        RMW_IMPLEMENTATION='rmw_zenoh_cpp', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
        CROM_ZENOH_ROUTER=f'tcp/127.0.0.1:{port}', ROS_LOG_DIR=str(processes.tmp_path / 'ros_log'))
    router_env = dict(env, ZENOH_CONFIG_OVERRIDE=(
        f'listen/endpoints=["tcp/127.0.0.1:{port}"];scouting/multicast/enabled=false'))
    env['ZENOH_CONFIG_OVERRIDE'] = (
        f'connect/endpoints=["tcp/127.0.0.1:{port}"];scouting/multicast/enabled=false')
    try:
        router = processes.start('router', [required('rmw_zenoh_cpp', 'rmw_zenohd')], router_env)
        time.sleep(2.0)
        cromd = processes.start('cromd', [required('crom', 'cromd')], env)
        time.sleep(0.5)
        first = True
        for language, suffix in LANGUAGES.items():
            if language == 'ada' and 'parameters' not in ADA_HAS:
                continue
            tag = f'cruise-{language}'
            log = processes.start(
                tag, [required('crom_examples', 'cruise' + suffix), '--ros-args', '-p',
                      'max_speed:=0.5'], env)
            logs = [log, cromd, router]

            def ros2(*arguments, logs=logs):
                done = run_to_the_end(
                    [shutil.which('ros2'), 'param', *arguments, '--no-daemon'], env, logs)
                return said(done)

            wait_until(
                lambda: lines_with(log, 'Cruising at 0.5 m/s'),
                f'the {language} cruise to be there', logs)
            wait_until(
                lambda: ros2('get', '/cruise', 'max_speed') == 'Double value is: 0.5',
                f'ROS 2 to read a parameter of the {language} cruise', logs)
            if first:
                assert ros2('list') == '/cruise:\n  label\n  max_speed\n  wheels'
                described = ros2('describe', '/cruise', 'max_speed', 'wheels')
                for piece in (
                        'Type: double', 'Description: How fast to go, in m/s', 'Min value: 0.0',
                        'Max value: 2.0', 'Type: integer', 'Read only: true'):
                    assert piece in described, described
                dumped = ros2('dump', '/cruise')
                assert 'max_speed: 0.5' in dumped and 'wheels: 4' in dumped, dumped
            assert ros2('set', '/cruise', 'max_speed', '1.5') == 'Set parameter successful'
            wait_until(
                lambda: lines_with(log, 'Cruising at 1.5 m/s'),
                f'the {language} cruise to go at the speed ROS 2 told it', logs)
            refused = ros2('set', '/cruise', 'max_speed', '9.0')
            assert refused.startswith('Setting parameter failed') and 'between 0 and 2' in refused
            if first:
                assert 'read only' in ros2('set', '/cruise', 'wheels', '3')
                assert ros2('get', '/cruise', 'label') == 'String value is: Cruising'
            assert processes.interrupt(tag) == 0
            assert not lines_with(log, ' at 9 m/s'), log.read_text()
            wait_until(
                lambda: not list(shm.glob('**/*_crom_reply*')),
                f'the services of the {language} cruise to be gone', logs)
            first = False
    finally:
        processes.stop()
        shutil.rmtree(shm, ignore_errors=True)


def has_rclpy_actions():
    try:
        import example_interfaces.action  # noqa: F401
        import rclpy.action  # noqa: F401
    except ImportError:
        return False
    return True


@pytest.mark.skipif(
    executable('rmw_zenoh_cpp', 'rmw_zenohd') is None or not has_ros2('ros2action')
    or not has_rclpy_actions(),
    reason='needs rmw_zenoh_cpp, ros2 action and rclpy')
def test_actions_are_asked_and_served_across_ros_2(processes):
    port = free_port()
    shm = pathlib.Path(f'/dev/shm/crom-ros-action-{os.getpid()}')
    shutil.rmtree(shm, ignore_errors=True)
    env = domain_env(shm, 25)
    env.update(
        RMW_IMPLEMENTATION='rmw_zenoh_cpp', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
        CROM_ZENOH_ROUTER=f'tcp/127.0.0.1:{port}', ROS_LOG_DIR=str(processes.tmp_path / 'ros_log'))
    router_env = dict(env, ZENOH_CONFIG_OVERRIDE=(
        f'listen/endpoints=["tcp/127.0.0.1:{port}"];scouting/multicast/enabled=false'))
    env['ZENOH_CONFIG_OVERRIDE'] = (
        f'connect/endpoints=["tcp/127.0.0.1:{port}"];scouting/multicast/enabled=false')
    client = [required('crom_examples', 'fibonacci_action_client')]
    try:
        router = processes.start('router', [required('rmw_zenoh_cpp', 'rmw_zenohd')], router_env)
        time.sleep(2.0)
        cromd = processes.start('cromd', [required('crom', 'cromd')], env)
        time.sleep(0.5)

        # A CROM server, asked by the action client of the tools of ROS 2.
        server = processes.start(
            'server', [required('crom_examples', 'fibonacci_action_server')], env)
        logs = [server, cromd, router]

        def ros2(*arguments):
            return said(run_to_the_end([shutil.which('ros2'), 'action', *arguments], env, logs))

        # (Without the daemon of the tools of ROS 2: it would outlive the test.)
        wait_until(
            lambda: 'Action servers: 1' in ros2('info', '/fibonacci', '--no-daemon'),
            'ROS 2 to see the action server', logs)
        output = ros2(
            'send_goal', '/fibonacci', 'example_interfaces/action/Fibonacci', '{order: 4}',
            '--feedback')
        assert 'Goal accepted' in output and 'Goal finished with status: SUCCEEDED' in output, output
        # (How many pieces of news reach a client that just arrived depends on the machine.)
        assert 1 <= output.count('Feedback:') <= 4, output
        result = output[output.index('Result:'):]
        assert [int(line[2:]) for line in result.splitlines() if line.startswith('- ')] == [
            0, 1, 1, 2, 3, 5], output
        assert len(lines_with(server, 'Goal reached')) == 1, server.read_text()
        assert processes.interrupt('server') == 0
        wait_until(
            lambda: not list(shm.glob('**/*_crom_reply*')), 'the action to be gone', logs)

        # And a ROS 2 server, asked by a CROM client: a goal reached, and one stopped.
        ros_server = processes.start(
            'ros_server', [
                shutil.which('python3'),
                str(pathlib.Path(__file__).with_name('ros_fibonacci_server.py'))], env)
        logs = [ros_server, cromd, router]
        wait_until(lambda: lines_with(ros_server, 'Ready'), 'the ROS 2 action server', logs)
        done = run_to_the_end(client + ['6'], env, logs)
        assert done.returncode == 0, done.stdout + done.stderr + ros_server.read_text()
        lines = done.stdout.splitlines()
        assert lines[-1] == 'Result: 0 1 1 2 3 5 8 13', done.stdout
        assert len([line for line in lines if line.startswith('Feedback: ')]) >= 1, done.stdout
        done = run_to_the_end(client + ['200', '3'], env, logs)
        assert done.returncode == 0, done.stdout + done.stderr + ros_server.read_text()
        assert done.stdout.splitlines()[-1].startswith('Canceled, with: 0 1 1 2 3'), done.stdout
        wait_until(
            lambda: lines_with(ros_server, 'Goal canceled'), 'the ROS 2 server to stop', logs)
    finally:
        processes.stop()
        shutil.rmtree(shm, ignore_errors=True)


@pytest.mark.skipif(
    executable('rmw_zenoh_cpp', 'rmw_zenohd') is None or executable('tf2_ros', 'tf2_echo') is None
    or executable('tf2_ros', 'static_transform_publisher') is None,
    reason='needs rmw_zenoh_cpp and tf2_ros')
def test_transforms_are_shared_with_ros_2(processes):
    port = free_port()
    shm = pathlib.Path(f'/dev/shm/crom-ros-tf-{os.getpid()}')
    shutil.rmtree(shm, ignore_errors=True)
    env = domain_env(shm, 26)
    env.update(
        RMW_IMPLEMENTATION='rmw_zenoh_cpp', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
        CROM_ZENOH_ROUTER=f'tcp/127.0.0.1:{port}', ROS_LOG_DIR=str(processes.tmp_path / 'ros_log'))
    router_env = dict(env, ZENOH_CONFIG_OVERRIDE=(
        f'listen/endpoints=["tcp/127.0.0.1:{port}"];scouting/multicast/enabled=false'))
    env['ZENOH_CONFIG_OVERRIDE'] = (
        f'connect/endpoints=["tcp/127.0.0.1:{port}"];scouting/multicast/enabled=false')
    try:
        router = processes.start('router', [required('rmw_zenoh_cpp', 'rmw_zenohd')], router_env)
        time.sleep(2.0)
        # A ROS 2 node says, once and before anybody of CROM is there, where `world` is.
        static = processes.start('static', [
            required('tf2_ros', 'static_transform_publisher'), '--x', '10', '--frame-id', 'galaxy',
            '--child-frame-id', 'world'], env)
        time.sleep(1.5)
        cromd = processes.start('cromd', [required('crom', 'cromd')], env)
        time.sleep(0.5)
        told = processes.start('broadcaster', [required('crom_examples', 'tf_broadcaster')], env)

        # ROS 2 sees what the component tells, what moves and what does not.
        echo = processes.start('tf2_echo', [required('tf2_ros', 'tf2_echo'), 'world', 'moon'], env)
        wait_until(
            lambda: len(lines_with(echo, '- Translation: [')) >= 2,
            'tf2_echo to see the moon', [echo, told, cromd, router])
        x, y, z = (
            float(v) for v in lines_with(echo, '- Translation: [')[-1].split('[')[1].split(']')[0]
            .split(','))
        assert 1.4 < (x * x + y * y) ** 0.5 < 2.6 and abs(z) < 1e-6, echo.read_text()

        # And a component sees, through its own chain, what the ROS 2 node said before
        # it existed: the moon is ten metres further in `galaxy`.
        log = processes.start(
            'listener', [required('crom_examples', 'tf_listener'), 'galaxy', 'moon'], env)
        logs = [log, static, told, cromd, router]
        wait_until(lambda: len(where(log)) >= 3, 'the listener to find the moon in galaxy', logs)
        for x, y, _ in where(log):
            assert 1.4 < ((x - 10.0) ** 2 + y * y) ** 0.5 < 2.6, log.read_text()
    finally:
        processes.stop()
        shutil.rmtree(shm, ignore_errors=True)


@pytest.mark.skipif(
    executable('rmw_zenoh_cpp', 'rmw_zenohd') is None or not has_ros2('ros2bag')
    or not has_ros2('rosbag2_storage_mcap'),
    reason='needs rmw_zenoh_cpp and ros2 bag with MCAP')
def test_recordings_are_shared_with_ros_2(processes):
    port = free_port()
    shm = pathlib.Path(f'/dev/shm/crom-ros-bag-{os.getpid()}')
    shutil.rmtree(shm, ignore_errors=True)
    env = domain_env(shm, 27)
    env.update(
        RMW_IMPLEMENTATION='rmw_zenoh_cpp', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
        CROM_ZENOH_ROUTER=f'tcp/127.0.0.1:{port}', ROS_LOG_DIR=str(processes.tmp_path / 'ros_log'))
    router_env = dict(env, ZENOH_CONFIG_OVERRIDE=(
        f'listen/endpoints=["tcp/127.0.0.1:{port}"];scouting/multicast/enabled=false'))
    env['ZENOH_CONFIG_OVERRIDE'] = (
        f'connect/endpoints=["tcp/127.0.0.1:{port}"];scouting/multicast/enabled=false')
    crom = required('bin', 'crom')
    ours = str(processes.tmp_path / 'crom.mcap')
    theirs = processes.tmp_path / 'rosbag'
    try:
        router = processes.start('router', [required('rmw_zenoh_cpp', 'rmw_zenohd')], router_env)
        time.sleep(2.0)
        cromd = processes.start('cromd', [required('crom', 'cromd')], env)
        time.sleep(0.5)
        talker = processes.start('talker', [required('crom_examples', 'talker')], env)

        # The same system recorded by both, at the same time.
        rosbag = processes.start(
            'rosbag', ['ros2', 'bag', 'record', '-o', str(theirs), '--topics', '/chatter'], env)
        logs = [rosbag, talker, cromd, router]
        wait_until(
            lambda: lines_with(rosbag, 'All requested topics are subscribed'),
            'ros2 bag to subscribe', logs)
        made = run_to_the_end(
            [crom, 'bag', 'record', '-o', ours, '/chatter', '--duration', '3.5'], env, logs)
        assert made.returncode == 0, made.stderr
        assert processes.interrupt('rosbag', timeout=30.0) == 0, rosbag.read_text()
        processes.kill('talker')
        count = recorded(made.stdout)
        assert 3 <= count <= 6, made.stdout

        # ROS 2 reads what CROM recorded, and plays it to a component.
        info = run_to_the_end(['ros2', 'bag', 'info', ours], env, logs)
        assert (
            f'Topic: /chatter | Type: example_interfaces/msg/String | Count: {count} |'
            in said(info)), said(info)
        listener = processes.start('listener', [required('crom_examples', 'listener')], env)
        time.sleep(1.0)
        played = run_to_the_end(['ros2', 'bag', 'play', ours], env, logs + [listener])
        assert played.returncode == 0, said(played)
        wait_until(
            lambda: len(heard(listener)) >= count, 'the listener to hear what ROS 2 plays',
            logs + [listener])
        time.sleep(0.5)
        assert len(heard(listener)) == count, listener.read_text()
        processes.kill('listener')

        # CROM reads what ROS 2 recorded, and plays it to a node of ROS 2.
        file = sorted(theirs.glob('*.mcap'))[0]
        info = subprocess.run(
            [crom, 'bag', 'info', str(file)], env=env, capture_output=True, text=True,
            timeout=TIMEOUT)
        assert info.returncode == 0, info.stderr
        theirs_count = recorded(info.stdout)
        assert 3 <= theirs_count <= 8, info.stdout
        echo = processes.start('echo', [
            'ros2', 'topic', 'echo', '--no-daemon', '/chatter', 'example_interfaces/msg/String'],
            env)
        time.sleep(2.0)
        played = run_to_the_end([crom, 'bag', 'play', str(file), '--delay', '2'], env, logs + [echo])
        assert played.returncode == 0, played.stderr
        assert f'{theirs_count} messages of 1 topics played' in played.stdout, played.stdout
        wait_until(
            lambda: len(lines_with(echo, 'data: ')) >= theirs_count,
            'ros2 topic echo to print what CROM plays', logs + [echo])
        time.sleep(0.5)
        assert len(lines_with(echo, 'data: ')) == theirs_count, echo.read_text()
    finally:
        processes.stop()
        shutil.rmtree(shm, ignore_errors=True)


@pytest.mark.skipif(
    executable('rmw_zenoh_cpp', 'rmw_zenohd') is None or not has_ros2('ros2bag')
    or not has_ros2('rosbag2_storage_mcap') or not has_ros2('rosgraph_msgs'),
    reason='needs rmw_zenoh_cpp and ros2 bag with MCAP')
def test_the_clock_of_ros_2_is_the_clock_of_the_components(processes):
    # The daemon is told to follow /clock, as a node with use_sim_time does. ROS 2 plays
    # a recording with its clock, and a component lives in that time.
    port = free_port()
    shm = pathlib.Path(f'/dev/shm/crom-ros-clock-{os.getpid()}')
    shutil.rmtree(shm, ignore_errors=True)
    env = domain_env(shm, 28)
    crom = required('bin', 'crom')
    file = str(processes.tmp_path / 'moon.mcap')
    try:
        record_the_moon(processes, crom, env, file)
        env.update(
            RMW_IMPLEMENTATION='rmw_zenoh_cpp', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
            CROM_ZENOH_ROUTER=f'tcp/127.0.0.1:{port}',
            ROS_LOG_DIR=str(processes.tmp_path / 'ros_log'))
        router_env = dict(env, ZENOH_CONFIG_OVERRIDE=(
            f'listen/endpoints=["tcp/127.0.0.1:{port}"];scouting/multicast/enabled=false'))
        env['ZENOH_CONFIG_OVERRIDE'] = (
            f'connect/endpoints=["tcp/127.0.0.1:{port}"];scouting/multicast/enabled=false')
        router = processes.start('router', [required('rmw_zenoh_cpp', 'rmw_zenohd')], router_env)
        time.sleep(2.0)
        cromd = processes.start('cromd', [required('crom', 'cromd')], env)
        # Nobody publishes /clock yet: pinned to it, the clock waits for whoever will.
        wait_until(
            lambda: subprocess.run(
                [crom, 'clock', 'pin', 'sim'], env=env, capture_output=True, timeout=TIMEOUT
            ).returncode == 0, 'the daemon to be there', [cromd, router])
        wait_until(
            lambda: clock_says(crom, env).startswith('Source: sim\n'),
            'the daemon to take the clock', [cromd, router])
        # Until somebody says what time it is, it is zero, and it stands still.
        assert 'Now:    0.000000000\n' in clock_says(crom, env)
        log = processes.start('listener', [required('crom_examples', 'tf_listener')], env)
        time.sleep(1.0)
        logs = [log, cromd, router]
        played = run_to_the_end(['ros2', 'bag', 'play', file, '--clock'], env, logs)
        assert played.returncode == 0, said(played)
        wait_until(lambda: len(where(log)) >= 3, 'the listener to find the moon', logs)
        for x, y, _ in where(log):
            assert 1.4 < (x * x + y * y) ** 0.5 < 2.6, log.read_text()
        # The time of the recording, where ROS 2 left it; nobody is told it goes on.
        now = [line for line in clock_says(crom, env).splitlines() if line.startswith('Now:')]
        assert float(now[0].split()[1]) > 1.7e9, now
        steps = len(lines_with(log, 'Cycle '))
        time.sleep(1.2)
        assert len(lines_with(log, 'Cycle ')) == steps, 'a clock that stands still brings no cycles'
    finally:
        processes.stop()
        shutil.rmtree(shm, ignore_errors=True)


DESCRIBED = [
    'talker', 'listener', 'local_talker', 'checked_talker', 'guarded_listener', 'memory', 'relay', 'metronome', 'heater', 'group', 'cruise',
    'chain_pipeline', 'two_rates', 'chain_triggers', 'run_reconfigure', 'lookout', 'add_two_ints_server', 'add_two_ints_client',
    'fibonacci_action_server', 'fibonacci_action_client', 'tf_broadcaster', 'tf_listener', 'lockstep']


def test_every_example_describes_itself_the_same_in_every_language(tmp_path):
    # CROM_DESCRIBE: a program says what it declares, as YAML, runs no step, and ends.
    import yaml
    runs = {}
    for example in DESCRIBED:
        for language, suffix in LANGUAGES.items():
            path = executable('crom_examples', example + suffix)
            if path is None:
                assert language == 'ada', f'{example}{suffix} not found'
                continue
            shm = tmp_path / f'shm-{example}-{language}'
            env = domain_env(shm, 151)
            env['CROM_DESCRIBE'] = str(tmp_path / f'{example}-{language}.yaml')
            log = open(tmp_path / f'{example}-{language}.log', 'w')
            runs[(example, language)] = (subprocess.Popen(
                [path], env=env, stdout=log, stderr=subprocess.STDOUT,
                start_new_session=True), shm, log)
    descriptions = {}
    try:
        for (example, language), (process, shm, log) in runs.items():
            try:
                code = process.wait(timeout=TIMEOUT)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                raise AssertionError(f'{example} in {language} did not describe itself')
            log.close()
            output = (tmp_path / f'{example}-{language}.log').read_text(errors='replace')
            assert code == 0, f'{example} in {language}: {code}\n{output[-600:]}'
            # Its own domain only: the one it was given is untouched.
            assert not shm.exists() or not any(shm.iterdir()), f'{example} in {language}'
            text = (tmp_path / f'{example}-{language}.yaml').read_text()
            descriptions[(example, language)] = yaml.safe_load(text)
    finally:
        for process, _, log in runs.values():
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
            log.close()
    leftovers = [p.name for p in pathlib.Path('/dev/shm').glob('crom-describe-*')
                 if not pathlib.Path(f'/proc/{p.name.split("-")[2]}').exists()]
    assert not leftovers, leftovers

    # What runs each one is its own; all the rest, the same. But what the store takes: it
    # counts what each one opens inside (Ada, without services yet, opens no slots for the
    # services of the life cycle), and crom check takes it as each program says it.
    def without_memory(node):
        if isinstance(node, dict):
            return {key: without_memory(value) for key, value in node.items()
                    if key not in ('memory', 'bytes', 'bytes_most', 'bytes_realtime')}
        return node

    for key in descriptions:
        descriptions[key] = without_memory(descriptions[key])
    for (example, language), d in descriptions.items():
        program = d['crom__describe'].pop('program')
        if language == 'python':
            assert program.startswith('python'), (example, program)
        else:
            assert program == example + LANGUAGES[language], (example, language, program)
    for example in DESCRIBED:
        rust = descriptions[(example, 'rust')]
        assert rust['crom__describe']['version'] == 1
        for language in LANGUAGES:
            if (example, language) in descriptions:
                assert descriptions[(example, language)] == rust, (
                    f'{example} in {language}:\n{yaml.safe_dump(descriptions[(example, language)])}'
                    f'\nin rust:\n{yaml.safe_dump(rust)}')
    # What some of them say, to know it is right and not only the same.
    relay = descriptions[('relay', 'rust')]['/relay']['crom']
    assert relay['cycle'] == {'rate': 2.0, 'deadline': '500ms'}
    assert relay['inputs']['/chatter']['max_age'] == '2500ms'
    assert relay['inputs']['/chatter']['type'] == 'example_interfaces/msg/String'
    assert list(relay['outputs']) == ['/relay']
    assert sorted(descriptions[('group', 'rust')]) == ['/arm', '/base', '/robot', 'crom__describe']
    assert list(descriptions[('talker', 'rust')]['/talker']['crom']['outputs']) == ['/chatter']
    assert list(descriptions[('talker', 'rust')]['/talker']['crom']['cycles']) == ['talk']
    server = descriptions[('add_two_ints_server', 'rust')]['/add_two_ints_server']['crom']
    assert server['services']['/add_two_ints']['type'] == 'example_interfaces/srv/AddTwoInts'
    action = descriptions[('fibonacci_action_server', 'rust')]['/fibonacci_action_server']['crom']
    assert action['actions']['/fibonacci']['type'] == 'example_interfaces/action/Fibonacci'
    assert descriptions[('cruise', 'rust')]['/cruise']['ros__parameters']


SYSTEM = pathlib.Path(__file__).resolve().parent.parent / 'crom.system.yaml'


def crom_check(file, cwd):
    return subprocess.run(
        [required('bin', 'crom'), 'check', '--file', str(file)], cwd=cwd,
        capture_output=True, text=True, timeout=120)


@pytest.mark.skipif(shutil.which('ros2') is None, reason='the system runs its programs with ros2 run')
def test_the_examples_fit_together_as_a_system_and_a_broken_one_is_said(tmp_path):
    # crom check: every process says what it declares, and they are checked together.
    done = crom_check(SYSTEM, tmp_path)
    assert done.returncode == 0, done.stdout + done.stderr
    lines = done.stdout.splitlines()
    assert lines[0] == 'crom check: 4 components in 4 processes', done.stdout
    assert '    chain chatter_to_relay (/chatter \u2192 /relay \u2192 /relay): at most 1s (limit 1500ms)' in lines, (
        done.stdout)
    # What the slots of the machine take in the store (D-102).
    assert any(line.startswith('    memory of this_computer: ') for line in lines), done.stdout
    assert lines[-1] == 'fine: 0 errors, 0 warnings', done.stdout

    # Nobody writes what they read, two writers of one topic, Python in a chain.
    broken = SYSTEM.read_text()
    broken = broken.replace('      talker:\n        run: ros2 run crom_examples talker_cpp\n', '')
    broken = broken.replace('crom_examples relay\n', 'crom_examples relay_py\n')
    broken = broken.replace(
        '      cruise:\n',
        '      cruise2:\n        run: ros2 run crom_examples cruise_cpp --ros-args -r __node:=cruise2\n'
        '      cruise:\n')
    (tmp_path / 'params').mkdir()
    # And its parameter file with a value out of range and a mistake in a name (D-102).
    params = (SYSTEM.parent / 'params' / 'cruise.params.yaml').read_text()
    params = params.replace('max_speed: 0.75', 'max_speed: 9.0\n    max_sped: 0.75')
    (tmp_path / 'params' / 'cruise.params.yaml').write_text(params)
    (tmp_path / 'crom.system.yaml').write_text(broken)
    done = crom_check(tmp_path / 'crom.system.yaml', tmp_path)
    assert done.returncode == 1, done.stdout + done.stderr
    said = done.stdout
    assert said.startswith('crom check: 4 components in 4 processes\n'), said
    assert '! /listener, /relay read /chatter (example_interfaces/msg/String): nobody writes it' in said, said
    assert '! /cruise has 2 writers (/cruise, /cruise2): add it to multi: if that is meant' in said, said
    assert '/relay runs in Python' in said, said
    assert "! /cruise: parameter 'max_speed' must be between 0 and 2: 9 is not" in said, said
    assert '~ max_sped is given to /cruise (in params/cruise.params.yaml), which does not declare it (max_speed?)' in said, said
    assert said.endswith('4 errors, 1 warning\n'), said
    assert 'the system does not fit together' in done.stderr


def test_every_language_remaps_names_from_the_command_line_as_ros_2_does(tmp_path):
    # --ros-args -r from:=to: topics, services and actions; a rule that cannot be read stops it.
    import yaml
    cases = [
        ('listener', ['-r', 'chatter:=chater'], '/listener', 'inputs', '/chater'),
        ('talker', ['-r', 'listener:chatter:=/no', '-r', '/chatter:=/robot/chatter'], '/talker', 'outputs',
         '/robot/chatter'),
        ('add_two_ints_server', ['-r', 'add_two_ints:=/sum'], '/add_two_ints_server', 'services', '/sum'),
        ('fibonacci_action_server', ['-r', 'fibonacci:=/fib'], '/fibonacci_action_server', 'actions', '/fib'),
    ]
    for language, suffix in LANGUAGES.items():
        for example, rules, node, kind, name in cases:
            path = executable('crom_examples', example + suffix)
            if path is None:
                assert language == 'ada', f'{example}{suffix} not found'
                continue
            env = domain_env(tmp_path / f'shm-{example}-{language}', 152)
            env['CROM_DESCRIBE'] = '1'
            done = subprocess.run([path, '--ros-args', *rules], env=env, capture_output=True, text=True,
                                  timeout=TIMEOUT)
            assert done.returncode == 0, f'{example} in {language}: {done.stderr[-600:]}'
            text = done.stdout[done.stdout.index('# What this program declares'):]
            ports = yaml.safe_load(text)[node]['crom'][kind]
            assert list(ports) == [name], f'{example} in {language}: {ports}'
        # A rule that cannot be read: said, and the program does not run.
        path = required('crom_examples', 'talker' + suffix)
        env = domain_env(tmp_path / f'shm-bad-{language}', 152)
        done = subprocess.run([path, '--ros-args', '-r', 'chatter'], env=env, capture_output=True, text=True,
                              timeout=TIMEOUT)
        assert done.returncode != 0, f'{language}: {done.stdout[-300:]}'
        said = done.stdout + done.stderr
        # (A Rust main prints the error as Rust writes it for programmers.)
        assert 'chatter' in said and 'expected from:=to' in said, f'{language}: {said[-600:]}'


def test_a_switchboard_in_every_language_rewires_a_listener_while_it_runs(processes):
    # From outside, while they run: the listener reads /chatter, the talker writes
    # /chatter2; the switchboard points the listener at /chatter2 for a second, then back.
    for language, suffix in {**LANGUAGES, **TYPESCRIPT}.items():
        shm = pathlib.Path(f'/dev/shm/crom-switchboard-{os.getpid()}-{language}')
        shutil.rmtree(shm, ignore_errors=True)
        env = domain_env(shm, 153)
        try:
            log = processes.start(f'listener-{language}', [required('crom_examples', 'listener' + suffix)], env)
            talker = processes.start(
                f'talker-{language}',
                [required('crom_examples', 'talker' + suffix), '--ros-args', '-r', 'chatter:=/chatter2'], env)
            wait_until(lambda talker=talker: 'Hello World: 3' in talker.read_text(errors='replace'),
                       f'the {language} talker', [talker])
            assert heard(log) == [], f'{language}: the listener heard /chatter2 before the switch'
            done = subprocess.run(
                [required('crom_examples', 'switchboard' + suffix), '/listener', '/chatter', '/chatter2',
                 '/chatter'], env=env, capture_output=True, text=True, timeout=TIMEOUT)
            assert done.returncode == 0, f'{language}: {done.stdout}{done.stderr}'
            assert done.stdout.splitlines() == [
                '/listener: in /chatter -> /chatter',
                '/listener: /chatter /chatter -> /chatter2',
                '/listener: /chatter /chatter2 -> /chatter',
            ], f'{language}: {done.stdout}'
            during = len(heard(log))
            assert during >= 2, f'{language}: heard {during} while pointed at /chatter2'
            # Back on /chatter, where nobody writes: nothing more is heard.
            time.sleep(1.0)
            assert len(heard(log)) <= during + 1, f'{language}: still hearing /chatter2'
            # A component that is not there, or a port it does not have: said, and a failure.
            for words, part in [(['/ghost', '/chatter', '/x'], 'no component called /ghost'),
                                (['/listener', '/nothing', '/x'], '/listener has no port /nothing')]:
                failed = subprocess.run([required('crom_examples', 'switchboard' + suffix), *words], env=env,
                                        capture_output=True, text=True, timeout=TIMEOUT)
                assert failed.returncode == 1 and part in failed.stderr, f'{language}: {failed.stderr}'
        finally:
            processes.stop()
            shutil.rmtree(shm, ignore_errors=True)


def test_a_switchboard_in_every_language_moves_a_server_while_it_runs(processes):
    # A service moves as one, from outside: the switchboard points the server at /sum for a
    # while, a client asks there, and then the server goes back where it was declared.
    for language in SERVICE_LANGUAGES:
        suffix = SERVICE_SUFFIXES[language]
        shm = pathlib.Path(f'/dev/shm/crom-switchboard-srv-{os.getpid()}-{language}')
        shutil.rmtree(shm, ignore_errors=True)
        env = domain_env(shm, 157)
        client = [required('crom_examples', 'add_two_ints_client' + suffix)]
        try:
            processes.start(f'server-{language}', [required('crom_examples', 'add_two_ints_server' + suffix)], env)
            ready = subprocess.run(client, env=env, capture_output=True, text=True, timeout=TIMEOUT)
            assert ready.stdout.strip() == 'Result of add_two_ints: 5', f'{language}: {ready.stdout}{ready.stderr}'
            board = subprocess.Popen(
                [required('crom_examples', 'switchboard' + suffix), '/add_two_ints_server', '/add_two_ints',
                 '/sum', '/sum', '/sum'], env=env, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
            seen = [board.stdout.readline().rstrip('\n'), board.stdout.readline().rstrip('\n')]
            assert seen == ['/add_two_ints_server: server /add_two_ints -> /add_two_ints',
                            '/add_two_ints_server: /add_two_ints /add_two_ints -> /sum'], f'{language}: {seen}'
            # Served at /sum now: a client sent there is answered.
            moved = subprocess.run(client + ['20', '22', '--ros-args', '-r', 'add_two_ints:=/sum'], env=env,
                                   capture_output=True, text=True, timeout=TIMEOUT)
            assert moved.stdout.strip() == 'Result of add_two_ints: 42', f'{language}: {moved.stdout}{moved.stderr}'
            out, err = board.communicate(timeout=TIMEOUT)
            assert board.returncode == 0, f'{language}: {out}{err}'
            assert out.splitlines()[-1] == '/add_two_ints_server: /add_two_ints back to /add_two_ints', out
            # Back where it was declared.
            back = subprocess.run(client, env=env, capture_output=True, text=True, timeout=TIMEOUT)
            assert back.stdout.strip() == 'Result of add_two_ints: 5', f'{language}: {back.stdout}{back.stderr}'
        finally:
            processes.stop()
            shutil.rmtree(shm, ignore_errors=True)


def test_usage_watch_in_every_language_says_what_a_cycle_costs(processes):
    # D-154: what each machine, process and cycle costs, look after look: rates from the
    # second look, null (never zero) on the first.
    shm = pathlib.Path(f'/dev/shm/crom-usage-{os.getpid()}')
    shutil.rmtree(shm, ignore_errors=True)
    env = domain_env(shm, 169)
    try:
        lidar = processes.start('lidar', [required('crom_examples', 'rover'), 'lidar'], env)
        seen = lambda: '"/lidar"' in subprocess.run(  # noqa: E731
            [required('crom_examples', 'usage_watch'), '1'], env=env, capture_output=True, text=True,
            timeout=TIMEOUT).stdout
        wait_until(seen, 'the lidar to run', [lidar])
        for language, suffix in {**LANGUAGES, **TYPESCRIPT}.items():
            done = subprocess.run([required('crom_examples', 'usage_watch' + suffix), '2'], env=env,
                                  capture_output=True, text=True, timeout=TIMEOUT)
            assert done.returncode == 0, f'{language}: {done.stdout}{done.stderr}'
            lines = done.stdout.splitlines()
            assert len(lines) == 2 and all(line.startswith('{') for line in lines), f'{language}: {done.stdout!r}'
            first, second = (json.loads(line) for line in lines)
            assert first['version'] == 1 and first['machines'][0]['interval'] is None, f'{language}: {first}'
            here = second['machines'][0]
            assert here['local'] and here['interval'] > 0.5 and here['cores'], f'{language}: {here}'
            cycle = next(c for c in here['cycles'] if c['node'] == '/lidar')
            assert 2.0 < cycle['steps'] < 40.0, f'{language}: {cycle}'
            assert any('/lidar' in p['nodes'] and p['memory'] > 0 for p in here['processes']), f'{language}: {here}'
            refused = subprocess.run([required('crom_examples', 'usage_watch' + suffix), 'many'], env=env,
                                     capture_output=True, text=True, timeout=TIMEOUT)
            assert refused.returncode == 2 and 'usage' in refused.stderr, f'{language}: {refused.stderr}'
    finally:
        processes.stop()
        shutil.rmtree(shm, ignore_errors=True)


def test_a_console_in_every_language_manages_a_component_without_being_one(processes):
    # D-149: a tool that is not a component describes the parameters of a running one, takes
    # it through its life cycle, and the audit trail says it was done for its actor.
    shm = pathlib.Path(f'/dev/shm/crom-console-{os.getpid()}')
    shutil.rmtree(shm, ignore_errors=True)
    env = domain_env(shm, 159)
    try:
        robot = processes.start('robot', [required('crom_examples', 'run_reconfigure')], env)
        ready = lambda: subprocess.run([required('crom_examples', 'console'), '/robot'], env=env,  # noqa: E731
                                       capture_output=True, text=True, timeout=TIMEOUT).returncode == 0
        wait_until(ready, 'the robot to answer', [robot])
        for language, suffix in {**LANGUAGES, **TYPESCRIPT}.items():
            console = required('crom_examples', 'console' + suffix)
            mine = {**env, 'CROM_ACTOR': f'console:{language}'}
            for transition in ['deactivate', 'activate']:
                done = subprocess.run([console, '/robot', transition], env=mine, capture_output=True, text=True,
                                      timeout=TIMEOUT)
                assert done.returncode == 0, f'{language}: {done.stdout}{done.stderr}'
                described, said, audit = done.stdout.splitlines()
                assert '"node":"/robot"' in described and '"name":"rate"' in described, f'{language}: {described}'
                assert said == f'/robot {transition}: done', f'{language}: {said}'
                assert '"op":"transition"' in audit and f'"actor":"console:{language}"' in audit, f'{language}: {audit}'
            # A component that is not there: said, and a failure.
            failed = subprocess.run([console, '/ghost'], env=mine, capture_output=True, text=True, timeout=TIMEOUT)
            assert failed.returncode == 1 and '/ghost' in failed.stderr, f'{language}: {failed.stderr}'
    finally:
        processes.stop()
        shutil.rmtree(shm, ignore_errors=True)


@pytest.mark.skipif(executable('rmw_zenoh_cpp', 'rmw_zenohd') is None, reason='needs rmw_zenoh_cpp (its router)')
def test_crom_remap_rewires_running_components_of_every_language(processes):
    # The hot remapping of the command line (crom remap), on components of every language
    # while they run: the output of a talker, and an action server with all its parts; then
    # --reset puts them back where they were declared.
    for language, suffix in {**LANGUAGES, **TYPESCRIPT}.items():
        shm = pathlib.Path(f'/dev/shm/crom-remap-cli-{os.getpid()}-{language}')
        shutil.rmtree(shm, ignore_errors=True)
        env = domain_env(shm, 36)
        try:
            listener = processes.start(
                f'listener-{language}',
                [required('crom_examples', 'listener'), '--ros-args', '-r', 'chatter:=/chatter2'], env)
            processes.start(f'talker-{language}', [required('crom_examples', 'talker' + suffix)], env)
            wait_until(lambda: '/chatter' in crom_says(env, 'remap', '/talker').stdout,
                       f'the {language} talker to be seen', [listener])
            assert heard(listener) == [], f'{language}: heard before the remap'
            # Its output, to where the listener reads: heard there.
            done = crom_says(env, 'remap', '/talker', '/chatter:=/chatter2')
            assert done.returncode == 0, f'{language}: {done.stdout}{done.stderr}'
            wait_until(lambda: len(heard(listener)) >= 2, f'the {language} talker heard on /chatter2', [listener])
            # Back where it was declared: no longer heard there.
            done = crom_says(env, 'remap', '/talker', '--reset')
            assert done.returncode == 0, f'{language}: {done.stdout}{done.stderr}'
            time.sleep(1.5)
            before = len(heard(listener))
            time.sleep(2.5)
            assert len(heard(listener)) == before, f'{language}: still heard after --reset'
            if language not in ACTION_LANGUAGES:
                continue
            # An action server, while it serves: moved with all its parts, asked there.
            processes.start(
                f'server-{language}', [required('crom_examples', 'fibonacci_action_server' + suffix)], env)
            client = [required('crom_examples', 'fibonacci_action_client'), '4']
            ready = subprocess.run(client, env=env, capture_output=True, text=True, timeout=TIMEOUT)
            assert ready.stdout.splitlines()[-1] == 'Result: 0 1 1 2 3 5', f'{language}: {ready.stdout}{ready.stderr}'
            done = crom_says(env, 'remap', '/fibonacci_action_server', '/fibonacci:=/fib2')
            assert done.returncode == 0, f'{language}: {done.stdout}{done.stderr}'
            moved = subprocess.run(client + ['--ros-args', '-r', 'fibonacci:=/fib2'], env=env,
                                   capture_output=True, text=True, timeout=TIMEOUT)
            assert moved.stdout.splitlines()[-1] == 'Result: 0 1 1 2 3 5', f'{language}: {moved.stdout}{moved.stderr}'
            done = crom_says(env, 'remap', '/fibonacci_action_server', '--reset')
            assert done.returncode == 0, f'{language}: {done.stdout}{done.stderr}'
            back = subprocess.run(client, env=env, capture_output=True, text=True, timeout=TIMEOUT)
            assert back.stdout.splitlines()[-1] == 'Result: 0 1 1 2 3 5', f'{language}: {back.stdout}{back.stderr}'
        finally:
            processes.stop()
            shutil.rmtree(shm, ignore_errors=True)


def test_a_switchboard_in_every_language_rewires_a_listener_of_another_machine(processes):
    # Two machines: two shared memory directories, each with its cromd, joined by a router.
    # The listener and the talker run on B; the switchboard runs on A, unchanged.
    port = free_port()
    a, b = (pathlib.Path(f'/dev/shm/crom-rewire-{os.getpid()}-{m}') for m in 'ab')
    for d in (a, b):
        shutil.rmtree(d, ignore_errors=True)
    env_a, env_b = domain_env(a, 154), domain_env(b, 154)
    for env in (env_a, env_b):
        env.update(CROM_ZENOH_ROUTER=f'tcp/127.0.0.1:{port}', ROS_LOG_DIR=str(processes.tmp_path / 'ros_log'))
    router_env = dict(env_a, ZENOH_CONFIG_OVERRIDE=(
        f'listen/endpoints=["tcp/127.0.0.1:{port}"];scouting/multicast/enabled=false'))
    try:
        processes.start('router', [required('rmw_zenoh_cpp', 'rmw_zenohd')], router_env)
        time.sleep(2.0)
        for name, env in (('cromd-a', env_a), ('cromd-b', env_b)):
            processes.start(name, [required('crom', 'cromd')], env)
        log = processes.start('listener', [required('crom_examples', 'listener')], env_b)
        talker = processes.start(
            'talker', [required('crom_examples', 'talker'), '--ros-args', '-r', 'chatter:=/chatter2'], env_b)
        wait_until(lambda: 'Hello World: 3' in talker.read_text(errors='replace'), 'the talker', [talker])
        crom = required('bin', 'crom')
        # A sees B's listener: its daemon asks the other.
        wait_until(lambda: '/listener on ' in subprocess.run(
            [crom, 'remap'], env=env_a, capture_output=True, text=True, timeout=TIMEOUT).stdout,
            'A to see the listener of B', [log])
        for language, suffix in LANGUAGES.items():
            before = len(heard(log))
            done = subprocess.run(
                [required('crom_examples', 'switchboard' + suffix), '/listener', '/chatter', '/chatter2', '/chatter'],
                env=env_a, capture_output=True, text=True, timeout=TIMEOUT)
            assert done.returncode == 0, f'{language}: {done.stdout}{done.stderr}'
            assert done.stdout.splitlines() == [
                '/listener: in /chatter -> /chatter',
                '/listener: /chatter /chatter -> /chatter2',
                '/listener: /chatter /chatter2 -> /chatter',
            ], f'{language}: {done.stdout}'
            during = len(heard(log))
            assert during >= before + 2, f'{language}: heard {during - before} while pointed at /chatter2'
            time.sleep(1.0)
            assert len(heard(log)) <= during + 1, f'{language}: still hearing /chatter2'
        # A machine that is not there: said by the daemon.
        failed = subprocess.run([crom, 'remap', '/listener', '/chatter:=/x', '--machine', 'nowhere'],
                                env=env_a, capture_output=True, text=True, timeout=TIMEOUT)
        assert failed.returncode == 1 and 'no machine called nowhere in the domain' in failed.stderr, failed.stderr
    finally:
        processes.stop()
        for d in (a, b):
            shutil.rmtree(d, ignore_errors=True)


def test_a_sealed_system_runs_what_was_sealed_and_refuses_the_rest_in_every_language(processes, tmp_path):
    # The seal: the talker and the listener as they describe themselves, checked together.
    crom = required('bin', 'crom')
    for name in ('talker', 'listener'):
        env = domain_env(tmp_path / f'describe-{name}', 155)
        env['CROM_DESCRIBE'] = str(tmp_path / f'{name}.yaml')
        done = subprocess.run([required('crom_examples', name)], env=env, capture_output=True, text=True,
                              timeout=TIMEOUT)
        assert done.returncode == 0, done.stderr
    seal = tmp_path / 'crom.sealed.yaml'
    checked = subprocess.run([crom, 'check', '--seal', str(seal), str(tmp_path / 'talker.yaml'),
                              str(tmp_path / 'listener.yaml')], cwd=tmp_path, capture_output=True, text=True,
                             timeout=TIMEOUT)
    assert checked.returncode == 0, checked.stdout + checked.stderr
    assert 'sealed into' in checked.stdout, checked.stdout
    for language, suffix in LANGUAGES.items():
        shm = pathlib.Path(f'/dev/shm/crom-sealed-{os.getpid()}-{language}')
        shutil.rmtree(shm, ignore_errors=True)
        env = domain_env(shm, 155)
        try:
            sealed = subprocess.run([crom, 'seal', str(seal)], env=env, capture_output=True, text=True,
                                    timeout=TIMEOUT)
            assert sealed.returncode == 0, sealed.stderr
            # What was sealed runs.
            log = processes.start(f'listener-{language}', [required('crom_examples', 'listener' + suffix)], env)
            processes.start(f'talker-{language}', [required('crom_examples', 'talker' + suffix)], env)
            wait_until(lambda log=log: len(heard(log)) >= 2, f'the {language} listener to hear', [log])
            ps = subprocess.run([crom, 'ps'], env=env, capture_output=True, text=True, timeout=TIMEOUT)
            assert ps.stdout.startswith('sealed ') and ': complete' in ps.stdout.splitlines()[0], ps.stdout
            # What was not is refused, and says why.
            other = subprocess.run(
                [required('crom_examples', 'listener' + suffix), '--ros-args', '-r', 'chatter:=/chater'],
                env=env, capture_output=True, text=True, timeout=TIMEOUT)
            said = other.stdout + other.stderr
            assert other.returncode != 0, f'{language}: {said[-400:]}'
            assert 'sealed system' in said and '/chater' in said, f'{language}: {said[-600:]}'
            refused = subprocess.run([crom, 'seal'], env=env, capture_output=True, text=True, timeout=TIMEOUT)
            assert '/chater' in refused.stdout, refused.stdout
        finally:
            processes.stop()
            shutil.rmtree(shm, ignore_errors=True)


def speeds(log):
    return [float(line.split('speed ')[1].split(' ')[0]) for line in lines_with(log, 'Report ')]


@pytest.mark.skipif(
    executable('rmw_zenoh_cpp', 'rmw_zenohd') is None or not has_ros2('ros2topic'),
    reason='needs rmw_zenoh_cpp and ros2 topic')
@pytest.mark.parametrize('suffix', ['', '_py'])
def test_a_ros_2_node_with_a_real_time_loop_of_crom_in_the_same_program(processes, suffix):
    # rclcpp (rclpy) takes /cmd_vel, a 500 Hz activity of CROM drives the motor, rclcpp tells
    # /motor/velocity: ROS 2 tools on both ends, CROM in between, one process.
    port = free_port()
    shm = pathlib.Path(f'/dev/shm/crom-ros-mixed-{os.getpid()}{suffix}')
    shutil.rmtree(shm, ignore_errors=True)
    env = domain_env(shm, 25)
    env.update(
        RMW_IMPLEMENTATION='rmw_zenoh_cpp', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
        CROM_ZENOH_ROUTER=f'tcp/127.0.0.1:{port}', ROS_LOG_DIR=str(processes.tmp_path / 'ros_log'))
    router_env = dict(env, ZENOH_CONFIG_OVERRIDE=(
        f'listen/endpoints=["tcp/127.0.0.1:{port}"];scouting/multicast/enabled=false'))
    env['ZENOH_CONFIG_OVERRIDE'] = (
        f'connect/endpoints=["tcp/127.0.0.1:{port}"];scouting/multicast/enabled=false')
    try:
        router = processes.start('router', [required('rmw_zenoh_cpp', 'rmw_zenohd')], router_env)
        time.sleep(2.0)
        log = processes.start('mixed', [required('crom_examples', 'ros2_with_crom' + suffix)], env)
        logs = [log, router]
        # Nobody asks yet: stopped, and said why.
        wait_until(lambda: len(lines_with(log, 'braking')) >= 3, 'the motor to wait braked', logs)
        assert set(speeds(log)) == {0.0}, log.read_text()
        # What ROS 2 sees: the state of the motor, converted by crom::to_ros.
        echo = processes.start('echo', [
            shutil.which('ros2'), 'topic', 'echo', '/motor/velocity', '--field', 'twist.linear.x'], env)
        pub = processes.start('pub', [
            shutil.which('ros2'), 'topic', 'pub', '-r', '20', '/cmd_vel', 'geometry_msgs/msg/TwistStamped',
            '{twist: {linear: {x: 0.5}}}'], env)
        logs += [echo, pub]
        wait_until(lambda: 0.5 in speeds(log), 'the motor to reach what ROS 2 asked', logs)
        # Its activities are of the process (D-124): CROM sees it as the program, at work.
        state = subprocess.run([required('bin', 'crom'), 'lifecycle', 'get', '/ros2_with_crom' + suffix], env=env,
                               capture_output=True, text=True, timeout=TIMEOUT)
        assert state.stdout.strip() == 'active', state.stdout + state.stderr
        wait_until(lambda: '0.5' in echo.read_text().split(), 'ROS 2 to see the motor at 0.5', logs)
        # The ramp: never more than max_accel (2 m/s²) between two reports, 0.1 s apart.
        ramp = speeds(log)
        assert all(abs(b - a) <= 0.2 + 1e-9 for a, b in zip(ramp, ramp[1:])), ramp
        assert max(ramp) <= 0.5 + 1e-9, ramp
        # The teleop dies: its last order gets old, and the loop brakes to 0 by itself.
        processes.kill('pub')
        reached = len(speeds(log))
        wait_until(
            lambda: speeds(log)[-1] == 0.0 and len(speeds(log)) > reached,
            'the motor to brake on a stale order', logs)
        assert processes.interrupt('mixed') == 0
        stopped = lines_with(log, 'Stopped: ')
        assert stopped and int(stopped[0].split(' late, ')[1].split()[0]) >= 1, log.read_text()
    finally:
        processes.stop()
        shutil.rmtree(shm, ignore_errors=True)


def test_a_motor_loop_on_a_schedule_in_a_program_that_is_not_a_component():
    # Activities of the process: a 500 Hz loop takes the orders of a teleop that dies after
    # two seconds, reaches what it asks, and brakes by itself once its last order is old.
    for language, suffix in {**LANGUAGES, **TYPESCRIPT}.items():
        shm = pathlib.Path(f'/dev/shm/crom-motor-{os.getpid()}-{language}')
        shutil.rmtree(shm, ignore_errors=True)
        try:
            done = subprocess.run(
                [required('crom_examples', 'run_process' + suffix), '30'],
                env=domain_env(shm, 38), capture_output=True, text=True, timeout=TIMEOUT)
            what = f'{language}:\n{done.stdout}{done.stderr}'
            assert done.returncode == 0, what
            told = [float(line.split('speed ')[1].split()[0])
                    for line in done.stdout.splitlines() if line.startswith('Report ')]
            assert len(told) >= 25, what
            # Up to what was asked, never faster than 2 m/s² (0.2 m/s between two reports,
            # and something for a report that came late), and never past it.
            assert max(told) == 0.5, what
            assert all(abs(b - a) <= 0.3 for a, b in zip(told, told[1:])), what
            # The teleop went silent at 2 s: braked well before the end, at 3 s.
            assert told[-1] == 0.0, what
            stopped = [line for line in done.stdout.splitlines() if line.startswith('Stopped: ')]
            assert stopped and int(stopped[0].split()[1]) >= 1000, what
        finally:
            shutil.rmtree(shm, ignore_errors=True)


def test_a_camera_publishes_images_on_a_topic_of_declared_size():
    # 900 KiB images on a fixed topic: declared once, every frame fits.
    for suffix in ('', '_cpp', '_py', *TYPESCRIPT.values()):
        shm = pathlib.Path(f'/dev/shm/crom-camera-{os.getpid()}{suffix}')
        shutil.rmtree(shm, ignore_errors=True)
        try:
            done = subprocess.run(
                [required('crom_examples', 'camera' + suffix), '20'],
                env=domain_env(shm, 37), capture_output=True, text=True, timeout=TIMEOUT)
            what = f'{suffix}:\n{done.stdout}{done.stderr}'
            assert done.returncode == 0, what
            frames = [line for line in done.stdout.splitlines() if line.startswith('Frame ')]
            assert frames == ['Frame 10: 640x480 rgb8, 921600 bytes',
                              'Frame 20: 640x480 rgb8, 921600 bytes'], what
        finally:
            shutil.rmtree(shm, ignore_errors=True)


def test_a_component_with_the_message_types_of_ros_2_talks_to_the_others(processes):
    # ros_types_cpp reads and writes geometry_msgs::msg::TwistStamped of rosidl (A-22): the
    # topics are those of CROM's type of that name, so a program in another language reads
    # and writes them as ever.
    import crom
    shm = pathlib.Path(f'/dev/shm/crom-ros-types-{os.getpid()}')
    shutil.rmtree(shm, ignore_errors=True)
    env = domain_env(shm, 37)
    try:
        log = processes.start('limiter', [required('crom_examples', 'ros_types_cpp')], env)
        wait_until(lambda: lines_with(log, 'Limiting /cmd_vel to 0.5 m/s'), 'the limiter', [log])
        component = crom.Component('teleop', '/', domain_id=37, shm_dir=str(shm))
        TwistStamped = crom.message('geometry_msgs/msg/TwistStamped')
        orders = component.connect_out(TwistStamped, '/cmd_vel')
        limited = component.connect_in(TwistStamped, '/cmd_vel_limited')
        for asked, sent in ((2.0, 0.5), (0.25, 0.25), (-3.0, -0.5)):
            order = TwistStamped()
            order.header.frame_id = 'base_link'
            order.twist.linear.x = asked
            order.twist.angular.z = 0.75
            orders.set(order)
            wait_until(lambda: limited.updated(), f'the order {asked} limited', [log])
            got = limited.get()
            assert (got.twist.linear.x, got.twist.angular.z, got.header.frame_id) == (sent, 0.75, 'base_link')
        assert lines_with(log, 'Asked 2 m/s, sent 0.5 m/s'), log.read_text()
        component.close()
    finally:
        processes.stop()
        shutil.rmtree(shm, ignore_errors=True)



def test_a_tool_in_every_language_sees_the_domain_as_crom_does(processes):
    # look_around asks the core what crom topic list and crom ps say (D-125), as their --json.
    shm = pathlib.Path(f'/dev/shm/crom-look-{os.getpid()}')
    shutil.rmtree(shm, ignore_errors=True)
    env = domain_env(shm, 38)
    try:
        log = processes.start('talker', [required('crom_examples', 'talker')], env)
        wait_until(lambda: lines_with(log, 'Publishing'), 'the talker', [log])
        for language, suffix in {**LANGUAGES, **TYPESCRIPT}.items():
            done = subprocess.run(
                [required('crom_examples', 'look_around' + suffix)], env=env, capture_output=True, text=True,
                timeout=TIMEOUT)
            what = f'{language}:\n{done.stdout}{done.stderr}'
            assert done.returncode == 0, what
            assert '/chatter' in done.stdout and '/talker' in done.stdout, what
            assert 'std_msgs/msg/String' in done.stdout or 'example_interfaces/msg/String' in done.stdout, what
    finally:
        processes.stop()
        shutil.rmtree(shm, ignore_errors=True)



def test_a_step_sees_the_domain_without_waiting(processes):
    # lookout asks in a step and takes the answer in a later one (D-151).
    shm = pathlib.Path(f'/dev/shm/crom-lookout-{os.getpid()}')
    shutil.rmtree(shm, ignore_errors=True)
    env = domain_env(shm, 38)
    try:
        for language, suffix in {**LANGUAGES, **TYPESCRIPT}.items():
            tag = f'lookout-{language}'
            log = processes.start(tag, [required('crom_examples', 'lookout' + suffix)], env)
            talker = processes.start(f'talker-{language}', [required('crom_examples', 'talker')], env)
            wait_until(lambda: '/chatter' in log.read_text(errors='replace'), f'{language}: the topic', [log, talker])
            processes.interrupt(f'talker-{language}')
            before = len(log.read_text(errors='replace'))
            wait_until(lambda: len(log.read_text(errors='replace')) > before, f'{language}: it goes', [log])
            assert processes.interrupt(tag) == 0, log.read_text(errors='replace')
            assert 'not seen' not in log.read_text(errors='replace')
    finally:
        processes.stop()
        shutil.rmtree(shm, ignore_errors=True)


def test_ctrl_c_stops_a_talker_and_a_listener_in_order_in_every_language(processes):
    # D-129: their loops go on while crom::ok(); Ctrl-C ends them in order, with 0, and
    # nothing but what they say on the way.
    shm = pathlib.Path(f'/dev/shm/crom-ctrlc-{os.getpid()}')
    shutil.rmtree(shm, ignore_errors=True)
    env = domain_env(shm, 37)
    try:
        for language, suffix in {**LANGUAGES, **TYPESCRIPT}.items():
            talker = processes.start(f'talker-{language}', [required('crom_examples', 'talker' + suffix)], env)
            listener = processes.start(f'listener-{language}', [required('crom_examples', 'listener' + suffix)], env)
            wait_until(lambda: heard(listener), f'{language}: the listener hears', [talker, listener])
            for tag, log in ((f'listener-{language}', listener), (f'talker-{language}', talker)):
                status = processes.interrupt(tag)
                said = log.read_text(errors='replace')
                assert status == 0, f'{tag}: {status}\n{said}'
                for noise in ('Traceback', 'KeyboardInterrupt', 'terminate called', 'panicked'):
                    assert noise not in said, f'{tag}:\n{said}'
    finally:
        processes.stop()
        shutil.rmtree(shm, ignore_errors=True)


def test_every_language_pins_the_clock_of_the_domain(processes):
    # clock_pin pins the clock as crom clock pin does and takes the pin away (D-125): the
    # pin needs a daemon, started here.
    shm = pathlib.Path(f'/dev/shm/crom-clockpin-{os.getpid()}')
    shutil.rmtree(shm, ignore_errors=True)
    env = domain_env(shm, 39)
    try:
        cromd = processes.start('cromd', [required('crom', 'cromd')], env)
        wait_until(lambda: daemon_running(shm), 'the daemon', [cromd])
        for language, suffix in {**LANGUAGES, **TYPESCRIPT}.items():
            run = lambda *args: subprocess.run(  # noqa: E731
                [required('crom_examples', 'clock_pin' + suffix), *args], env=env, capture_output=True, text=True,
                timeout=TIMEOUT)
            done = run('gazebo small_house')
            what = f'{language}:\n{done.stdout}{done.stderr}'
            assert done.returncode == 0, what
            assert 'pinned to gazebo small_house' in done.stdout and 'unpinned: None' in done.stdout, what
            refused = run('gazebo 2w')
            said = refused.stderr
            assert refused.returncode == 1, f'{language}: {said}'
            assert said.startswith('clock_pin') and 'not the name of a world' in said, f'{language}: {said}'
            assert not (shm / '.cromd.clock_pin').exists(), language
    finally:
        processes.stop()
        shutil.rmtree(shm, ignore_errors=True)


def test_every_language_tells_the_installed_types_and_the_text_of_one():
    # type_info asks the core what is installed and the definition of a type (D-125).
    for language, suffix in {**LANGUAGES, **TYPESCRIPT}.items():
        done = subprocess.run(
            [required('crom_examples', 'type_info' + suffix), 'geometry_msgs/msg/PoseStamped'],
            capture_output=True, text=True, timeout=TIMEOUT)
        what = f'{language}:\n{done.stdout}{done.stderr}'
        assert done.returncode == 0, what
        assert 'installed' in done.stdout.splitlines()[0], what
        assert 'Pose pose' in done.stdout and 'MSG: geometry_msgs/Point' in done.stdout, what
        refused = subprocess.run(
            [required('crom_examples', 'type_info' + suffix), 'no_pkg/msg/Nothing'],
            capture_output=True, text=True, timeout=TIMEOUT)
        said = refused.stderr
        assert refused.returncode == 1, f'{language}: {said}'
        assert said.startswith('type_info') and 'not found' in said, f'{language}: {said}'


def test_a_relay_of_bytes_carries_any_type_as_it_came(processes):
    # raw_relay reads /chatter by the name of its type, as CDR bytes, and publishes them on
    # /chatter_raw untouched (D-94, D-125): in Python, Ada and TypeScript, the languages that got it.
    import crom
    for language, suffix in (('python', '_py'), ('ada', '_ada'), *TYPESCRIPT.items()):
        if language not in {**LANGUAGES, **TYPESCRIPT}:
            continue
        shm = pathlib.Path(f'/dev/shm/crom-raw-{os.getpid()}-{language}')
        shutil.rmtree(shm, ignore_errors=True)
        env = domain_env(shm, 39)
        try:
            talker = processes.start(f'talker-{language}', [required('crom_examples', 'talker')], env)
            relay = processes.start(f'relay-{language}', [required('crom_examples', 'raw_relay' + suffix)], env)
            wait_until(lambda: lines_with(relay, 'Relayed'), f'the {language} relay', [relay, talker])
            assert lines_with(relay, 'bytes of example_interfaces/msg/String'), relay.read_text()
            reader = crom.Component('raw_check', '/', domain_id=39, shm_dir=str(shm))
            raw = reader.connect_in(crom.message('example_interfaces/msg/String'), '/chatter_raw')
            wait_until(lambda: (m := raw.get()) is not None and m.data.startswith('Hello World'),
                       f'what the {language} relay sent', [relay])
            reader.close()
        finally:
            processes.stop()
            shutil.rmtree(shm, ignore_errors=True)


# ---- One execution model (D-161): the examples of it, in the languages that have them ----

D161_LANGUAGES = {name: suffix for name, suffix in LANGUAGES.items() if name in ('cpp', 'python', 'ada')}
# The examples of activities that every language has, Rust too.
D161_ALL = {name: suffix for name, suffix in LANGUAGES.items() if name in ('rust', 'cpp', 'python', 'ada')}


def test_an_activity_woken_by_a_trigger_of_its_component(processes):
    for language, suffix in D161_ALL.items():
        shm = pathlib.Path(f'/dev/shm/crom-trigger-between-{os.getpid()}-{language}')
        shutil.rmtree(shm, ignore_errors=True)
        try:
            done = subprocess.run(
                [required('crom_examples', 'run_trigger_between' + suffix), '8'], env=domain_env(shm, 43),
                capture_output=True, text=True, timeout=TIMEOUT)
            what = f'{language}:\n{done.stdout}{done.stderr}'
            assert done.returncode == 0, what
            assert [line for line in done.stdout.splitlines() if line.startswith('Plan ')] == [
                f'Plan {n}: a new path' for n in (2, 4, 6, 8)], what
            # Once for each raise, the last one maybe not yet when the planner ends the run.
            followed = [line for line in done.stdout.splitlines() if line.startswith('Follow: path ')]
            assert 3 <= len(followed) <= 4, what
        finally:
            shutil.rmtree(shm, ignore_errors=True)


def test_one_activity_runs_in_the_main_thread_and_the_other_in_a_thread_of_crom(processes):
    for language, suffix in D161_ALL.items():
        shm = pathlib.Path(f'/dev/shm/crom-calling-thread-{os.getpid()}-{language}')
        shutil.rmtree(shm, ignore_errors=True)
        try:
            done = subprocess.run(
                [required('crom_examples', 'run_calling_thread' + suffix), '30'], env=domain_env(shm, 44),
                capture_output=True, text=True, timeout=TIMEOUT)
            what = f'{language}:\n{done.stdout}{done.stderr}'
            assert done.returncode == 0, what
            draws = [line for line in done.stdout.splitlines() if line.startswith('Draw ')]
            assert draws == [f'Draw {n} in the main thread' for n in (10, 20, 30)], what
            records = [line for line in done.stdout.splitlines() if line.startswith('Record ')]
            assert records and all(line.endswith('in a thread of CROM') for line in records), what
        finally:
            shutil.rmtree(shm, ignore_errors=True)


def test_the_demos_talk_listen_on_messages_and_serve(processes):
    # The talker, the listener and the code on two topics woken by their data, and the server
    # woken by its requests (D-161), with the plain programs of Rust on the other side.
    for language, suffix in D161_LANGUAGES.items():
        shm = pathlib.Path(f'/dev/shm/crom-demos-{os.getpid()}-{language}')
        shutil.rmtree(shm, ignore_errors=True)
        env = domain_env(shm, 45)
        try:
            heard = processes.start(f'listener-{language}', [required('crom_examples', 'listener')], env)
            processes.start(f'talker-{language}', [required('crom_examples', 'talker' + suffix)], env)
            wait_until(lambda: lines_with(heard, 'Hello World: 2'), f'the {language} talker', [heard])
            # The listener woken by its data.
            woken = processes.start(
                f'listener-own-{language}', [required('crom_examples', 'listener' + suffix)], env)
            wait_until(lambda: lines_with(woken, 'I heard: [Hello World'), f'the {language} listener', [woken])
            # Two talkers on the two topics of the code woken by either.
            both = processes.start(
                f'on-messages-{language}', [required('crom_examples', 'on_messages' + suffix), '4'], env)
            for topic in ('left', 'right'):
                processes.start(
                    f'talker-{topic}-{language}',
                    [required('crom_examples', 'talker'), '--ros-args', '-r', f'/chatter:=/{topic}', '-r',
                     f'__node:=talker_{topic}'], env)
            wait_until(
                lambda: lines_with(both, 'I heard on /left') and lines_with(both, 'I heard on /right'),
                f'the {language} code on two topics', [both])
            # The server woken by its requests.
            processes.start(
                f'server-{language}', [required('crom_examples', 'add_two_ints_server' + suffix)], env)
            done = subprocess.run(
                [required('crom_examples', 'add_two_ints_client'), '2', '3'], env=env, capture_output=True,
                text=True, timeout=TIMEOUT)
            assert done.returncode == 0 and done.stdout.strip() == 'Result of add_two_ints: 5', \
                f'{language}: {done.stdout}{done.stderr}'
        finally:
            processes.stop()
            shutil.rmtree(shm, ignore_errors=True)

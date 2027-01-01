# Copyright (c) 2026 RobotWebTools Contributors. All rights reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0

"""Compare both rclnodejs generation modes with rclpy using real ROS messages."""

import argparse
import base64
import json
import os
from pathlib import Path
import random
import shutil
import subprocess
import sys
import tempfile

from ament_index_python import get_resource, get_resources
from rclpy.serialization import deserialize_message, serialize_message
from rosidl_parser.definition import (
    AbstractGenericString, AbstractNestedType, Array, BasicType, NamespacedType,
)
from rosidl_runtime_py.utilities import get_message


ROOT = Path(__file__).resolve().parents[2]
ADDON = Path('build/Release/rclnodejs.node')
MAX_SEQUENCE_SAMPLE = 8


def fields(message):
    return zip(message.get_fields_and_field_types(), message.SLOT_TYPES, strict=True)


def sample(field_type, index):
    """Use deterministic values, including integers outside JS's safe range."""
    if isinstance(field_type, AbstractNestedType):
        size = getattr(field_type, 'size', min(2, getattr(field_type, 'maximum_size', 2)))
        return [sample(field_type.value_type, index + i) for i in range(size)]
    if isinstance(field_type, NamespacedType):
        cls = get_message('/'.join(field_type.namespaced_name()))
        return populate(cls(), index)
    if isinstance(field_type, AbstractGenericString):
        return f't{index}'[:getattr(field_type, 'maximum_size', None)]
    if isinstance(field_type, BasicType):
        x = index % 9
        return {
            'boolean': index % 2 == 1,
            'octet': bytes([210 + x]),
            'int8': -20 - x,
            'uint8': 200 + x,
            'int16': -1050 - x,
            'uint16': 64000 + x,
            'int32': -125004 - x,
            'uint32': 3000000000 + x,
            'int64': -9007199254740993 - x,
            'uint64': 18446744073709551615 - x,
            'float': 1.125 + x,
            'double': -2.25 - x,
        }[field_type.typename]
    raise TypeError(f'Unsupported ROS field type: {field_type}')


def populate(message, index=1):
    for i, (name, field_type) in enumerate(fields(message)):
        setattr(message, name, sample(field_type, index + i))
    return message


def normalize(value, field_type=None):
    """Represent Python containers as JS plain values, tagging only 64-bit integers."""
    if isinstance(field_type, AbstractNestedType):
        return [normalize(item, field_type.value_type) for item in value]
    if hasattr(value, 'SLOT_TYPES'):
        return {name: normalize(getattr(value, name), t) for name, t in fields(value)}
    if isinstance(value, bytes):
        return int.from_bytes(value, 'little')
    if hasattr(value, 'item'):
        value = value.item()  # NumPy scalar
    if getattr(field_type, 'typename', None) in ('uint64', 'int64'):
        return {'$big': str(value)}
    return value


def message_names_by_mode():
    # get_message_interfaces() strips extensions, hiding IDL-only messages.
    names = {'standard': set(), 'idl': set()}
    for package in get_resources('rosidl_interfaces'):
        content, _ = get_resource('rosidl_interfaces', package)
        for entry in content.splitlines():
            path = Path(entry)
            # Match the generator's msg-common and msg-ros2 directories too.
            if path.parent.name.partition('-')[0] != 'msg' or '_' in path.stem:
                continue
            key = f'{package}/msg/{path.stem}'
            if path.suffix == '.msg':
                names['standard'].add(key)
            elif path.suffix == '.idl':
                names['idl'].add(key)
    for mode, keys in names.items():
        if not any(key.startswith('test_msgs/') for key in keys):
            raise RuntimeError(f'No test_msgs interfaces for {mode} generation')
    return names


def stateful_steps(message, key, seed):
    """Build a replayable trace with independent rclpy snapshots after each edit."""
    rng = random.Random(f'{seed}:{key}')

    def replacement(field_type, current):
        index = rng.randrange(1, 1000)
        value = sample(field_type, index)
        # Reassigning an identical value would hide shared storage in a copy.
        if normalize(value, field_type) == normalize(current, field_type):
            value = sample(field_type, index + 1)
        return value

    members = list(fields(message))
    rng.shuffle(members)
    seen = set()
    for name, field_type in members:
        # Exercise one field per shape, keeping large nested messages affordable.
        array = isinstance(field_type, AbstractNestedType)
        element = field_type.value_type if array else field_type
        shape = (type(field_type), getattr(element, 'typename', type(element)))
        if shape in seen:
            continue
        seen.add(shape)

        actions = ['assign']
        children = []
        bound = getattr(field_type, 'maximum_size', None)
        if array:
            actions.extend(['edit', 'reject'])
        elif isinstance(field_type, NamespacedType):
            children = [
                (n, t) for n, t in fields(getattr(message, name))
                if isinstance(t, (BasicType, AbstractGenericString))
            ]
            if children:
                actions.append('edit')
        rng.shuffle(actions)
        for op in actions:
            step = dict(op=op, field=name)
            if op == 'assign':
                setattr(message, name, replacement(field_type, getattr(message, name)))
            elif op == 'edit' and array:
                values = getattr(message, name)
                slot = rng.randrange(len(values))
                values[slot] = replacement(element, values[slot])
                step['slot'] = slot
            elif op == 'edit':
                child, child_type = rng.choice(children)
                nested = getattr(message, name)
                setattr(nested, child, replacement(child_type, getattr(nested, child)))
                step['slot'] = child
            elif op == 'reject':
                # Use ROS bounds, not the generated JS schema, as the oracle.
                if isinstance(field_type, Array):
                    step['invalidLength'] = 0
                elif bound and bound <= MAX_SEQUENCE_SAMPLE:
                    step['invalidLength'] = bound + 1
            yield dict(**step, expected=normalize(message))

        if array and not isinstance(field_type, Array):
            peak = min(bound, MAX_SEQUENCE_SAMPLE) if bound else rng.randint(3, MAX_SEQUENCE_SAMPLE)
            for size in (0, peak, 1 if peak > 1 else 0):
                values = [sample(element, rng.randrange(1, 1000)) for _ in range(size)]
                setattr(message, name, values)
                yield dict(op='resize', field=name, expected=normalize(message))


def fixtures(names, seed):
    for key in names:
        cls = get_message(key)
        for case in ('default', 'sample'):
            message = cls() if case == 'default' else populate(cls())
            wire = serialize_message(message)
            plain = normalize(message)
            if normalize(deserialize_message(wire, cls)) != plain:
                raise ValueError(f'rclpy reference did not round-trip: {key} {case}')
            fixture = dict(key=key, case=case, plain=plain, wire=base64.b64encode(wire).decode())
            if case == 'sample':
                fixture['steps'] = list(stateful_steps(message, key, seed))
            yield fixture


def first_difference(expected, actual, path=''):
    if isinstance(expected, dict) and isinstance(actual, dict):
        for name in sorted(expected.keys() | actual.keys()):
            child = f'{path}.{name}'
            if name not in expected or name not in actual:
                return child + (' (extra)' if name not in expected else ' (missing)')
            diff = first_difference(expected[name], actual[name], child)
            if diff:
                return diff
    elif isinstance(expected, list) and isinstance(actual, list):
        if len(expected) != len(actual):
            return f'{path}.length: {len(expected)} -> {len(actual)}'
        for i, (x, y) in enumerate(zip(expected, actual)):
            diff = first_difference(x, y, f'{path}[{i}]')
            if diff:
                return diff
    elif expected != actual or isinstance(expected, bool) != isinstance(actual, bool):
        return f'{path}: {str(expected)[:80]} -> {str(actual)[:80]}'
    return None


def compare_result(expected, result, cls=None):
    if 'error' in result:
        return result['error']
    observed = result['result']
    if cls is not None:
        try:
            observed = normalize(deserialize_message(base64.b64decode(observed), cls))
        except (RuntimeError, ValueError, TypeError) as error:
            return f'rclpy could not decode the JS result: {error}'
    return first_difference(expected, observed)


def check_steps(report, case, results, cls, seed):
    trace = []
    for step, result in zip(case['steps'], results, strict=True):
        field = step['field']
        action = f"{step['op']} {field}"
        if 'slot' in step:
            action += f"[{step['slot']}]"
        elif 'invalidLength' in step:
            action += f"({step['invalidLength']})"
        elif step['op'] == 'resize':
            action += f"({len(step['expected'][field])})"
        trace.append(action)
        report['total'] += 1
        diff = compare_result(step['expected'], result, cls)
        if diff is not None:
            label = f"seed={seed} " + ' -> '.join(trace)
            report['failures'].append([case['key'], label, diff])
            break
        report['passed'] += 1


def run(cases, mode, seed):
    # The generator writes relative to its package root. Isolate both its output
    # and Node's module cache without replacing the developer's generated files.
    with tempfile.TemporaryDirectory(prefix='rclnodejs-rosidl-') as temp:
        work = Path(temp)
        for name in ('lib', 'rosidl_gen', 'rosidl_parser', 'rostsd_gen', 'third_party'):
            shutil.copytree(ROOT / name, work / name)
        worker = Path('test/rosidl/wrappers.js')
        for name in ('index.js', 'package.json', ADDON, worker):
            (work / name).parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(ROOT / name, work / name)
        (work / 'node_modules').symlink_to(ROOT / 'node_modules', target_is_directory=True)
        args = ['node', '--expose-gc', worker] + (['--idl'] if mode == 'idl' else [])
        result = subprocess.run(
            args, cwd=work, input=json.dumps(cases), text=True,
            stdout=subprocess.PIPE, check=True, timeout=300,
        )
        report = json.loads(result.stdout)

    checks = ('python_to_js_plain', 'js_to_python', 'via_js_plain_to_python')
    failures = {name: [] for name in checks}
    stateful = dict(total=0, passed=0, failures=[])
    for case, output in zip(cases, report.pop('records'), strict=True):
        cls = get_message(case['key'])
        for name in checks:
            wire_type = None if name == 'python_to_js_plain' else cls
            diff = compare_result(case['plain'], output[name], wire_type)
            if diff is not None:
                failures[name].append([case['key'], case['case'], diff])
        if case.get('steps'):
            check_steps(stateful, case, output['steps'], cls, seed)
    for name, errors in failures.items():
        report[name] = dict(total=len(cases), passed=len(cases) - len(errors), failures=errors)
    if not stateful['total']:
        raise RuntimeError(f'No stateful checks for {mode} generation')
    report['stateful'] = stateful
    return report


def print_report(report):
    def show(name, label):
        check = report[name]
        print(f"    {label:<42} {check['passed']}/{check['total']}")
        for failure in check['failures']:
            print('      FAILED: ' + ' | '.join(failure))

    print(f"  Generated message wrappers: {report['plain']['total']}")
    print('  Wrapper checks (passed/total)')
    show('plain', 'Reconstruction from a plain object')
    show('copy', 'Copy construction')
    show('fixed', 'Fixed-size primitive array fields')
    print('  Cross-language checks (default and populated samples per type)')
    show('python_to_js_plain', 'Python -> JS plain object')
    show('js_to_python', 'JS -> Python')
    show('via_js_plain_to_python', 'Python -> JS -> plain object -> Python')
    print('  Stateful checks')
    show('stateful', 'State transitions')
    passed = sum(check['passed'] for check in report.values())
    total = sum(check['total'] for check in report.values())
    print(f'  Total checks passed: {passed}/{total}\n')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--json', action='store_true', help='Print the full JSON report')
    parser.add_argument('--seed', type=int, default=1726,
                        help='Seed for stateful checks (default: %(default)s). Use the CI seed to replay a run.')
    args = parser.parse_args()
    if not (ROOT / ADDON).is_file():
        parser.error('Build the Release addon with npm install before running this check')
    by_mode = message_names_by_mode()
    names = sorted(by_mode['standard'] | by_mode['idl'])
    cases = list(fixtures(names, args.seed))
    reports = {}
    for mode, selected in by_mode.items():
        if not args.json:
            source = 'Standard (.msg)' if mode == 'standard' else 'Direct IDL (.idl)'
            print(f'{source} generation (seed={args.seed})', flush=True)
            print(f'  ROS message types: {len(selected)}', flush=True)
        reports[mode] = run([case for case in cases if case['key'] in selected], mode, args.seed)
        if not args.json:
            print_report(reports[mode])
    if args.json:
        print(json.dumps(dict(ros=os.environ['ROS_DISTRO'], seed=args.seed,
                              messages=names, modes=reports), indent=2))
    return int(any(check['failures'] for report in reports.values() for check in report.values()))


if __name__ == '__main__':
    sys.exit(main())

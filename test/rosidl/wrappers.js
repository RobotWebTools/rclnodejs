// Copyright (c) 2026 RobotWebTools Contributors. All rights reserved.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0

import assert from 'node:assert/strict';
import fs from 'node:fs';
import { createRequire } from 'node:module';
import path from 'node:path';
import generator from '../../rosidl_gen/index.cjs';

const require = createRequire(import.meta.url);

function check(report, label, verify) {
  report.total++;
  try {
    verify();
    report.passed++;
  } catch (err) {
    report.failures.push([label, String(err)]);
  }
}

function checkWrappers() {
  const plain = { total: 0, passed: 0, failures: [] };
  const copy = { total: 0, passed: 0, failures: [] };
  const fixed = { total: 0, passed: 0, failures: [] };
  const dir = generator.generatedRoot;
  for (const file of fs.readdirSync(dir, { recursive: true }).sort()) {
    if (!file.endsWith('.js')) continue;
    const Message = require(path.join(dir, file));
    if (typeof Message !== 'function' || !Message.ROSMessageDef) continue;
    const msg = new Message();
    for (const { type, name } of Message.ROSMessageDef.fields) {
      if (type.isPrimitiveType && type.isFixedSizeArray) {
        check(fixed, `${file}:${name}`, () =>
          assert.equal(msg[name].length, type.arraySize)
        );
      }
    }
    const obj = msg.toPlainObject();
    check(plain, file, () =>
      assert.deepEqual(new Message(obj).toPlainObject(), obj)
    );
    check(copy, file, () =>
      assert.deepEqual(new Message(msg).toPlainObject(), obj)
    );
  }
  assert.ok(plain.total > 0, 'No generated message wrappers');
  assert.ok(fixed.total > 0, 'No fixed-size primitive arrays');
  return { plain, copy, fixed };
}

function capture(fn) {
  try {
    return { result: fn() };
  } catch (err) {
    return { error: String(err) };
  }
}

function applyStep(message, { op, field, slot, expected, invalidLength }) {
  const value = structuredClone(expected[field]);
  if (op === 'assign') {
    message[field] = value;
    return;
  }

  const current = message[field];
  const Element = current.classType?.elementType;
  const items = Element ? current.data : current;
  if (op === 'edit') {
    items[slot] = Element ? new Element(value[slot]) : value[slot];
  } else if (op === 'resize') {
    if (ArrayBuffer.isView(items)) {
      message[field] = value;
    } else {
      items.length = 0;
      for (const item of value) items.push(Element ? new Element(item) : item);
    }
  } else if (op === 'reject') {
    if (invalidLength !== undefined) {
      const invalid = Array(invalidLength).fill(value[0]);
      assert.throws(() => (message[field] = invalid), RangeError);
    } else {
      const nested = Element?.ROSMessageDef.fields.find(
        ({ type }) => !type.isPrimitiveType && !type.isArray
      );
      // Fail inside a later element, after earlier elements have been converted.
      value[value.length - 1] = nested
        ? { [nested.name]: new message.constructor() }
        : Element
          ? null
          : {};
      assert.throws(() => (message[field] = value), TypeError);
    }
  } else {
    throw new Error(`Unknown operation: ${op}`);
  }
}

function checkSequence(ros, Message, { plain, wire, steps }, retired) {
  let message;
  let previous = plain;
  const results = [];
  for (const step of steps) {
    const result = capture(() => {
      message ??= ros.deserializeMessage(Buffer.from(wire, 'base64'), Message);
      const copy = new Message(message);
      const current = message[step.field];
      if (
        step.op === 'resize' &&
        current.constructor.isROSArray &&
        current.size
      ) {
        retired.push({
          owner: current,
          buffer: new WeakRef(current._refArray.buffer),
          results,
          index: results.length,
        });
      }
      applyStep(message, step);
      assert.deepEqual(
        copy.toPlainObject(false),
        previous,
        'Copy changed with source'
      );
      assert.deepEqual(
        message.toPlainObject(false),
        step.expected,
        'Unexpected state after edit'
      );
      const buffer = ros.serializeMessage(message, Message);
      const decoded = ros.deserializeMessage(buffer, Message);
      assert.deepEqual(
        decoded.toPlainObject(false),
        step.expected,
        'Round trip changed the message'
      );
      const borrowed = Message.createFromRefObject(decoded.refObject);
      assert.deepEqual(
        borrowed.toPlainObject(false),
        step.expected,
        'Stale native representation'
      );
      const repeated = ros.serializeMessage(message, Message);
      assert.deepEqual(
        message.toPlainObject(false),
        step.expected,
        'Serialization changed the message'
      );
      return repeated.toString('base64');
    });
    results.push(result);
    if ('error' in result) break;
    previous = step.expected;
  }
  return results;
}

const cases = JSON.parse(fs.readFileSync(0, 'utf8'), (_, value) =>
  typeof value?.$big === 'string' ? BigInt(value.$big) : value
);
await generator.generateAll();
const { default: ros } = await import('../../index.js');
const report = checkWrappers();
const retired = [];
report.records = cases.map((fixture) => {
  const { key, case: kind, plain, wire, steps } = fixture;
  const Message = ros.require(key);
  const encode = (msg) => ros.serializeMessage(msg, Message).toString('base64');
  const decoded = capture(() =>
    ros
      .deserializeMessage(Buffer.from(wire, 'base64'), Message)
      .toPlainObject(false)
  );
  return {
    python_to_js_plain: decoded,
    js_to_python: capture(() =>
      encode(kind === 'default' ? new Message() : new Message(plain))
    ),
    via_js_plain_to_python:
      'error' in decoded
        ? decoded
        : capture(() => encode(new Message(decoded.result))),
    steps: steps?.length
      ? checkSequence(ros, Message, fixture, retired)
      : undefined,
  };
});

// Keep the sequences alive, but let the buffers they replaced become collectible.
await new Promise(setImmediate);
global.gc();
for (const { owner, buffer, results, index } of retired) {
  if (buffer.deref() && !('error' in results[index])) {
    results[index] = {
      error: `${owner.constructor.name} retained its old buffer`,
    };
  }
}
process.stdout.write(
  JSON.stringify(report, (_, value) =>
    typeof value === 'bigint' ? { $big: String(value) } : value
  )
);

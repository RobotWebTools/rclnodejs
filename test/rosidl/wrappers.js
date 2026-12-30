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

const cases = JSON.parse(fs.readFileSync(0, 'utf8'), (_, value) =>
  typeof value?.$big === 'string' ? BigInt(value.$big) : value
);
await generator.generateAll();
const { default: ros } = await import('../../index.js');
const report = checkWrappers();
report.records = cases.map(({ key, case: kind, plain, wire }) => {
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
  };
});
process.stdout.write(
  JSON.stringify(report, (_, value) =>
    typeof value === 'bigint' ? { $big: String(value) } : value
  )
);

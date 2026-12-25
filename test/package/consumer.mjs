// Copyright (c) 2026 RobotWebTools Contributors. All rights reserved.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0

import assert from 'node:assert/strict';
import { createRequire } from 'node:module';
import path from 'node:path';
import { setTimeout as delay } from 'node:timers/promises';

const require = createRequire(import.meta.url);
const format = process.argv[2];
assert.ok(format === 'esm' || format === 'cjs');
const load = (name) => (format === 'cjs' ? require(name) : import(name));
const entry = await load('rclnodejs');
const rcl = format === 'esm' ? entry.default : entry;
assert.equal(typeof rcl.init, 'function');
assert.equal(rcl.default, undefined);

const { connect } = await load('rclnodejs/web');
const { createRuntime, WebSocketTransport, HttpTransport } = await load(
  'rclnodejs/web/server'
);
const { startRosocket } = await load('rclnodejs/rosocket');
assert.equal(typeof startRosocket, 'function');

const packageRoot = path.dirname(require.resolve('rclnodejs/package.json'));
assert.ok(
  Object.keys(require.cache).includes(path.join(packageRoot, process.argv[3])),
  'The native addon must be loaded from the installed package'
);

await rcl.init();
let runtime;
const clients = [];
try {
  const Message = rcl.require('std_msgs/msg/String');
  assert.equal(new Message({ data: 'packed' }).data, 'packed');
  await rcl.regenerateAll();
  const Constants = rcl.require('tsdown_test_msgs/msg/Constants');
  assert.equal(Constants.LABEL, 'Hello "\u4e16\u754c"');
  assert.equal(Constants.FRAME, 'base\\tool');
  const Custom = rcl.require('tsdown_test_msgs/msg/Envelope');
  const defaults = new Custom().toPlainObject();
  assert.deepEqual(defaults.limits, [{ data: 0 }, { data: 0 }]);
  assert.deepEqual(defaults.counts, []);
  assert.deepEqual(defaults.bounded, []);
  assert.deepEqual(new Custom(defaults).toPlainObject(), defaults);

  const custom = new Custom({
    header: { frame_id: 'packed_frame' },
    label: 'custom interface',
    serial: 9007199254740993n,
    items: [{ value: 42 }, { value: 100 }],
    counts: [{ data: 42 }, { data: 100 }],
    limits: [{ data: -5 }, { data: 10 }],
    samples: [42, 0],
    entries: [{ value: 42 }],
  });
  assert.equal(custom.header.frame_id, 'packed_frame');
  assert.equal(custom.label, 'custom interface');
  assert.equal(custom.serial, 9007199254740993n);
  const plain = custom.toPlainObject();
  assert.deepEqual(plain.items, [{ value: 42 }, { value: 100 }]);
  assert.deepEqual(plain.counts, [{ data: 42 }, { data: 100 }]);
  assert.deepEqual(plain.limits, [{ data: -5 }, { data: 10 }]);
  assert.deepEqual(plain.samples, new Int32Array([42, 0]));
  assert.equal(custom.entries.data[0].value, 42);
  assert.deepEqual(plain.entries, [{ value: 42 }]);

  for (const values of [[42, 100], new Int32Array([42, 100])]) {
    for (const field of ['counts', 'items']) {
      assert.throws(() => new Custom({ [field]: values }), TypeError);
      assert.throws(() => (custom[field] = values), TypeError);
    }
    custom.samples = values;
    assert.deepEqual(custom.samples, new Int32Array([42, 100]));
  }
  for (const values of [[-5, 10], new Int16Array([-5, 10])]) {
    assert.throws(() => (custom.limits = values), TypeError);
  }
  assert.throws(() => (custom.items = new Int32Array()), TypeError);
  assert.throws(() => (custom.items = [{ value: 1 }, 2]), TypeError);
  assert.deepEqual(custom.toPlainObject().counts, plain.counts);
  assert.deepEqual(custom.toPlainObject().items, plain.items);
  assert.deepEqual(custom.toPlainObject().limits, plain.limits);

  custom.counts.data[0].data = 99;
  custom.limits = [{ data: -5 }, { data: 12 }];
  custom.samples[0] = 77;
  custom.serialize();
  assert.equal(custom.refObject.items.data[0].value, 42);
  assert.equal(custom.refObject.items.data[1].value, 100);
  assert.equal(custom.refObject.counts.data[0].data, 99);
  assert.equal(custom.refObject.counts.data[1].data, 100);
  assert.equal(custom.refObject.limits[1].data, 12);
  assert.equal(custom.samples[0], 77);
  assert.throws(() => (custom.limits = [{ data: 1 }]), RangeError);
  assert.throws(
    () => (custom.bounded = Array(6).fill({ data: 1 })),
    RangeError
  );

  const CustomString = rcl.require('tsdown_test_msgs/msg/String');
  assert.equal(CustomString.isPrimitive(), false);
  const text = new CustomString({
    header: { frame_id: 'map' },
    label: 'test',
    text: { data: 'nested' },
  });
  assert.equal(text.header.frame_id, 'map');
  assert.equal(text.label, 'test');
  assert.ok(text.text instanceof rcl.require('example_interfaces/msg/String'));
  assert.equal(text.text.data, 'nested');
  const Fibonacci = rcl.require('example_interfaces/action/Fibonacci');
  const scope = `/package_${process.pid}`;
  const node = rcl.createNode(`package_${format}_${process.pid}`);
  node.createService(
    'example_interfaces/srv/AddTwoInts',
    `${scope}/add`,
    (request, response) => {
      const reply = response.template;
      reply.sum = request.a + request.b;
      response.send(reply);
    }
  );
  new rcl.ActionServer(
    node,
    'example_interfaces/action/Fibonacci',
    `${scope}/action`,
    async (goal) => {
      goal.publishFeedback(new Fibonacci.Feedback({ sequence: [0, 1] }));
      await delay(50);
      goal.succeed();
      return new Fibonacci.Result({ sequence: [0, 1, 1] });
    }
  );
  rcl.spin(node);
  runtime = createRuntime({
    node,
    transports: [
      new WebSocketTransport({ host: '127.0.0.1', port: 0 }),
      new HttpTransport({ host: '127.0.0.1', port: 0 }),
    ],
  });
  runtime.expose({
    call: { [`${scope}/add`]: 'example_interfaces/srv/AddTwoInts' },
    publish: { [`${scope}/chatter`]: 'std_msgs/msg/String' },
    subscribe: { [`${scope}/chatter`]: 'std_msgs/msg/String' },
    action: { [`${scope}/action`]: 'example_interfaces/action/Fibonacci' },
  });
  await runtime.start();
  clients.push(
    await connect(`ws://127.0.0.1:${runtime.transports[0].port}/capability`)
  );
  clients.push(
    await connect({ http: `http://127.0.0.1:${runtime.transports[1].port}` })
  );

  let received;
  const subscription = await clients[0].subscribe(
    `${scope}/chatter`,
    (message) => {
      received = message.data;
    }
  );
  const deadline = Date.now() + 5000;
  while (received === undefined && Date.now() < deadline) {
    await clients[1].publish(`${scope}/chatter`, { data: 'packed message' });
    await delay(100);
  }
  assert.equal(received, 'packed message');
  await subscription.close();

  for (const client of clients) {
    assert.deepEqual(await client.call(`${scope}/add`, { a: '2n', b: '40n' }), {
      sum: '42n',
    });
    const feedback = [];
    const goal = await client.action(
      `${scope}/action`,
      { order: 3 },
      { onFeedback: (message) => feedback.push(message.sequence) }
    );
    assert.deepEqual(await goal.result, { sequence: [0, 1, 1] });
    assert.equal(goal.status, 'succeeded');
    assert.deepEqual(feedback, [[0, 1]]);
  }
  console.log(
    `${format}: installed exports, native loading and ROS round trips passed`
  );
} finally {
  for (const client of clients) await client.close();
  if (runtime) await runtime.stop();
  rcl.shutdown();
}

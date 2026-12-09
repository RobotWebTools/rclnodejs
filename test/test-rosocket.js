// Copyright (c) 2026 RobotWebTools Contributors. All rights reserved.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0

import assert from 'assert';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import sinon from 'sinon';
import WebSocket from 'ws';
import rclnodejs from '../index.js';
import generator from '../rosidl_gen/index.cjs';
import * as rosocket from '../rosocket/index.js';

const { startRosocket } = rosocket;

describe('rosocket resource-style WebSocket gateway', function () {
  this.timeout(60 * 1000);

  it('exports startRosocket', function () {
    assert.strictEqual(rosocket.startRosocket, startRosocket);
  });

  let node;
  let bridge;

  before(async function () {
    await rclnodejs.init();
    node = rclnodejs.createNode('rosocket_test_node');
    rclnodejs.spin(node);
    bridge = await startRosocket({
      node,
      port: 0, // ephemeral
      topicTypes: { '/wb_chatter': 'std_msgs/msg/String' },
      serviceTypes: { '/wb_add': 'example_interfaces/srv/AddTwoInts' },
    });
  });

  after(async function () {
    if (bridge) await bridge.close();
    rclnodejs.shutdown();
  });

  function url(path) {
    return `ws://127.0.0.1:${bridge.port}${path}`;
  }

  function waitOpen(ws) {
    return new Promise((resolve, reject) => {
      ws.once('open', resolve);
      ws.once('error', reject);
    });
  }

  function connectAndExpectErrorClose(endpoint) {
    return new Promise((resolve, reject) => {
      const ws = new WebSocket(endpoint);
      const messages = [];
      ws.on('message', (data) => {
        messages.push(JSON.parse(data.toString()));
      });
      ws.on('error', reject);
      ws.on('close', (code) => {
        resolve({ code, messages });
      });
    });
  }

  it('rejects unknown paths', function (done) {
    const ws = new WebSocket(url('/bogus/foo'));
    let gotError = false;
    ws.on('message', (data) => {
      const msg = JSON.parse(data.toString());
      assert.ok(msg.error);
      gotError = true;
    });
    ws.on('close', () => {
      assert.ok(gotError, 'expected error frame before close');
      done();
    });
  });

  it('rejects topics without a type', function (done) {
    const ws = new WebSocket(url('/topic/no_type_topic'));
    let gotError = false;
    ws.on('message', (data) => {
      const msg = JSON.parse(data.toString());
      assert.match(msg.error, /Missing message type/);
      gotError = true;
    });
    ws.on('close', () => {
      assert.ok(gotError);
      done();
    });
  });

  it('subscribes via configured topicTypes default', function (done) {
    const ws = new WebSocket(url('/topic/wb_chatter'));
    const pub = node.createPublisher('std_msgs/msg/String', '/wb_chatter');
    let timer;
    ws.on('open', () => {
      timer = setInterval(() => pub.publish('hello-bridge'), 100);
    });
    ws.on('message', (data) => {
      const msg = JSON.parse(data.toString());
      if (msg && msg.data === 'hello-bridge') {
        clearInterval(timer);
        node.destroyPublisher(pub);
        ws.close();
        done();
      }
    });
    ws.on('error', done);
  });

  it('publishes from browser into ROS via ?type= query', function (done) {
    const sub = node.createSubscription(
      'std_msgs/msg/String',
      '/wb_pub_in',
      (msg) => {
        if (msg.data === 'from-ws') {
          node.destroySubscription(sub);
          done();
        }
      }
    );
    const ws = new WebSocket(url('/topic/wb_pub_in?type=std_msgs/msg/String'));
    waitOpen(ws)
      .then(() => ws.send(JSON.stringify({ data: 'from-ws' })))
      .catch(done);
  });

  it('round-trips a service call (bare request shape)', function (done) {
    const svc = node.createService(
      'example_interfaces/srv/AddTwoInts',
      '/wb_add',
      (request, response) => {
        const r = response.template;
        r.sum = request.a + request.b;
        response.send(r);
      }
    );
    const ws = new WebSocket(url('/service/wb_add'));
    // AddTwoInts uses int64; send as BigInt-encoded strings so the bridge revives them.
    waitOpen(ws)
      .then(() => ws.send(JSON.stringify({ a: '4n', b: '5n' })))
      .catch(done);
    ws.on('message', (data) => {
      const msg = JSON.parse(data.toString());
      assert.ok(!msg.error, `unexpected error frame: ${JSON.stringify(msg)}`);
      // sum is int64 -> rclnodejs toJSONSafe encodes as "9n"
      assert.strictEqual(msg.sum, '9n');
      node.destroyService(svc);
      ws.close();
      done();
    });
  });

  it('round-trips a service call with id wrapping', function (done) {
    const svc = node.createService(
      'example_interfaces/srv/AddTwoInts',
      '/wb_add_wrapped',
      (request, response) => {
        const r = response.template;
        r.sum = request.a + request.b;
        response.send(r);
      }
    );
    const ws = new WebSocket(
      url('/service/wb_add_wrapped?type=example_interfaces/srv/AddTwoInts')
    );
    waitOpen(ws)
      .then(() =>
        ws.send(JSON.stringify({ id: 'c1', request: { a: '7n', b: '8n' } }))
      )
      .catch(done);
    ws.on('message', (data) => {
      const msg = JSON.parse(data.toString());
      assert.ok(!msg.error, `unexpected error frame: ${JSON.stringify(msg)}`);
      assert.strictEqual(msg.id, 'c1');
      assert.ok(msg.response);
      assert.strictEqual(msg.response.sum, '15n');
      node.destroyService(svc);
      ws.close();
      done();
    });
  });

  it('rejects malformed, mismatched, and ungenerated ?type= values without triggering generation', async function () {
    const sandbox = sinon.createSandbox();
    const tmpOverlay = fs.mkdtempSync(
      path.join(os.tmpdir(), 'rclnodejs-rosocket-overlay-')
    );
    const originalAmentPath = process.env.AMENT_PREFIX_PATH;
    try {
      const shareDir = path.join(tmpOverlay, 'share', 'fake_overlay_pkg');
      fs.mkdirSync(path.join(shareDir, 'msg'), { recursive: true });
      fs.mkdirSync(path.join(shareDir, 'srv'), { recursive: true });
      fs.writeFileSync(path.join(shareDir, 'package.xml'), '<package/>\n');
      fs.writeFileSync(
        path.join(shareDir, 'msg', 'Widget.msg'),
        'string data\n'
      );
      fs.writeFileSync(
        path.join(shareDir, 'srv', 'Widget.srv'),
        'string req\n---\nstring res\n'
      );
      process.env.AMENT_PREFIX_PATH = [tmpOverlay, originalAmentPath]
        .filter(Boolean)
        .join(path.delimiter);

      const workerStub = sandbox
        .stub(generator, 'generateInPathSyncWorker')
        .throws(new Error('unexpected runtime code generation'));

      for (const badPath of [
        '/topic/x?type=../msg/package',
        '/topic/x?type=std_msgs',
        '/topic/x?type=example_interfaces/srv/AddTwoInts',
        '/service/x?type=std_msgs/msg/String',
        '/topic/x?type=fake_overlay_pkg/msg/Widget',
        '/service/x?type=fake_overlay_pkg/srv/Widget',
      ]) {
        const { code, messages } = await connectAndExpectErrorClose(
          url(badPath)
        );
        assert.strictEqual(code, 1008, `expected close 1008 for ${badPath}`);
        assert.ok(
          messages.some((m) => typeof m.error === 'string' && m.error.length),
          `expected error frame for ${badPath}`
        );
      }

      assert.strictEqual(workerStub.callCount, 0);
    } finally {
      sandbox.restore();
      if (originalAmentPath === undefined) {
        delete process.env.AMENT_PREFIX_PATH;
      } else {
        process.env.AMENT_PREFIX_PATH = originalAmentPath;
      }
      fs.rmSync(tmpOverlay, { recursive: true, force: true });
    }
  });

  it('rejects upgrades when verifyClient returns false', async function () {
    const gated = await startRosocket({
      node,
      port: 0,
      host: '127.0.0.1',
      verifyClient: () => false,
    });
    try {
      const status = await new Promise((resolve, reject) => {
        let settled = false;
        const ws = new WebSocket(
          `ws://127.0.0.1:${gated.port}/topic/wb_chatter?type=std_msgs/msg/String`
        );
        ws.once('unexpected-response', (req, res) => {
          settled = true;
          res.resume();
          req.destroy();
          resolve(res.statusCode);
        });
        ws.once('open', () => {
          settled = true;
          ws.close();
          reject(new Error('expected upgrade rejection'));
        });
        ws.once('error', (err) => {
          if (!settled) {
            settled = true;
            reject(err);
          }
        });
      });
      assert.strictEqual(status, 401);
    } finally {
      await gated.close();
    }
  });
});

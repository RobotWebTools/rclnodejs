// Copyright (c) 2017 Intel Corporation. All rights reserved.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

import assert from 'assert';
import { execFile } from 'node:child_process';
import rclnodejs from '../index.js';
import sinon from 'sinon';
import nativeLoader from '../lib/native_loader.js';

describe('context test suite', function () {
  this.timeout(60 * 1000);

  it('context constructor', function (done) {
    let context = new rclnodejs.Context();
    assert.ok(context.isUninitialized());
    assert.ok(!context.isInitialized());
    assert.ok(!context.isShutdown());
    done();
  });

  it('context defaultContext', function (done) {
    let context1 = rclnodejs.Context.defaultContext();
    assert.ok(context1.isDefaultContext());

    let context2 = rclnodejs.Context.defaultContext();
    assert.ok(context2.isDefaultContext());
    assert.strictEqual(context1, context2);

    let context3 = new rclnodejs.Context();
    assert.ok(!context3.isDefaultContext());

    context1.shutdown();
    context3.shutdown();

    let context4 = rclnodejs.Context.defaultContext();
    assert.ok(context4.isDefaultContext());

    context4.shutdown();
    done();
  });

  it('context initialized', async function () {
    let context = new rclnodejs.Context();
    await rclnodejs.init(context);
    assert.ok(!context.isUninitialized());
    assert.ok(context.isInitialized());
    assert.ok(!context.isShutdown());
  });

  it('context basic shutdown', async function () {
    let context = new rclnodejs.Context();
    await rclnodejs.init(context);
    context.shutdown();
    assert.ok(!context.isUninitialized());
    assert.ok(!context.isInitialized());
    assert.ok(context.isShutdown());
  });

  it('context nodes(), onNodeCreated() & onNodeDestroyed()', async function () {
    let context = new rclnodejs.Context();
    await rclnodejs.init(context);

    let node1 = new rclnodejs.Node('n1', undefined, context);
    assert.strictEqual(context.nodes.length, 1);
    assert.strictEqual(context.nodes[0].name(), 'n1');

    let node2 = new rclnodejs.Node('n2', undefined, context);
    assert.strictEqual(context.nodes.length, 2);

    const nodes = [
      node1,
      node2,
      new rclnodejs.Node('n3', undefined, context),
      new rclnodejs.Node('n4', undefined, context),
    ];
    const publishers = nodes.map((node) =>
      node.createPublisher('std_msgs/msg/String', 'context_shutdown')
    );
    assert.strictEqual(context.nodes.length, 4);

    context.shutdown();
    assert.strictEqual(context.nodes.length, 0);
    assert.ok(!context.isValid());
    for (const publisher of publishers) {
      assert.ok(publisher.isDestroyed());
    }
    assert.doesNotThrow(() => context.shutdown());
  });

  it('rejects native node allocation during reentrant context shutdown', async function () {
    const context = new rclnodejs.Context();
    await rclnodejs.init(context);
    const previous = new rclnodejs.Node('previous_node', '', context);
    const node = new rclnodejs.Node('reentrant_context', '', context);
    const next = new rclnodejs.Node('next_node', '', context);
    const sandbox = sinon.createSandbox();
    let rateRejection;
    let callbacks = 0;
    let startAttempts = 0;
    try {
      const subscription = node.createSubscription(
        'std_msgs/msg/String',
        'context_teardown_topic',
        () => {}
      );
      const createNode = sandbox
        .stub(nativeLoader, 'createNode')
        .throws(new Error('Unexpected native node allocation during shutdown'));
      const createGuard = sandbox
        .stub(nativeLoader, 'createGuardCondition')
        .throws(
          new Error('Unexpected native guard allocation during shutdown')
        );
      const finalize = subscription.finalizeDestruction.bind(subscription);
      Object.defineProperty(subscription, 'finalizeDestruction', {
        configurable: true,
        value: () => {
          if (subscription.isDestroyed()) return;
          finalize();
          callbacks++;
          context.shutdown();
          assert.strictEqual(context.isShutdown(), false);
          assert.strictEqual(context.isValid(), true);
          for (const target of [previous, next]) {
            Object.defineProperty(target, 'start', {
              configurable: true,
              value: () => startAttempts++,
            });
            assert.throws(
              () => target.createGuardCondition(() => {}),
              /destroyed|shutting down/
            );
            assert.throws(() => target.spin(-1), /destroyed|shutting down/);
            assert.throws(() => target.spinOnce(0), /destroyed|shutting down/);
          }
          rateRejection = assert.rejects(
            next.createRate(10),
            /context is shutting down/
          );
          for (const create of [
            () => new rclnodejs.Node('blocked_node', '', context),
            () => rclnodejs.createNode('blocked_factory_node', '', context),
          ]) {
            assert.throws(create, /Context that is shutting down/);
          }
        },
      });
      node.spin(-1);
      context.shutdown();
      await rateRejection;

      assert.strictEqual(createNode.callCount, 0);
      assert.strictEqual(createGuard.callCount, 0);
      assert.strictEqual(startAttempts, 0);
      assert.strictEqual(callbacks, 1);
      assert.strictEqual(context.isShutdown(), true);
      assert.strictEqual(context.isValid(), false);
      assert.strictEqual(context.nodes.length, 0);
      assert.strictEqual(node.spinning, false);
      assert.strictEqual(subscription.isDestroyed(), true);
      for (const target of [previous, next]) {
        assert.strictEqual(target.spinning, false);
        for (const entities of Object.values(
          target._entityRegistry.collections
        )) {
          assert.strictEqual(entities.length, 0);
        }
      }
    } finally {
      sandbox.restore();
      for (const target of [previous, next]) {
        delete target.start;
        if (target.spinning) target.stop();
        target.destroy();
      }
      node.destroy();
      context.shutdown();
    }
  });

  it('defers context shutdown until active node teardowns finish', async function () {
    const context = new rclnodejs.Context();
    await rclnodejs.init(context);
    const first = rclnodejs.createNode('deferred_first', '', context);
    const second = rclnodejs.createNode('deferred_second', '', context);
    const other = rclnodejs.createNode('deferred_other', '', context);
    const nodes = [first, second, other];
    const sandbox = sinon.createSandbox();
    const released = new Set();
    const shutdownReleases = [];
    const snapshots = [];
    let creationError;
    let unexpectedNode;
    try {
      for (const node of nodes) {
        const release = node.handle.release.bind(node.handle);
        Object.defineProperty(node.handle, 'release', {
          configurable: true,
          value: () => {
            release();
            released.add(node);
          },
        });
      }
      const shutdown = nativeLoader.shutdown;
      sandbox.stub(nativeLoader, 'shutdown').callsFake((handle) => {
        shutdownReleases.push(released.size);
        return shutdown(handle);
      });
      const publisher = other.createPublisher(
        'std_msgs/msg/String',
        'deferred_other_topic'
      );
      const firstSubscription = first.createObservableSubscription(
        'std_msgs/msg/String',
        'deferred_first_topic'
      );
      const secondSubscription = second.createObservableSubscription(
        'std_msgs/msg/String',
        'deferred_second_topic'
      );
      const snapshot = () => ({
        shutdown: context.isShutdown(),
        valid: context.isValid(),
        nodes: context.nodes.length,
        releases: released.size,
        otherDestroyed: publisher.isDestroyed(),
      });
      secondSubscription.observable.subscribe({
        complete: () => {
          context.shutdown();
          snapshots.push(snapshot());
        },
      });
      firstSubscription.observable.subscribe({
        complete: () => {
          second.destroy();
          snapshots.push(snapshot());
          try {
            unexpectedNode = rclnodejs.createNode(
              'blocked_deferred_node',
              '',
              context
            );
          } catch (error) {
            creationError = error;
          }
        },
      });
      first.spin(-1);
      first.destroy();

      assert.deepStrictEqual(snapshots, [
        {
          shutdown: false,
          valid: true,
          nodes: 2,
          releases: 1,
          otherDestroyed: true,
        },
        {
          shutdown: false,
          valid: true,
          nodes: 1,
          releases: 2,
          otherDestroyed: true,
        },
      ]);
      assert.ok(creationError);
      assert.match(creationError.message, /Context that is shutting down/);
      assert.deepStrictEqual(shutdownReleases, [nodes.length]);
      assert.strictEqual(context.isShutdown(), true);
      assert.strictEqual(context.isValid(), false);
      assert.strictEqual(context.nodes.length, 0);
    } finally {
      sandbox.restore();
      for (const node of nodes) {
        delete node.handle.release;
        node.destroy();
      }
      if (unexpectedNode) unexpectedNode.destroy();
      context.shutdown();
    }
  });

  it('keeps node completion notifications reentrant while deferring context shutdown', async function () {
    const context = new rclnodejs.Context();
    await rclnodejs.init(context);
    const node = rclnodejs.createNode('completion_notification', '', context);
    const sandbox = sinon.createSandbox();
    const shutdownReleases = [];
    let releases = 0;
    let notifications = 0;
    try {
      const release = node.handle.release.bind(node.handle);
      Object.defineProperty(node.handle, 'release', {
        configurable: true,
        value: () => {
          release();
          releases++;
        },
      });
      const shutdown = nativeLoader.shutdown;
      sandbox.stub(nativeLoader, 'shutdown').callsFake((handle) => {
        shutdownReleases.push(releases);
        return shutdown(handle);
      });
      const onNodeDestroyed = context.onNodeDestroyed.bind(context);
      sandbox.stub(context, 'onNodeDestroyed').callsFake((target) => {
        notifications++;
        if (notifications === 1) {
          target.destroy();
          context.shutdown();
        }
        onNodeDestroyed(target);
      });

      node.destroy();

      assert.strictEqual(notifications, 1);
      assert.strictEqual(releases, 1);
      assert.deepStrictEqual(shutdownReleases, [1]);
      assert.strictEqual(context.isShutdown(), true);
      assert.strictEqual(context.isValid(), false);
      assert.strictEqual(context.nodes.length, 0);
    } finally {
      sandbox.restore();
      delete node.handle.release;
      node.destroy();
      context.shutdown();
    }
  });

  for (const cleanup of ['entity', 'node']) {
    it(`keeps deferred context shutdown retryable after ${cleanup} cleanup fails`, async function () {
      const context = new rclnodejs.Context();
      await rclnodejs.init(context);
      const node = rclnodejs.createNode('deferred_cleanup_retry', '', context);
      const sandbox = sinon.createSandbox();
      let released = false;
      let failed = false;
      let client;
      try {
        client = node.createClient(
          'example_interfaces/srv/AddTwoInts',
          'deferred_retry_client'
        );
        const service = node.createService(
          'example_interfaces/srv/AddTwoInts',
          'deferred_retry_service',
          () => {}
        );
        const subscription = node.createObservableSubscription(
          'std_msgs/msg/String',
          'deferred_retry_topic'
        );
        const shutdown = sandbox.spy(nativeLoader, 'shutdown');
        const releaseNode = node.handle.release.bind(node.handle);
        Object.defineProperty(node.handle, 'release', {
          configurable: true,
          value: () => {
            if (cleanup === 'node' && !failed) {
              failed = true;
              throw new Error('Injected deferred cleanup failure');
            }
            releaseNode();
            released = true;
          },
        });
        if (cleanup === 'entity') {
          const releaseClient = client.handle.release.bind(client.handle);
          Object.defineProperty(client.handle, 'release', {
            configurable: true,
            value: () => {
              if (!failed) {
                failed = true;
                throw new Error('Injected deferred cleanup failure');
              }
              releaseClient();
            },
          });
        }
        subscription.observable.subscribe({
          complete: () => context.shutdown(),
        });
        node.spin(-1);
        assert.throws(
          () => node.destroy(),
          /Injected deferred cleanup failure/
        );

        assert.strictEqual(context.isShutdown(), false);
        assert.strictEqual(context.isValid(), true);
        assert.deepStrictEqual(context.nodes, [node]);
        assert.strictEqual(shutdown.callCount, 0);
        assert.strictEqual(released, false);

        if (cleanup === 'node') {
          const assertUnusable = () => {
            assert.throws(
              () => node.createGuardCondition(() => {}),
              /has been destroyed/
            );
            assert.throws(() => node.spin(-1), /has been destroyed/);
            assert.throws(() => node.spinOnce(0), /has been destroyed/);
          };
          assertUnusable();

          const retryError = new Error('Injected cleanup retry failure');
          const destroyAll = sandbox
            .stub(node._entityRegistry, 'destroyAll')
            .throws(retryError);
          try {
            assert.throws(
              () => context.shutdown(),
              (error) => error === retryError
            );
            assertUnusable();
            assert.strictEqual(context.isShutdown(), false);
            assert.strictEqual(context.isValid(), true);
            assert.deepStrictEqual(context.nodes, [node]);
            assert.strictEqual(shutdown.callCount, 0);
            assert.strictEqual(released, false);
          } finally {
            destroyAll.restore();
          }
        }

        context.shutdown();

        assert.strictEqual(context.isShutdown(), true);
        assert.strictEqual(context.isValid(), false);
        assert.strictEqual(context.nodes.length, 0);
        assert.strictEqual(shutdown.callCount, 1);
        assert.strictEqual(released, true);
        assert.strictEqual(service.isDestroyed(), true);
      } finally {
        sandbox.restore();
        delete node.handle.release;
        if (client) delete client.handle.release;
        node.destroy();
        context.shutdown();
      }
    });
  }

  it('context domain id', async function () {
    let context = new rclnodejs.Context(BigInt(123));
    await rclnodejs.init(context);
    assert.strictEqual(typeof context.domainId, 'bigint');
    assert.strictEqual(context.domainId, BigInt(123));
  });

  it('context with default domain id', async function () {
    let context = new rclnodejs.Context();
    await rclnodejs.init(context);
    assert.strictEqual(typeof context.domainId, 'bigint');
  });

  for (const [termination, operation, expectedCode] of [
    ['natural exit', 'for (const node of nodes) node.stop();', 0],
    ['explicit exit', 'process.exit(7);', 7],
    ['an unhandled callback', 'guard.trigger();', 1],
  ]) {
    it(`shuts down all contexts on ${termination}`, function (done) {
      const moduleUrl = new URL('../index.js', import.meta.url).href;
      const script = `
        import assert from 'node:assert/strict';
        import rclnodejs from ${JSON.stringify(moduleUrl)};
        const contexts = [
          rclnodejs.Context.defaultContext(),
          new rclnodejs.Context(),
        ];
        const nodes = [];
        for (const [index, context] of contexts.entries()) {
          await rclnodejs.init(context);
          nodes.push(rclnodejs.createNode(
            'exit_cleanup_' + index, '', context,
            new rclnodejs.NodeOptions(false, [], false, false, false)
          ));
        }
        const guard = nodes[0].createGuardCondition(() => {
          throw new Error('exit cleanup regression');
        });
        for (const node of nodes) node.spin(-1);
        process.once('exit', (code) => {
          assert.equal(code, ${expectedCode});
          assert.equal(rclnodejs.Context.instances.length, 0);
          for (const context of contexts) {
            assert.equal(context.isShutdown(), true);
            assert.equal(context.isValid(), false);
            assert.equal(context.nodes.length, 0);
          }
          for (const node of nodes) assert.equal(node.spinning, false);
          console.log('all contexts finalized');
        });
        ${operation}
      `;
      execFile(
        process.execPath,
        ['--input-type=module', '--eval', script],
        { timeout: 10000, killSignal: 'SIGKILL' },
        (error, stdout, stderr) => {
          try {
            assert.equal(error?.code ?? 0, expectedCode, stderr);
            assert.equal(error?.signal ?? null, null, stderr);
            assert.match(stdout, /all contexts finalized/);
            assert.doesNotMatch(stderr, /ERROR: (?:Address|Leak)Sanitizer/);
            if (expectedCode === 1) {
              assert.match(stderr, /exit cleanup regression/);
            }
            done();
          } catch (failure) {
            done(failure);
          }
        }
      );
    });
  }
});

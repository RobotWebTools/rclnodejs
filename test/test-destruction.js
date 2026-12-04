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
import childProcess from 'child_process';
import sinon from 'sinon';
import rclnodejs from '../index.js';
import nativeLoader from '../lib/native_loader.js';
import Entity from '../lib/entity.js';
import { fileURLToPath } from 'url';
import { dirname } from 'path';
const __filename = fileURLToPath(import.meta.url);
const __dirname = dirname(__filename);

describe('Node & Entity destroy testing', function () {
  this.timeout(60 * 1000);

  before(function () {
    return rclnodejs.init();
  });

  after(function () {
    rclnodejs.shutdown();
  });

  it('reclaims released handles after non-spinning node teardown', async function () {
    const clearHandles = sinon.spy(Entity, '_gcHandles');
    try {
      for (let index = 0; index < 4; index++) {
        const node = rclnodejs.createNode(`unspun_teardown_${index}`);
        node.createPublisher('std_msgs/msg/String', 'unspun_teardown');
        node.destroy();
      }

      assert.strictEqual(clearHandles.callCount, 0);
      await new Promise(setImmediate);
      assert.strictEqual(clearHandles.callCount, 1);
    } finally {
      clearHandles.restore();
      Entity._gcHandles();
    }
  });

  it('node.destroy()', function () {
    var node = rclnodejs.createNode('my_node1');
    node.destroy();
  });

  it('node.destroy() twice', function () {
    var node = rclnodejs.createNode('my_node2');
    node.destroy();

    assert.doesNotThrow(function () {
      node.destroy();
    }, Error);
  });

  it('keeps registry collection views stable through bulk teardown', function () {
    const node = rclnodejs.createNode('registry_teardown');
    const views = Object.entries(node._entityRegistry.collections);
    try {
      const publisher = node.createPublisher('std_msgs/msg/String', 'registry');
      const subscription = node.createSubscription(
        'std_msgs/msg/String',
        'registry',
        () => {}
      );
      const client = node.createClient(
        'example_interfaces/srv/AddTwoInts',
        'registry_service'
      );
      const service = node.createService(
        'example_interfaces/srv/AddTwoInts',
        'registry_service',
        () => {}
      );
      node.createTimer(1000000000n, () => {});
      node.createGuardCondition(() => {});
      node.spin(1);

      const syncHandles = sinon.spy(node.syncHandles.bind(node));
      Object.defineProperty(node, 'syncHandles', {
        configurable: true,
        value: syncHandles,
      });

      node.destroy();

      assert.strictEqual(syncHandles.callCount, 0);
      assert.strictEqual(node.spinning, false);
      for (const [kind, entities] of views) {
        assert.strictEqual(node[`_${kind}`], entities);
        assert.strictEqual(entities.length, 0, kind);
      }
      for (const entity of [publisher, subscription, client, service]) {
        assert.ok(entity.isDestroyed());
      }
    } finally {
      delete node.syncHandles;
      node.destroy();
    }
  });

  for (const entity of ['publisher', 'subscription', 'observable']) {
    it(`rejects ${entity} allocation after its QoS callback destroys the node`, function () {
      const node = rclnodejs.createNode('qos_teardown_guard');
      const sandbox = sinon.createSandbox();
      const allocation = sandbox
        .stub(
          nativeLoader,
          entity === 'publisher' ? 'createPublisher' : 'createSubscription'
        )
        .throws(new Error('Unexpected native allocation'));
      let callbacks = 0;
      try {
        const options = {
          qosOverridingOptions:
            rclnodejs.QoSOverridingOptions.withDefaultPolicies({
              callback: () => {
                callbacks++;
                node.destroy();
                return { successful: true };
              },
            }),
        };
        const create = () => {
          if (entity === 'publisher') {
            return node.createPublisher(
              'std_msgs/msg/String',
              'guarded',
              options
            );
          }
          if (entity === 'subscription') {
            return node.createSubscription(
              'std_msgs/msg/String',
              'guarded',
              options,
              () => {}
            );
          }
          return node.createObservableSubscription(
            'std_msgs/msg/String',
            'guarded',
            options
          );
        };
        assert.throws(create, /Cannot create entities/);
        assert.strictEqual(callbacks, 1);
        assert.strictEqual(allocation.callCount, 0);
      } finally {
        sandbox.restore();
        node.destroy();
      }
    });
  }

  for (const entity of ['publisher', 'subscription', 'lifecycle publisher']) {
    it(`rejects ${entity} allocation after type metadata destroys the node`, function () {
      const node =
        entity === 'lifecycle publisher'
          ? rclnodejs.createLifecycleNode('metadata_teardown_guard')
          : rclnodejs.createNode('metadata_teardown_guard');
      const sandbox = sinon.createSandbox();
      const typeClass = rclnodejs.require('std_msgs').msg.String;
      const type = typeClass.type();
      const allocation = sandbox
        .stub(
          nativeLoader,
          entity === 'subscription' ? 'createSubscription' : 'createPublisher'
        )
        .throws(new Error('Unexpected native allocation'));
      const metadata = sandbox.stub(typeClass, 'type').callsFake(() => {
        node.destroy();
        return type;
      });
      try {
        const create = () => {
          if (entity === 'subscription') {
            return node.createSubscription(typeClass, 'guarded', () => {});
          }
          return entity === 'lifecycle publisher'
            ? node.createLifecyclePublisher(typeClass, 'guarded')
            : node.createPublisher(typeClass, 'guarded');
        };
        assert.throws(create, /Cannot create entities/);
        assert.strictEqual(metadata.callCount, 1);
        assert.strictEqual(allocation.callCount, 0);
      } finally {
        sandbox.restore();
        node.destroy();
      }
    });
  }

  it('rejects observable allocation after filter conversion destroys the node', function () {
    const node = rclnodejs.createNode('filter_teardown_guard');
    const sandbox = sinon.createSandbox();
    const allocation = sandbox
      .stub(nativeLoader, 'createSubscription')
      .throws(new Error('Unexpected native allocation'));
    const stringify = sandbox.stub().callsFake(() => {
      node.destroy();
      return 'blocked';
    });
    try {
      assert.throws(
        () =>
          node.createObservableSubscription('std_msgs/msg/String', 'guarded', {
            contentFilter: {
              expression: 'data = %0',
              parameters: [{ toString: stringify }],
            },
          }),
        /Cannot create entities/
      );
      assert.strictEqual(stringify.callCount, 1);
      assert.strictEqual(allocation.callCount, 0);
    } finally {
      sandbox.restore();
      node.destroy();
    }
  });

  for (const kind of ['client', 'server']) {
    it(`rejects action ${kind} allocation after node teardown`, function () {
      const node = rclnodejs.createNode('action_teardown_guard');
      node.destroy();
      const sandbox = sinon.createSandbox();
      const allocation = sandbox
        .stub(
          nativeLoader,
          kind === 'client' ? 'actionCreateClient' : 'actionCreateServer'
        )
        .throws(new Error('Unexpected native action allocation'));
      try {
        const create = () =>
          kind === 'client'
            ? new rclnodejs.ActionClient(
                node,
                'example_interfaces/action/Fibonacci',
                'guarded_action'
              )
            : new rclnodejs.ActionServer(
                node,
                'example_interfaces/action/Fibonacci',
                'guarded_action',
                () => {}
              );
        assert.throws(create, /Cannot create entities/);
        assert.strictEqual(allocation.callCount, 0);
      } finally {
        sandbox.restore();
        node.destroy();
      }
    });
  }

  it('rejects entity creation and spin restarts during and after node teardown', async function () {
    const node = rclnodejs.createNode('reentrant_teardown');
    const sandbox = sinon.createSandbox();
    const unregisteredGuard = new Entity({ release: sinon.spy() });
    let rateRejection;
    let startAttempts = 0;
    try {
      const subscription = node.createSubscription(
        'std_msgs/msg/String',
        'reentrant_teardown_topic',
        () => {}
      );
      const registration = sandbox.stub(node._entityRegistry, 'register');
      const creators = [
        'createPublisher',
        'createSubscription',
        'createClient',
        'createService',
        'createTimer',
        'createGuardCondition',
      ].map((name) =>
        sandbox
          .stub(nativeLoader, name)
          .throws(new Error('Unexpected native allocation during teardown'))
      );
      const factories = [
        () => node.createPublisher('std_msgs/msg/String', 'blocked_pub'),
        () =>
          node.createSubscription(
            'std_msgs/msg/String',
            'blocked_sub',
            () => {}
          ),
        () =>
          node.createObservableSubscription(
            'std_msgs/msg/String',
            'blocked_observable'
          ),
        () =>
          node.createClient(
            'example_interfaces/srv/AddTwoInts',
            'blocked_client'
          ),
        () =>
          node.createService(
            'example_interfaces/srv/AddTwoInts',
            'blocked_service',
            () => {}
          ),
        () => node.createTimer(1000000000n, () => {}),
        () => node.createGuardCondition(() => {}),
      ];
      const finalize = subscription.finalizeDestruction.bind(subscription);
      Object.defineProperty(subscription, 'finalizeDestruction', {
        configurable: true,
        value: () => {
          if (subscription.isDestroyed()) return;
          finalize();
          node.destroy();
          assert.throws(
            () => node._registerEntity('guards', unregisteredGuard),
            /Cannot create entities while the node is being destroyed/
          );
          for (const create of factories) {
            assert.throws(
              create,
              /Cannot create entities while the node is being destroyed/
            );
          }
          rateRejection = assert.rejects(
            node.createRate(10),
            /Cannot create entities while the node is being destroyed/
          );
          Object.defineProperty(node, 'start', {
            configurable: true,
            value: () => startAttempts++,
          });
          for (const spin of [() => node.spin(-1), () => node.spinOnce(0)]) {
            assert.throws(
              spin,
              /Cannot spin a node while it is being destroyed/
            );
          }
        },
      });
      node.spin(-1);
      node.destroy();
      await rateRejection;

      for (const create of factories) {
        assert.throws(create, /has been destroyed/);
      }
      await assert.rejects(node.createRate(10), /has been destroyed/);
      assert.throws(() => node.spin(-1), /has been destroyed/);
      assert.throws(() => node.spinOnce(0), /has been destroyed/);
      assert.strictEqual(startAttempts, 0);
      assert.strictEqual(node.spinning, false);
      assert.strictEqual(unregisteredGuard.handle.release.callCount, 1);
      assert.strictEqual(registration.callCount, 0);
      for (const create of creators) {
        assert.strictEqual(create.callCount, 0);
      }
      for (const entities of Object.values(node._entityRegistry.collections)) {
        assert.strictEqual(entities.length, 0);
      }
    } finally {
      sandbox.restore();
      delete node.start;
      if (node.spinning) node.stop();
      node.destroy();
    }
  });

  for (const teardown of ['node', 'context']) {
    for (const spinning of [false, true]) {
      it(`${teardown} teardown destroys every action${spinning ? ' while spinning' : ''}`, async function () {
        const context = new rclnodejs.Context();
        const clients = [];
        const servers = [];
        let node;
        try {
          await rclnodejs.init(context);
          node = rclnodejs.createNode(
            'bulk_action_teardown',
            '',
            context,
            new rclnodejs.NodeOptions(false, [], false, false, false)
          );
          for (let index = 0; index < 2; index++) {
            clients.push(
              new rclnodejs.ActionClient(
                node,
                'example_interfaces/action/Fibonacci',
                `bulk_client_${index}`
              )
            );
            servers.push(
              new rclnodejs.ActionServer(
                node,
                'example_interfaces/action/Fibonacci',
                `bulk_server_${index}`,
                () => {}
              )
            );
          }
          assert.strictEqual(node._actionClients.length, 2);
          assert.strictEqual(node._actionServers.length, 2);
          assert.ok(
            [...clients, ...servers].every((action) => !action.isDestroyed())
          );
          if (spinning) node.spin(1);

          if (teardown === 'node') {
            node.destroy();
          } else {
            context.shutdown();
          }

          assert.deepStrictEqual(
            clients.map((client) => client.isDestroyed()),
            [true, true]
          );
          assert.deepStrictEqual(
            servers.map((server) => server.isDestroyed()),
            [true, true]
          );
          assert.strictEqual(node._actionClients.length, 0);
          assert.strictEqual(node._actionServers.length, 0);
          assert.strictEqual(node.spinning, false);
          assert.strictEqual(context.nodes.length, 0);
          assert.strictEqual(context.isValid(), teardown === 'node');
          assert.doesNotThrow(() => {
            node.destroy();
            context.shutdown();
          });
        } finally {
          for (const action of [...clients, ...servers]) action.destroy();
          if (node) node.destroy();
          context.tryShutdown();
        }
      });
    }
  }

  it('node handle readonly', function () {
    var node = rclnodejs.createNode('my_node3');
    try {
      node.handle = 'gargage';
      assert.fail('node.handle should be read-only');
    } catch (Error) {
      assert.ok(true);
      node.destroy();
    }
  });

  it('node.destroy entities', function () {
    var node = rclnodejs.createNode('my_node5');

    var defaultPublishersCount = node._publishers.length;
    var defaultServicesCount = node._services.length;

    // timers
    var timer1 = node.createTimer(BigInt(1000), () => {});
    var timer2 = node.createTimer(BigInt(100), () => {});
    assert.deepStrictEqual(2, node._timers.length);
    node.destroyTimer(timer1);
    assert.deepStrictEqual(1, node._timers.length);

    // publishers
    const int16 = 'std_msgs/msg/Int16';
    var pub1 = node.createPublisher(int16, 'pub1_topic');
    assert.deepStrictEqual(defaultPublishersCount + 1, node._publishers.length);
    node.destroyPublisher(pub1);
    assert.ok(pub1.isDestroyed());
    assert.deepStrictEqual(defaultPublishersCount, node._publishers.length);

    const float32 = 'std_msgs/msg/Float32';
    var pub2 = node.createPublisher(float32, 'pub2_topic');
    assert.deepStrictEqual(defaultPublishersCount + 1, node._publishers.length);
    assert.ok(!pub2.isDestroyed());

    // subscriptions
    var RclString = 'std_msgs/msg/String';
    var sub1 = node.createSubscription(
      RclString,
      'sub1_topic',
      function (msg) {}
    );
    assert.deepStrictEqual(1, node._subscriptions.length);
    node.destroySubscription(sub1);
    assert.ok(sub1.isDestroyed());
    assert.deepStrictEqual(0, node._subscriptions.length);

    const uint8 = 'std_msgs/msg/UInt8';
    var sub2 = node.createSubscription(uint8, 'sub2_topic', function (msg) {});
    assert.ok(!sub2.isDestroyed());
    assert.deepStrictEqual(1, node._subscriptions.length);

    // clients
    const srvInterface = 'example_interfaces/srv/AddTwoInts';
    const serviceName = 'add_two_ints';
    var client = node.createClient(srvInterface, serviceName);
    assert.ok(!client.isDestroyed());
    assert.deepStrictEqual(1, node._clients.length);
    node.destroyClient(client);
    assert.ok(client.isDestroyed());
    assert.deepStrictEqual(0, node._clients.length);
    client = node.createClient(srvInterface, serviceName);

    // services
    var service = node.createService(srvInterface, serviceName, () => {});
    assert.ok(!service.isDestroyed());
    assert.deepStrictEqual(defaultServicesCount + 1, node._services.length);
    node.destroyService(service);
    assert.ok(service.isDestroyed());
    assert.deepStrictEqual(defaultServicesCount, node._services.length);
    service = node.createService(srvInterface, serviceName, () => {});

    const guard = node.createGuardCondition(() => {});

    node.destroy();
    assert.ok(pub2.isDestroyed());
    assert.ok(sub2.isDestroyed());
    assert.ok(client.isDestroyed());
    assert.ok(service.isDestroyed());
    assert.ok(guard.isDestroyed());
    assert.deepStrictEqual(0, node._timers.length);
    assert.deepStrictEqual(0, node._publishers.length);
    assert.deepStrictEqual(0, node._subscriptions.length);
    assert.deepStrictEqual(0, node._clients.length);
    assert.deepStrictEqual(0, node._services.length);
    assert.deepStrictEqual(0, node._guards.length);
    assert.deepStrictEqual(0, node._events.length);
    assert.doesNotThrow(() => {
      node.destroyPublisher(pub2);
      node.destroySubscription(sub2);
      node.destroyClient(client);
      node.destroyService(service);
      node.destroyGuardCondition(guard);
      node.destroy();
    });
  });

  it('entity redundant destroy()', function (done) {
    var node = rclnodejs.createNode('my_node7');

    // timers
    var timer = node.createTimer(BigInt(100), () => {});
    node.destroyTimer(timer);
    node.destroyTimer(timer);

    // publishers
    const int16 = 'std_msgs/msg/Int16';
    var pub1 = node.createPublisher(int16, 'pub1_topic');
    node.destroyPublisher(pub1);
    node.destroyPublisher(pub1);

    // subscriptions
    var RclString = 'std_msgs/msg/String';
    var sub1 = node.createSubscription(
      RclString,
      'sub1_topic',
      function (msg) {}
    );
    node.destroySubscription(sub1);
    node.destroySubscription(sub1);

    // clients
    const srvInterface = 'example_interfaces/srv/AddTwoInts';
    const serviceName = 'add_two_ints';
    var client = node.createClient(srvInterface, serviceName);
    node.destroyClient(client);
    node.destroyClient(client);

    // services
    var service = node.createService(srvInterface, serviceName, () => {});
    node.destroyService(service);
    node.destroyService(service);

    done();
  });

  it('rapid subscription create & destroy', function (done) {
    const node = rclnodejs.createNode('node8');
    const msgString = 'std_msgs/msg/String';
    const publisher = childProcess.fork(`${__dirname}/publisher_msg.js`, [
      'String',
      '"RCL String"',
    ]);
    let subscription1 = node.createSubscription(
      msgString,
      'String_channel',
      (msg) => {}
    );

    let fail = false;
    try {
      let subscription2 = node.createSubscription(
        msgString,
        'String_channel',
        (msg) => {
          node.destroySubscription(subscription1);
          subscription1 = node.createSubscription(
            msgString,
            'String_channel',
            (msg) => {}
          );
        }
      );
    } catch (e) {
      fail = true;
    }

    setTimeout(() => {
      publisher.kill('SIGINT');
      assert.ok(!fail);
      done();
    }, 1500);

    rclnodejs.spin(node);
  });
});

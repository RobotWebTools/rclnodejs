// Copyright (c) 2025 Mahmoud Alghalayini. All rights reserved.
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
import rclnodejs from '../index.js';
import rxjs from 'rxjs';
import DistroUtils from '../lib/distro.js';
import { SubscriptionEventCallbacks } from '../lib/event_handler.js';

const { take, map, filter, toArray, finalize } = rxjs;

describe('rclnodejs observable subscription test suite', function () {
  this.timeout(60 * 1000);

  beforeEach(function () {
    return rclnodejs.init();
  });

  afterEach(function () {
    rclnodejs.shutdown();
  });

  it('createObservableSubscription returns an ObservableSubscription', function () {
    const node = new rclnodejs.Node('test_node');
    const String = 'std_msgs/msg/String';
    const subscriptions = node._subscriptions;
    const subscriptionCount = subscriptions.length;

    const obsSub = node.createObservableSubscription(String, 'test_topic');

    assert.ok(obsSub, 'ObservableSubscription should be created');
    assert.ok(obsSub.observable, 'Should have an observable property');
    assert.ok(obsSub.subscription, 'Should have a subscription property');
    assert.ok(obsSub.topic.includes('test_topic'));
    assert.strictEqual(obsSub.isDestroyed, false);
    assert.strictEqual(subscriptions.length, subscriptionCount + 1);
    assert.ok(subscriptions.includes(obsSub.subscription));

    node.destroy();
  });

  it('ObservableSubscription exports the class', function () {
    assert.ok(
      rclnodejs.ObservableSubscription,
      'ObservableSubscription should be exported'
    );
  });

  it('Observable receives messages from publisher', function (done) {
    const node = new rclnodejs.Node('test_node');
    const String = 'std_msgs/msg/String';

    const publisher = node.createPublisher(String, 'observable_test_topic');
    const obsSub = node.createObservableSubscription(
      String,
      'observable_test_topic'
    );

    const receivedMessages = [];
    let interval;

    obsSub.observable.pipe(take(3)).subscribe({
      next: (msg) => {
        receivedMessages.push(msg.data);
      },
      complete: () => {
        clearInterval(interval);
        assert.strictEqual(receivedMessages.length, 3);
        assert.deepStrictEqual(receivedMessages, [
          'message_0',
          'message_1',
          'message_2',
        ]);
        node.destroy();
        done();
      },
      error: (err) => {
        clearInterval(interval);
        node.destroy();
        done(err);
      },
    });

    node.spin();

    let count = 0;
    interval = setInterval(() => {
      publisher.publish({ data: `message_${count}` });
      count++;
      if (count >= 10) {
        clearInterval(interval);
      }
    }, 50);
  });

  it('Observable can use RxJS operators', function (done) {
    const node = new rclnodejs.Node('test_node');
    const Int32 = 'std_msgs/msg/Int32';

    const publisher = node.createPublisher(Int32, 'rxjs_operators_topic');
    const obsSub = node.createObservableSubscription(
      Int32,
      'rxjs_operators_topic'
    );

    let interval;

    obsSub.observable
      .pipe(
        take(5),
        map((msg) => msg.data),
        filter((data) => data % 2 === 0),
        toArray()
      )
      .subscribe({
        next: (results) => {
          // From 0,1,2,3,4 we filter even: 0,2,4
          assert.deepStrictEqual(results, [0, 2, 4]);
        },
        complete: () => {
          clearInterval(interval);
          node.destroy();
          done();
        },
        error: (err) => {
          clearInterval(interval);
          node.destroy();
          done(err);
        },
      });

    node.spin();

    let count = 0;
    interval = setInterval(() => {
      publisher.publish({ data: count });
      count++;
      if (count >= 10) {
        clearInterval(interval);
      }
    }, 50);
  });

  it('complete() stops the observable', function (done) {
    const node = new rclnodejs.Node('test_node');
    const String = 'std_msgs/msg/String';

    const obsSub = node.createObservableSubscription(
      String,
      'complete_test_topic'
    );

    let completed = false;

    obsSub.observable.subscribe({
      complete: () => {
        completed = true;
      },
    });

    obsSub.complete();

    assert.strictEqual(obsSub.isDestroyed, true);
    assert.strictEqual(completed, true);

    node.destroy();
    done();
  });

  it('destroy() is an alias for complete()', function () {
    const node = new rclnodejs.Node('test_node');
    const String = 'std_msgs/msg/String';

    const obsSub = node.createObservableSubscription(
      String,
      'destroy_test_topic'
    );

    obsSub.destroy();

    assert.strictEqual(obsSub.isDestroyed, true);

    node.destroy();
  });

  it('can be used with options', function () {
    const node = new rclnodejs.Node('test_node');
    const String = 'std_msgs/msg/String';

    const obsSub = node.createObservableSubscription(
      String,
      'options_test_topic',
      {
        qos: rclnodejs.QoS.profileDefault,
        enableTypedArray: false,
      }
    );

    assert.ok(obsSub, 'ObservableSubscription should be created with options');
    assert.ok(obsSub.observable, 'Should have an observable property');

    node.destroy();
  });

  it('underlying subscription can be destroyed via node', function () {
    const node = new rclnodejs.Node('test_node');
    try {
      const obsSub = node.createObservableSubscription(
        'std_msgs/msg/String',
        'destroy_sub_test_topic'
      );
      let completions = 0;
      obsSub.observable.subscribe({
        complete: () => completions++,
      });

      node.destroySubscription(obsSub.subscription);
      obsSub.destroy();
      obsSub.complete();

      assert.strictEqual(obsSub.isDestroyed, true);
      assert.strictEqual(completions, 1);
      assert.ok(!node._subscriptions.includes(obsSub.subscription));
    } finally {
      node.destroy();
    }
  });

  it('node teardown completes observables after entity cleanup and runs finalizers once', function () {
    const node = new rclnodejs.Node('test_node');
    const subscriptions = node._subscriptions;
    try {
      let eventCallbacks;
      if (DistroUtils.getDistroId() >= DistroUtils.getDistroId('jazzy')) {
        eventCallbacks = new SubscriptionEventCallbacks();
        eventCallbacks.deadline = () => {};
      }
      const observables = ['first', 'second'].map((name) =>
        node.createObservableSubscription(
          'std_msgs/msg/String',
          `node_teardown_${name}`,
          undefined,
          eventCallbacks
        )
      );
      const events = observables.flatMap(
        (obsSub) => obsSub.subscription.events || []
      );
      const completions = [];
      let finalizations = 0;
      for (const obsSub of observables) {
        obsSub.observable
          .pipe(
            finalize(() => {
              finalizations++;
              obsSub.destroy();
            })
          )
          .subscribe({
            complete: () => {
              completions.push({
                destroyed: obsSub.isDestroyed,
                registered: subscriptions.includes(obsSub.subscription),
                eventsDestroyed: events.every((event) => event.isDestroyed()),
              });
            },
          });
      }
      node.spin(-1);
      node.destroy();
      assert.strictEqual(completions.length, observables.length);
      assert.strictEqual(finalizations, observables.length);
      for (const obsSub of observables) {
        assert.strictEqual(obsSub.isDestroyed, true);
        obsSub.destroy();
        obsSub.complete();
      }

      assert.strictEqual(node.spinning, false);
      assert.strictEqual(subscriptions.length, 0);
      assert.strictEqual(completions.length, observables.length);
      assert.strictEqual(finalizations, observables.length);
      for (const completion of completions) {
        assert.deepStrictEqual(completion, {
          destroyed: true,
          registered: false,
          eventsDestroyed: true,
        });
      }
    } finally {
      node.destroy();
    }
  });

  it('retries destruction after handle synchronization fails', function () {
    const node = new rclnodejs.Node('test_node');
    let obsSub;
    try {
      obsSub = node.createObservableSubscription(
        'std_msgs/msg/String',
        'retry_destruction_topic'
      );
      let completions = 0;
      obsSub.observable.subscribe({
        complete: () => completions++,
      });
      node.spin(-1);
      const nativeSync = node.syncHandles.bind(node);
      let synchronizations = 0;
      Object.defineProperty(node, 'syncHandles', {
        configurable: true,
        value: () => {
          synchronizations++;
          if (synchronizations === 1) {
            throw new Error('Injected handle synchronization failure');
          }
          nativeSync();
        },
      });

      assert.throws(
        () => obsSub.destroy(),
        /Injected handle synchronization failure/
      );
      assert.strictEqual(obsSub.isDestroyed, false);
      assert.strictEqual(obsSub.subscription.isDestroyed(), false);
      assert.strictEqual(completions, 0);

      obsSub.destroy();
      obsSub.complete();

      assert.strictEqual(obsSub.isDestroyed, true);
      assert.strictEqual(obsSub.subscription.isDestroyed(), true);
      assert.strictEqual(completions, 1);
      assert.strictEqual(synchronizations, 2);
      assert.ok(!node._subscriptions.includes(obsSub.subscription));
    } finally {
      delete node.syncHandles;
      if (obsSub) node.destroySubscription(obsSub.subscription);
      node.destroy();
    }
  });

  for (const teardown of ['node', 'context']) {
    it(`preserves failed observable cleanup for ${teardown} teardown`, function () {
      const node = new rclnodejs.Node('failed_cleanup_owner');
      let callbacks;
      if (DistroUtils.getDistroId() >= DistroUtils.getDistroId('jazzy')) {
        callbacks = new SubscriptionEventCallbacks();
        callbacks.deadline = () => {};
      }
      const observables = ['before', 'failed', 'after'].map((name) =>
        node.createObservableSubscription(
          'std_msgs/msg/String',
          `failed_cleanup_${name}`,
          undefined,
          callbacks
        )
      );
      const failed = observables[1];
      const subscriptions = [...node._subscriptions];
      const events = [...node._events];
      let completions = 0;
      failed.observable.subscribe({ complete: () => completions++ });
      node.spin(-1);
      Object.defineProperty(node, 'syncHandles', {
        configurable: true,
        value: () => {
          throw new Error('Injected synchronization failure');
        },
      });
      try {
        assert.throws(
          () => failed.destroy(),
          /Injected synchronization failure/
        );
        assert.deepStrictEqual(node._subscriptions, subscriptions);
        assert.deepStrictEqual(node._events, events);
        assert.strictEqual(failed.isDestroyed, false);
        assert.strictEqual(completions, 0);
        delete node.syncHandles;

        if (teardown === 'node') node.destroy();
        else node.context.shutdown();

        assert.strictEqual(failed.isDestroyed, true);
        assert.strictEqual(completions, 1);
        assert.ok(observables.every((observable) => observable.isDestroyed));
        assert.ok(events.every((event) => event.isDestroyed()));
        assert.strictEqual(node._subscriptions.length, 0);
        assert.strictEqual(node._events.length, 0);
      } finally {
        delete node.syncHandles;
        node.destroy();
      }
    });
  }

  // Regression test: destroy()/complete() used to only complete the RxJS
  // Subject, leaving the native ROS subscription alive. Plain RxJS
  // unsubscription (e.g. a `repeat()` resubscribing to the same wrapper's
  // `.observable`) never calls destroy() either, so it never hit this bug on
  // its own; the leak happens one level up, in app code that creates a new
  // ObservableSubscription per reconnect (e.g. via a `switchMap` + `share` +
  // `finalize(() => obsSub.destroy())` wrapper reacting to a `timeout()` +
  // `repeat()` gap-detection pattern) and relies on destroy() to actually
  // free the previous native subscription before creating the next one.
  it('destroy() also destroys the underlying native ROS subscription', function () {
    const node = new rclnodejs.Node('test_node');
    const String = 'std_msgs/msg/String';

    const obsSub = node.createObservableSubscription(
      String,
      'destroy_native_test_topic'
    );
    const nativeSubscription = obsSub.subscription;

    assert.strictEqual(nativeSubscription.isDestroyed(), false);

    obsSub.destroy();

    assert.strictEqual(
      nativeSubscription.isDestroyed(),
      true,
      'native subscription should be destroyed, not just the RxJS wrapper'
    );

    node.destroy();
  });

  it('repeated subscribe/destroy cycles on the same topic do not leak native subscriptions', function () {
    const node = new rclnodejs.Node('test_node');
    const String = 'std_msgs/msg/String';

    const subscriptions = [];
    for (let i = 0; i < 5; i++) {
      const obsSub = node.createObservableSubscription(
        String,
        'leak_test_topic'
      );
      subscriptions.push(obsSub.subscription);
      obsSub.destroy();
    }

    subscriptions.forEach((sub, i) => {
      assert.strictEqual(
        sub.isDestroyed(),
        true,
        `subscription #${i} should have been destroyed`
      );
    });

    node.destroy();
  });
});

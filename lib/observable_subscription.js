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

import { Subject } from 'rxjs';
import Subscription from './subscription.js';

/**
 * Native-backed subscription that finalizes its observable with the entity.
 * @ignore
 */
export class ObservableSubscriptionEntity extends Subscription {
  #subject = new Subject();

  get observable() {
    return this.#subject.asObservable();
  }

  _emit(message) {
    if (!this.isDestroyed()) {
      this.#subject.next(message);
    }
  }

  finalizeDestruction() {
    if (this.isDestroyed()) return;

    try {
      super.finalizeDestruction();
    } finally {
      this.#subject.complete();
    }
  }
}

/**
 * A wrapper that provides RxJS Observable support for ROS 2 subscriptions.
 * The node owns the underlying subscription and completes the observable when
 * that subscription or the node is destroyed.
 *
 * @class ObservableSubscription
 * @hideconstructor
 */
class ObservableSubscription {
  #subscription;
  #node;

  /**
   * Create an ObservableSubscription wrapper.
   * @param {ObservableSubscriptionEntity} subscription - The underlying ROS 2 subscription
   * @param {Node} node - The node that owns the subscription, used to destroy it
   */
  constructor(subscription, node) {
    this.#subscription = subscription;
    this.#node = node;
  }

  /**
   * Get the RxJS Observable for this subscription.
   * Use this to pipe operators and subscribe to messages.
   * @type {Observable}
   */
  get observable() {
    return this.#subscription.observable;
  }

  /**
   * Get the underlying ROS 2 subscription.
   * @type {Subscription}
   */
  get subscription() {
    return this.#subscription;
  }

  /**
   * Get the topic name.
   * @type {string}
   */
  get topic() {
    return this.#subscription.topic;
  }

  /**
   * Check if the underlying subscription has been destroyed, including by
   * node teardown.
   * @type {boolean}
   */
  get isDestroyed() {
    return this.#subscription.isDestroyed();
  }

  /**
   * Internal method to emit a message to subscribers.
   * Called by the subscription's processResponse.
   * @private
   * @param {any} message - The message to emit
   */
  _emit(message) {
    this.#subscription._emit(message);
  }

  /**
   * Destroy the underlying ROS 2 subscription through its node and complete
   * the observable. Destruction is idempotent and can be retried if handle
   * synchronization fails before native cleanup.
   * Unsubscribing from the observable alone does not destroy the subscription.
   */
  complete() {
    this.#node.destroySubscription(this.#subscription);
  }

  /**
   * Alias for complete() for consistency with RxJS naming.
   */
  destroy() {
    this.complete();
  }
}

export default ObservableSubscription;

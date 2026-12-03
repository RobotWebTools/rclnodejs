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

import rclnodejs from './native_loader.js';
import Entity from './entity.js';
import DistroUtils from './distro.js';
import { applySerializationMode } from './message_serialization.js';
import { assertEntityCreationAllowed } from './teardown_states.js';
import createDebug from 'debug';
const debug = createDebug('rclnodejs:subscription');

/**
 * @class - Class representing a ROS 2 Subscription
 * Includes support for content-filtering topics beginning with the
 * ROS Humble release. To learn more about content-filtering topics,
 * see the references below.
 * @hideconstructor
 * @see {@link Node#options}
 * @see {@link Node#createSubscription}
 * @see {@link https://www.omg.org/spec/DDS/1.4/PDF|DDS 1.4 specification, Annex B}
 */

class Subscription extends Entity {
  constructor(
    handle,
    typeClass,
    topic,
    options,
    callback,
    node,
    eventCallbacks
  ) {
    super(handle, typeClass, options);
    this._topic = topic;
    this._callback = callback;
    this._isRaw = options.isRaw || false;
    this._serializationMode = options.serializationMode || 'default';
    this._node = node;
    this._wantsMessageInfo = callback.length >= 2;

    if (node && eventCallbacks) {
      this._events = eventCallbacks.createEventHandlers(this.handle);
    }
  }

  /**
   * Whether this subscription's callback wants MessageInfo as a second argument.
   * Determined by callback.length >= 2.
   * @type {boolean}
   * @readonly
   */
  get wantsMessageInfo() {
    return this._wantsMessageInfo;
  }

  processResponse(msg, messageInfo) {
    debug(`Message of topic ${this._topic} received.`);
    if (this._isRaw) {
      if (this._wantsMessageInfo && messageInfo) {
        this._callback(msg, messageInfo);
      } else {
        this._callback(msg);
      }
    } else {
      let message = msg.toPlainObject(this.typedArrayEnabled);

      if (this._serializationMode !== 'default') {
        message = applySerializationMode(message, this._serializationMode);
      }

      if (this._wantsMessageInfo && messageInfo) {
        this._callback(message, messageInfo);
      } else {
        this._callback(message);
      }
    }
  }

  static createSubscription(
    node,
    typeClass,
    topic,
    options,
    callback,
    eventCallbacks
  ) {
    let type = typeClass.type();

    // convert contentFilter.parameters to a string[]
    if (options.contentFilter && options.contentFilter.parameters) {
      options.contentFilter.parameters = options.contentFilter.parameters.map(
        (param) => param.toString()
      );
    }

    assertEntityCreationAllowed(node);
    let handle = rclnodejs.createSubscription(
      node.handle,
      type.pkgName,
      type.subFolder,
      type.interfaceName,
      topic,
      options
    );
    return new this(
      handle,
      typeClass,
      topic,
      options,
      callback,
      node,
      eventCallbacks
    );
  }

  /**
   * @type {string}
   */
  get topic() {
    return rclnodejs.getSubscriptionTopic(this._handle);
  }

  /**
   * @type {boolean}
   */
  get isRaw() {
    return this._isRaw;
  }

  /**
   * @type {string}
   */
  get serializationMode() {
    return this._serializationMode;
  }

  /**
   * Check if content filtering is supported for this subscription.
   * Requires ROS 2 Lyrical or later.
   * @returns {boolean} True if the subscription instance supports content filtering; otherwise false.
   */
  isContentFilterSupported() {
    if (DistroUtils.getDistroId() < DistroUtils.DistroId.LYRICAL) {
      return false;
    }
    return rclnodejs.isContentFilterSupported(this.handle);
  }

  /**
   * Test if the RMW supports content-filtered topics and that this subscription
   * has an active wellformed content-filter.
   * @returns {boolean} True if content-filtering will be applied; otherwise false.
   */
  hasContentFilter() {
    return rclnodejs.hasContentFilter(this.handle);
  }

  /**
   * If the RMW supports content-filtered topics set this subscription's content-filter.
   * @param {object} contentFilter - The content-filter description.
   * @param {string} contentFilter.expression - Specifies the criteria to select messages of interest.
   *  It is similar to the WHERE part of an SQL clause. Clear the current contentFilter if
   *  the expression is undefined or an empty string.
   * @param {object[]}  [contentFilter.parameters=undefined] - Array of objects that give values to
   *  the ‘parameters’ (i.e., "%n" tokens) in the filter_expression. The number of supplied parameters must
   *  fit with the requested values in the filter_expression (i.e., the number of %n tokens). default: undefined.
   * @returns {boolean} - True if successful; false otherwise
   * @see {@link https://www.omg.org/spec/DDS/1.4/PDF|DDS 1.4 specification, Annex B}
   */
  setContentFilter(contentFilter) {
    return contentFilter?.expression
      ? rclnodejs.setContentFilter(this.handle, contentFilter, this._node)
      : this.clearContentFilter();
  }

  /**
   * Get the current content-filter.
   * @returns {object} - The content-filter description {expression: string, parameters: string[]} or undefined if not set/supported.
   */
  getContentFilter() {
    return rclnodejs.getContentFilter(this.handle);
  }

  /**
   * Clear the current content-filter. No filtering is to be applied.
   * @returns {boolean} - True if successful; false otherwise
   */
  clearContentFilter() {
    return this.hasContentFilter()
      ? rclnodejs.clearContentFilter(this.handle, this._node)
      : true;
  }

  /**
   * Get the number of publishers to this subscription.
   * @returns {number} The number of publishers
   */
  get publisherCount() {
    return rclnodejs.getPublisherCount(this._handle);
  }

  /**
   * Get the event handlers for this subscription.
   * @returns {Array} The array of event handlers for this subscription.
   */
  get events() {
    return this._events;
  }

  /**
   * Set the event handlers for this subscription.
   * @param {Array} events - The array of event handlers for this subscription.
   */
  set events(events) {
    this._events = events;
  }

  /**
   * Get the logger name for this subscription.
   * @returns {string} The logger name for this subscription.
   */
  get loggerName() {
    return rclnodejs.getNodeLoggerName(this._node.handle);
  }
}

export default Subscription;

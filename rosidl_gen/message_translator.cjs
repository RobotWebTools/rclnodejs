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

'use strict';

function isTypedArray(value) {
  return ArrayBuffer.isView(value) && !(value instanceof DataView);
}

function assertNoObjectElements(values) {
  if (
    Array.isArray(values) &&
    values.some((value) => typeof value === 'object')
  ) {
    throw new TypeError('Expected an array of primitive values');
  }
}

/**
 * Copies matching fields from obj into msg. Nested plain objects are copied
 * recursively. The generated setter copies matching ROS message instances.
 * Unknown fields are ignored. Omitted fields retain their current values.
 *
 * @param {Object} msg - Destination ROS message instance, updated in place.
 * @param {Object} obj - Plain JavaScript object keyed by ROS field name.
 *   Each field can hold a primitive, an array, a TypedArray, a plain object,
 *   or a ROS message instance of the declared field type.
 *
 * @example
 * const value = new ParameterValue({ type: 4, string_value: 'map' });
 * const obj = { name: 'frame', value };
 * const msg = new Parameter(obj);
 * console.log(msg.value.string_value); // 'map'
 */
function copyMsgObject(msg, obj) {
  // Only objects can supply message fields to copy.
  if (typeof obj === 'object') {
    for (let i in obj) {
      if (msg.hasMember(i)) {
        const value = obj[i];
        const type = typeof value;
        if (
          type === 'string' ||
          type === 'number' ||
          type === 'boolean' ||
          type === 'bigint' ||
          Array.isArray(value) ||
          isTypedArray(value)
        ) {
          // The generated setter handles primitive values and converts array
          // elements according to the ROS field type.
          msg[i] = value;
        } else {
          const field = msg[i];
          if (field?.hasMember && value instanceof field.constructor) {
            // Use the setter to copy a matching ROS message. Its field getters
            // are not enumerable, so a for...in loop would miss them.
            msg[i] = value;
          } else {
            // Copy plain object fields into the existing nested message.
            copyMsgObject(field, value);
          }
        }
      } else {
        // Ignore input properties not declared by the ROS message.
      }
    } // for
  }
}

function toPlainObject(message, enableTypedArray = true) {
  if (!message) return undefined;

  // TODO(Kenny): make sure `message` is a ROS message

  if (message.constructor.isROSArray) {
    // It's a ROS message array
    // Note: there won't be any JavaScript array in message.
    let array = [];
    message.data.forEach((e) => {
      array.push(toPlainObject(e, enableTypedArray)); // Translate every elements
    });
    return array;
  } else {
    // It's a ROS message
    const def = message.constructor.ROSMessageDef;
    let obj = {};
    for (let i in def.fields) {
      const name = def.fields[i].name;
      if (def.fields[i].type.isPrimitiveType) {
        if (
          def.fields[i].type.isArray &&
          message._wrapperFields[name].constructor.useTypedArray &&
          !enableTypedArray
        ) {
          obj[name] = Array.from(message[name]);
        } else {
          // Direct assignment
          // Note: TypedArray also falls into this branch if |enableTypedArray| is true
          // TODO(Kenny): make sure Int64 & Uint64 type can be copied here
          obj[name] = message[name];
        }
      } else if (
        def.fields[i].type.isArray &&
        def.fields[i].type.type === 'Constants'
      ) {
        // For a constants array, because its field is empty we just return an empty array here.
        obj[name] = [];
      } else {
        // Proceed further
        obj[name] = toPlainObject(message[name], enableTypedArray);
      }
    }
    return obj;
  }
}

function toROSMessage(TypeClass, obj) {
  let msg = new TypeClass();
  return constructFromPlanObject(msg, obj);
}

function constructFromPlanObject(msg, obj) {
  const type = typeof obj;
  if (
    type === 'string' ||
    type === 'number' ||
    type === 'boolean' ||
    type === 'bigint'
  ) {
    msg.data = obj;
  } else if (type === 'object') {
    copyMsgObject(msg, obj);
  }
  return msg;
}

module.exports = {
  assertNoObjectElements,
  toROSMessage: toROSMessage,
  toPlainObject: toPlainObject,
  constructFromPlanObject: constructFromPlanObject,
};

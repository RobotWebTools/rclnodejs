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
import rclnodejs from '../index.js';
import deepEqual from 'deep-equal';

describe('Rclnodejs message translation: complex types', function () {
  this.timeout(60 * 1000);

  before(function () {
    return rclnodejs.init();
  });

  after(function () {
    rclnodejs.shutdown();
  });

  it('copies a nested message instance from a plain object', function () {
    const Parameter = rclnodejs.require('rcl_interfaces/msg/Parameter');
    const ParameterValue = rclnodejs.require(
      'rcl_interfaces/msg/ParameterValue'
    );
    const value = new ParameterValue({ string_value: 'map' });
    const parameter = new Parameter({ name: 'frame', value });

    assert.strictEqual(parameter.value.string_value, 'map');
    parameter.value.string_value = 'odom';
    assert.strictEqual(value.string_value, 'map');
  });

  it('rejects a mismatched nested ROS message but ignores unknown plain fields', function () {
    const Parameter = rclnodejs.require('rcl_interfaces/msg/Parameter');
    const StringMsg = rclnodejs.require('std_msgs/msg/String');
    const value = new StringMsg({ data: 'map' });

    assert.throws(() => new Parameter({ name: 'frame', value }), {
      name: 'TypeError',
      message: /Unexpected ROS message type for field 'value'/,
    });

    const plain = { type: 4, string_value: 'map', data: 'ignored' };
    const parameter = new Parameter({ name: 'frame', value: plain });
    assert.throws(() => (parameter.value = value), TypeError);
    assert.strictEqual(parameter.value.string_value, 'map');
  });

  it('rejects a different ROS type with the same fields before replacing array entries', function () {
    const Polygon = rclnodejs.require('geometry_msgs/msg/Polygon');
    const Point = rclnodejs.require('geometry_msgs/msg/Point');
    const Point32 = rclnodejs.require('geometry_msgs/msg/Point32');
    const wrong = new Point({ x: 42 });
    const polygon = new Polygon({ points: [new Point32({ x: 1 })] });

    assert.throws(() => new Polygon({ points: [wrong] }), TypeError);
    assert.throws(() => (polygon.points = [{ x: 2 }, wrong]), TypeError);
    assert.strictEqual(polygon.points.size, 1);
    assert.strictEqual(polygon.points.data[0].x, 1);
  });

  it('preserves the original sequence when a later nested field fails conversion', function () {
    const Event = rclnodejs.require('rcl_interfaces/msg/ParameterEvent');
    const StringMsg = rclnodejs.require('std_msgs/msg/String');
    const event = new Event({
      changed_parameters: [{ name: 'frame', value: { string_value: 'map' } }],
    });
    const original = event.toPlainObject();

    assert.throws(
      () =>
        (event.changed_parameters = [
          { name: 'first' },
          { name: 'second', value: new StringMsg('wrong type') },
        ]),
      TypeError
    );
    assert.deepStrictEqual(event.toPlainObject(), original);
  });

  it('copies nested arrays when message entries share plain input', function () {
    const Event = rclnodejs.require('rcl_interfaces/msg/ParameterEvent');
    const value = {
      string_array_value: ['map'],
      double_array_value: new Float64Array([1]),
    };
    const event = new Event({ changed_parameters: [{ value }, { value }] });
    const [first, second] = event.changed_parameters.data;
    first.value.string_array_value[0] = 'odom';
    first.value.double_array_value[0] = 2;

    for (const unchanged of [value, second.value]) {
      assert.deepStrictEqual(unchanged.string_array_value, ['map']);
      assert.deepStrictEqual(
        unchanged.double_array_value,
        new Float64Array([1])
      );
    }
  });

  [
    {
      pkg: 'test_msgs',
      type: 'WStrings',
      values: [
        {
          wstring_value: 'A\u{1d11e}B',
          wstring_value_default1: '',
          wstring_value_default2: '\u00e9',
          wstring_value_default3: '\u4e2d',
          array_of_wstrings: ['first', '', '\u4e2d'],
          bounded_sequence_of_wstrings: ['\u{1d11e}', 'last'],
          unbounded_sequence_of_wstrings: ['\u00e9', ''],
        },
      ],
    },
    {
      pkg: 'std_msgs',
      type: 'MultiArrayDimension',
      values: [
        { label: 'label name 0', size: 256, stride: 4 },
        { label: 'label name 1', size: 48, stride: 8 },
      ],
    },
    {
      pkg: 'geometry_msgs',
      type: 'Point',
      values: [
        { x: 1.5, y: 2.75, z: 3.0 },
        { x: -1.5, y: 2.75, z: -6.0 },
      ],
    },
    {
      pkg: 'geometry_msgs',
      type: 'Point32',
      values: [
        { x: 1.5, y: 2.75, z: 3.0 },
        { x: -1.5, y: 2.75, z: -6.0 },
      ],
    },
    {
      pkg: 'geometry_msgs',
      type: 'Quaternion',
      values: [
        { x: 1.5, y: 2.75, z: 3.0, w: 1.0 },
        { x: -1.5, y: 2.75, z: -6.0, w: -1.0 },
      ],
    },
    {
      pkg: 'geometry_msgs',
      type: 'Pose',
      values: [
        {
          position: { x: 1.5, y: 2.75, z: 3.0 },
          orientation: { x: 1.5, y: 2.75, z: 3.0, w: 1.0 },
        },
        {
          position: { x: 11.5, y: 112.75, z: 9.0 },
          orientation: { x: 31.5, y: 21.5, z: 7.5, w: 1.5 },
        },
      ],
    },
    {
      pkg: 'geometry_msgs',
      type: 'Transform',
      values: [
        {
          translation: { x: 1.5, y: 2.75, z: 3.0 },
          rotation: { x: 1.5, y: 2.75, z: 3.0, w: 1.0 },
        },
        {
          translation: { x: 11.5, y: 112.75, z: 9.0 },
          rotation: { x: 31.5, y: 21.5, z: 7.5, w: 1.5 },
        },
      ],
    },
    {
      pkg: 'sensor_msgs',
      type: 'JointState',
      values: [
        {
          header: {
            stamp: { sec: 11223, nanosec: 44556 },
            frame_id: '0001234567x',
          },
          name: ['Goodly', 'Lovely', 'Angel', 'Neatly', 'Perfect', 'Tacky'],
          position: Float64Array.from([1, 23, 7, 3, 4, 2, 2, 8]),
          velocity: Float64Array.from([1, 9, 8, 9, 6, 4]),
          effort: Float64Array.from([2, 1, 1, 0, 2, 6, 7]),
        },
      ],
    },
    {
      pkg: 'std_msgs',
      type: 'Float32MultiArray',
      values: [
        {
          layout: {
            dim: [
              { label: 'height', size: 480, stride: 921600 },
              { label: 'width', size: 640, stride: 1920 },
              { label: 'channel', size: 3, stride: 8 },
            ],
            data_offset: 1024,
          },
          data: Float32Array.from([1.0, 2.0, 3.0, 8.5, 6.75, 0.5, -0.25]),
        },
      ],
    },
    {
      pkg: 'std_msgs',
      type: 'Int32MultiArray',
      values: [
        {
          layout: {
            dim: [
              { label: 'height', size: 10, stride: 600 },
              { label: 'width', size: 20, stride: 60 },
              { label: 'channel', size: 3, stride: 4 },
            ],
            data_offset: 0,
          },
          data: Int32Array.from([-10, 1, 2, 3, 8, 6, 0, -25]), // Provide data via TypedArray
        },
      ],
    },
    {
      pkg: 'std_msgs',
      type: 'Int16MultiArray',
      values: [
        {
          layout: {
            dim: [
              { label: 'height', size: 10, stride: 600 },
              { label: 'width', size: 20, stride: 60 },
              { label: 'channel', size: 3, stride: 4 },
            ],
            data_offset: 0,
          },
          data: Int16Array.from([-10, 1, 2, 3, 8, 6, 0, -25]), // Provide data via TypedArray
        },
      ],
    },
    {
      pkg: 'std_msgs',
      type: 'Int8MultiArray',
      values: [
        {
          layout: {
            dim: [
              { label: 'height', size: 10, stride: 600 },
              { label: 'width', size: 20, stride: 60 },
              { label: 'channel', size: 3, stride: 4 },
            ],
            data_offset: 0,
          },
          data: Int8Array.from([-10, 1, 2, 3, 8, 6, 0, -25]), // Provide data via TypedArray
        },
      ],
    },
    {
      pkg: 'sensor_msgs',
      type: 'ChannelFloat32',
      values: [
        {
          name: 'intensity',
          values: new Float32Array([88, 10, 21.5, 2, 3.75, 77]).subarray(1, 5),
        },
      ],
    },
    {
      pkg: 'sensor_msgs',
      type: 'PointCloud',
      values: [
        {
          header: {
            stamp: { sec: 11223, nanosec: 44556 },
            frame_id: 'f001',
          },
          points: [
            { x: 0, y: 1, z: 3 },
            { x: 0, y: 1, z: 3 },
            { x: 0, y: 1, z: 3 },
            { x: 0, y: 1, z: 3 },
          ],
          channels: [
            {
              name: 'rgb',
              values: Float32Array.from([0.0, 1.5, 2.0, 3.75]),
            },
            {
              name: 'intensity',
              values: new Float32Array([88, 1, 2, 77]).subarray(1, 3),
            },
          ],
        },
      ],
    },
  ].forEach((testData) => {
    const topic = testData.topic || 'topic' + testData.type;
    testData.values.forEach((v, i) => {
      it(
        'Test translation of ' + testData.type + ' msg, case ' + i,
        function () {
          const node = rclnodejs.createNode('test_message_translation_node');
          const MessageType = testData.pkg + '/msg/' + testData.type;
          const publisher = node.createPublisher(MessageType, topic);
          return new Promise((resolve, reject) => {
            let timer;
            const sub = node.createSubscription(MessageType, topic, (value) => {
              if (deepEqual(value, v)) {
                clearInterval(timer);
                node.destroy();
                resolve();
              } else {
                clearInterval(timer);
                node.destroy();
                console.log('got', value);
                console.log('expected', v);
                reject('case ' + i + '. Expected: ' + v + ', Got: ' + value);
              }
            });
            // Keep republishing until the subscription is matched and the
            // message is received; a single publish can be lost while pub/sub
            // discovery is still in progress.
            const start = Date.now();
            timer = setInterval(() => {
              if (Date.now() - start > 55 * 1000) {
                clearInterval(timer);
                node.destroy();
                reject('Timed out waiting for message');
                return;
              }
              publisher.publish(v);
            }, 100);
            publisher.publish(v);
            rclnodejs.spin(node);
          });
        }
      );
    });
  });
});

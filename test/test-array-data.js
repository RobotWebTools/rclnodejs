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
import deepEqual from 'deep-equal';
import sinon from 'sinon';
import rclnodejs from '../index.js';
import deallocator from '../rosidl_gen/deallocator.cjs';
import translator from '../rosidl_gen/message_translator.cjs';
import ref from '../third_party/ref-napi/index.js';
import * as arrayGen from './array_generator.js';
import { isTypedArray } from './utils.js';

describe('rclnodejs message communication', function () {
  this.timeout(60 * 1000);

  before(function () {
    return rclnodejs.init();
  });

  after(function () {
    rclnodejs.shutdown();
  });

  it('rejects opaque ROSIDL buffers and finalizes their ownership flags', function () {
    const { DistroUtils } = rclnodejs;
    if (DistroUtils.getDistroId() < DistroUtils.DistroId.LYRICAL) {
      this.skip();
    }
    const Message = rclnodejs.require('test_msgs/msg/UnboundedSequences');
    const bytes = Buffer.alloc(8, 42);
    const sandbox = sinon.createSandbox();
    // Never let a regression pass the borrowed Node buffer to free().
    const free = sandbox.stub(deallocator, 'freeStructMember');
    try {
      for (const type of ['uint8', 'byte', 'int32', 'bool', 'int64']) {
        for (const owned of [false, true]) {
          const raw = new Message();
          raw.toRawROS();
          const sequence = raw.refObject[`${type}_values`];
          if (!owned) {
            ref.writePointer(sequence.ref(), 0, bytes);
            sequence.size = 1;
            sequence.capacity = 1;
          }
          sequence.is_rosidl_buffer = true;
          sequence.owns_rosidl_buffer = owned;
          try {
            assert.throws(
              () => new Message().deserialize(raw.refObject),
              /ROSIDL buffer-backed sequences are not supported/,
              type
            );
            assert.throws(
              () => Message.createFromRefObject(raw.refObject),
              /ROSIDL buffer-backed sequences are not supported/,
              type
            );
          } finally {
            Message.destroyRawROS(raw);
          }
          assert.ok(free.notCalled, type);
          assert.ok(ref.isNull(ref.readPointer(sequence.ref(), 0, 0)), type);
          assert.strictEqual(sequence.size, 0, type);
          assert.strictEqual(sequence.capacity, 0, type);
          assert.strictEqual(sequence.is_rosidl_buffer, false, type);
          assert.strictEqual(sequence.owns_rosidl_buffer, false, type);
        }
      }
    } finally {
      sandbox.restore();
    }
    assert.deepStrictEqual(bytes, Buffer.alloc(8, 42));
  });

  it('rejects message objects in primitive boolean arrays', function () {
    const Sequences = rclnodejs.require('test_msgs/msg/UnboundedSequences');
    assert.throws(
      () => new Sequences({ bool_values: [{ data: false }] }),
      TypeError
    );

    const message = new Sequences({ bool_values: [false, true] });
    assert.throws(
      () => (message.bool_values = [true, { data: false }]),
      TypeError
    );
    assert.deepStrictEqual(message.bool_values, [false, true]);
  });

  it('serializes typed arrays as boolean sequences', function () {
    for (const name of ['BoundedSequences', 'UnboundedSequences']) {
      const Message = rclnodejs.require(`test_msgs/msg/${name}`);
      const message = new Message({ bool_values: new Uint8Array([0, 1, 0]) });
      message.serialize();

      const { data, size } = message.refObject.bool_values;
      assert.strictEqual(size, 3);
      assert.ok(!ref.isNull(data.buffer), name);
      data.length = size;
      assert.deepStrictEqual(Array.from(data), [false, true, false]);
    }
  });

  it('checks boolean arrays mutated before serialization', function () {
    for (const name of ['Arrays', 'BoundedSequences', 'UnboundedSequences']) {
      const Message = rclnodejs.require(`test_msgs/msg/${name}`);
      const message = new Message({ bool_values: [false, true, false] });
      message.bool_values[0] = { data: false };
      assert.throws(() => message.serialize(), TypeError);
    }
  });

  it('requires message objects when filling named arrays', function () {
    for (const [name, value] of [
      ['Bool', false],
      ['Int32', 42],
    ]) {
      const Message = rclnodejs.require(`std_msgs/msg/${name}`);
      const array = new Message.ArrayType();
      array.fill([{ data: value }]);
      assert.throws(() => array.fill([value]), TypeError);
      assert.deepStrictEqual(array.toPlainObject(), [{ data: value }]);
    }
  });

  it('rejects non-array inputs before typed array conversion', function () {
    const Message = rclnodejs.require('std_msgs/msg/Int32MultiArray');
    const Bounded = rclnodejs.require('test_msgs/msg/BoundedSequences');
    const message = new Message({ data: [42] });
    for (const data of [4, '4', false, null, { length: 4 }]) {
      assert.throws(() => new Message({ data }), TypeError);
      assert.throws(() => (message.data = data), TypeError);
    }
    assert.deepStrictEqual(message.data, new Int32Array([42]));
    assert.throws(() => new Bounded({ int32_values: 4 }), TypeError);
  });

  it('rejects message objects in primitive numeric arrays', function () {
    const Int32MultiArray = rclnodejs.require('std_msgs/msg/Int32MultiArray');
    assert.throws(
      () => new Int32MultiArray({ data: [{ data: 42 }] }),
      TypeError
    );

    const data = new Int32Array([42, 0]);
    const message = new Int32MultiArray({ data });
    assert.throws(() => (message.data = [1, { data: 2 }]), TypeError);
    assert.strictEqual(message.data, data);

    message.data = ['42', false];
    assert.deepStrictEqual(message.data, new Int32Array([42, 0]));
  });

  it('converts mismatched typed arrays before copying or serializing', function () {
    const Message = rclnodejs.require('std_msgs/msg/Int32MultiArray');
    const expected = new Int32Array([10, 20]);
    for (const input of [
      new Float32Array(expected),
      new Uint8Array(expected),
    ]) {
      const original = new Message({ data: input });
      assert.deepStrictEqual(original.data, expected);
      const copy = new Message();
      copy.copy(original);

      for (const message of [original, new Message(original), copy]) {
        const buffer = rclnodejs.serializeMessage(message, Message);
        const received = rclnodejs.deserializeMessage(buffer, Message);
        assert.deepStrictEqual(received.data, expected);
      }
    }
  });

  const layout = {
    dim: [
      { label: 'height', size: 10, stride: 600 },
      { label: 'width', size: 20, stride: 60 },
    ],
    data_offset: 0,
  };

  [
    {
      pkg: 'std_msgs',
      type: 'Int8MultiArray',
      values: [
        { layout: layout, data: [-10, 1, 2, 3, 8, 6, 0, -25] }, // Provide data via Array
        { layout: layout, data: Int8Array.from([-10, 1, 2, 3, 8, 6, 0, -25]) }, // Provide data via TypedArray
      ],
    },
    {
      pkg: 'std_msgs',
      type: 'Int16MultiArray',
      values: [
        { layout: layout, data: [-10, 1, 2, 3, 8, 6, 0, -25] }, // Provide data via Array
        { layout: layout, data: Int16Array.from([-10, 1, 2, 3, 8, 6, 0, -25]) }, // Provide data via TypedArray
      ],
    },
    {
      pkg: 'std_msgs',
      type: 'Int32MultiArray',
      values: [
        { layout: layout, data: [-10, 1, 2, 3, 8, 6, 0, -25] }, // Provide data via Array
        { layout: layout, data: Int32Array.from([-10, 1, 2, 3, 8, 6, 0, -25]) }, // Provide data via TypedArray
      ],
    },
    {
      pkg: 'std_msgs',
      type: 'Int64MultiArray',
      values: [
        {
          layout: layout,
          data: [-111, 1, 2, 3, 8, 6, 0, -25, Number.MAX_SAFE_INTEGER],
        }, // Provide data via Array
      ],
    },
    {
      pkg: 'std_msgs',
      type: 'ByteMultiArray',
      values: [
        { layout: layout, data: [0, 1, 2, 3, 8, 6, 0, 255] }, // Provide data via Array
        { layout: layout, data: Uint8Array.from([0, 1, 2, 3, 8, 6, 0, 255]) }, // Provide data via TypedArray
      ],
    },
    {
      pkg: 'std_msgs',
      type: 'UInt8MultiArray',
      values: [
        { layout: layout, data: [0, 1, 2, 3, 8, 6, 0, 255] }, // Provide data via Array
        { layout: layout, data: Uint8Array.from([0, 1, 2, 3, 8, 6, 0, 255]) }, // Provide data via TypedArray
      ],
    },
    {
      pkg: 'std_msgs',
      type: 'UInt16MultiArray',
      values: [
        { layout: layout, data: [0, 1, 2, 3, 8, 6, 0, 255] }, // Provide data via Array
        { layout: layout, data: Uint16Array.from([0, 1, 2, 3, 8, 6, 0, 255]) }, // Provide data via TypedArray
      ],
    },
    {
      pkg: 'std_msgs',
      type: 'UInt32MultiArray',
      values: [
        { layout: layout, data: [0, 1, 2, 3, 8, 6, 0, 255] }, // Provide data via Array
        { layout: layout, data: Uint32Array.from([0, 1, 2, 3, 8, 6, 0, 255]) }, // Provide data via TypedArray
      ],
    },
    {
      pkg: 'std_msgs',
      type: 'UInt64MultiArray',
      values: [
        {
          layout: layout,
          data: [0, 1, 2, 3, 8, 6, 0, 255, Number.MAX_SAFE_INTEGER],
        }, // Provide data via Array
      ],
    },
    {
      pkg: 'std_msgs',
      type: 'Float32MultiArray',
      values: [
        { layout: layout, data: [-10, 1, 2, 3, 8, 6, 0, -25] }, // Provide data via Array
        {
          layout: layout,
          data: Float32Array.from([-10, 1, 2, 3, 8, 6, 0, -25]),
        }, // Provide data via TypedArray
      ],
    },
    {
      pkg: 'std_msgs',
      type: 'Float64MultiArray',
      values: [
        { layout: layout, data: [-10, 1, 2, 3, 8, 6, 0, -25] }, // Provide data via Array
        {
          layout: layout,
          data: Float64Array.from([-10, 1, 2, 3, 8, 6, 0, -25]),
        }, // Provide data via TypedArray
      ],
    },
  ].forEach((testData) => {
    const topic = testData.topic || 'topic' + testData.type;
    testData.values.forEach((v, i) => {
      it('Test ' + testData.type + '.copy()' + ', case ' + i, function () {
        const MessageType = rclnodejs.require(
          testData.pkg + '/msg/' + testData.type
        );
        const msg1 = translator.toROSMessage(MessageType, v);
        const msg2 = new MessageType();
        msg2.copy(msg1);

        function checkMessage(msg) {
          assert(typeof msg.layout === 'object');

          assert(Array.isArray(msg.layout.dim.data));
          // First element
          assert(typeof msg.layout.dim.data[0] === 'object');
          assert(msg.layout.dim.data[0].label === v.layout.dim[0].label);
          assert(msg.layout.dim.data[0].size === v.layout.dim[0].size);
          assert(msg.layout.dim.data[0].stride === v.layout.dim[0].stride);

          // Second element
          assert(typeof msg.layout.dim.data[1] === 'object');
          assert(msg.layout.dim.data[1].label === v.layout.dim[1].label);
          assert(msg.layout.dim.data[1].size === v.layout.dim[1].size);
          assert(msg.layout.dim.data[1].stride === v.layout.dim[1].stride);

          assert(msg.layout.data_offset === v.layout.data_offset);

          assert(msg.data);
          if (isTypedArray(v.data) && isTypedArray(msg.data)) {
            assert.ok(deepEqual(msg.data, v.data));
          } else {
            assert.ok(deepEqual(Array.from(msg.data), v.data));
          }
        }

        checkMessage(msg1);
        checkMessage(msg2);

        const o = v.data[0];
        assert(msg1.data[0] == o);
        assert(msg2.data[0] == o);

        const r = Math.round(Math.random() * 100);
        msg1.data[0] = r;

        assert(msg1.data[0] == r);
        assert(msg2.data[0] == o);
      });
    });
  });

  const uint8Data = arrayGen.generateValues(
    Array,
    320 * 240 * 4 * 4,
    256,
    arrayGen.positive,
    Math.floor
  );
  const float32Data = arrayGen.generateValues(
    Array,
    5000,
    1.0,
    arrayGen.positive,
    arrayGen.noRound
  );
  const float64Data = arrayGen.generateValues(
    Array,
    5000,
    1.0,
    arrayGen.positive,
    arrayGen.noRound
  );

  [
    {
      pkg: 'sensor_msgs',
      type: 'PointCloud2',
      arrayType: Uint8Array,
      property: 'data',
      values: [
        {
          header: { stamp: { sec: 11223, nanosec: 44556 }, frame_id: 'f001' },
          height: 240,
          width: 320,
          fields: [],
          is_bigendian: false,
          point_step: 16,
          row_step: 320 * 16,
          data: uint8Data,
          is_dense: false,
        },
        {
          header: { stamp: { sec: 11223, nanosec: 44556 }, frame_id: 'f001' },
          height: 240,
          width: 320,
          fields: [],
          is_bigendian: false,
          point_step: 16,
          row_step: 320 * 16,
          data: Uint8Array.from(uint8Data),
          is_dense: false,
        },
      ],
    },
    {
      pkg: 'sensor_msgs',
      type: 'Image',
      arrayType: Uint8Array,
      property: 'data',
      values: [
        {
          header: { stamp: { sec: 11223, nanosec: 44556 }, frame_id: 'f001' },
          height: 240,
          width: 320,
          encoding: 'rgba',
          is_bigendian: false,
          step: 320 * 16,
          is_dense: false,
          data: uint8Data,
        },
        {
          header: { stamp: { sec: 11223, nanosec: 44556 }, frame_id: 'f001' },
          height: 240,
          width: 320,
          encoding: 'rgba',
          is_bigendian: false,
          step: 320 * 16,
          is_dense: false,
          data: Uint8Array.from(uint8Data),
        },
      ],
    },
    {
      pkg: 'sensor_msgs',
      type: 'CompressedImage',
      arrayType: Uint8Array,
      property: 'data',
      values: [
        {
          header: { stamp: { sec: 11223, nanosec: 44556 }, frame_id: 'f001' },
          format: 'jpeg',
          data: uint8Data,
        },
        {
          header: { stamp: { sec: 11223, nanosec: 44556 }, frame_id: 'f001' },
          format: 'jpeg',
          data: Uint8Array.from(uint8Data),
        },
      ],
    },
    {
      pkg: 'sensor_msgs',
      type: 'ChannelFloat32',
      arrayType: Float32Array,
      property: 'values',
      values: [
        { name: 'intensity', values: float32Data },
        { name: 'intensity', values: Float32Array.from(float32Data) },
        {
          name: 'intensity',
          values: Float32Array.from(Float32Array.from(float32Data)),
        },
      ],
    },
    {
      pkg: 'sensor_msgs',
      type: 'JointState',
      arrayType: Float64Array,
      property: 'position',
      values: [
        {
          header: {
            stamp: { sec: 123456, nanosec: 789 },
            frame_id: 'main frame',
          },
          name: ['Tom', 'Jerry'],
          velocity: [2, 3],
          effort: [4, 5, 6],
          position: float64Data,
        },
        {
          header: {
            stamp: { sec: 123456, nanosec: 789 },
            frame_id: 'main frame',
          },
          name: ['Tom', 'Jerry'],
          velocity: [2, 3],
          effort: [4, 5, 6],
          position: Float64Array.from(float64Data),
        },
        {
          header: {
            stamp: { sec: 123456, nanosec: 789 },
            frame_id: 'main frame',
          },
          name: ['Tom', 'Jerry'],
          velocity: [2, 3],
          effort: [4, 5, 6],
          position: Float64Array.from(Float64Array.from(float64Data)),
        },
      ],
    },
  ].forEach((testData) => {
    const topic = testData.topic || 'topic' + testData.type;
    testData.values.forEach((v, i) => {
      it(
        'Make sure ' + testData.type + ' use TypedArray' + ', case ' + i,
        function () {
          const MessageType = rclnodejs.require(
            testData.pkg + '/msg/' + testData.type
          );
          const msg = translator.toROSMessage(MessageType, v);
          assert(isTypedArray(msg[testData.property]));
          assert(msg[testData.property] instanceof testData.arrayType);

          msg[testData.property] = v[testData.property];
          assert(isTypedArray(msg[testData.property]));
          assert(msg[testData.property] instanceof testData.arrayType);

          const msg2 = new MessageType();
          assert(isTypedArray(msg2[testData.property]));
          assert(msg2[testData.property] instanceof testData.arrayType);
        }
      );
    });
  });

  const arrayLength = 1024;
  [
    {
      type: 'ByteMultiArray',
      arrayType: Uint8Array,
      values: arrayGen.generateValues(
        Uint8Array,
        arrayLength,
        256,
        arrayGen.positive,
        Math.floor
      ),
    },
    {
      type: 'Float32MultiArray',
      arrayType: Float32Array,
      values: arrayGen.generateValues(
        Float32Array,
        arrayLength,
        10000,
        arrayGen.negative,
        arrayGen.noRound
      ),
    },
    {
      type: 'Float64MultiArray',
      arrayType: Float64Array,
      values: arrayGen.generateValues(
        Float64Array,
        arrayLength,
        10000,
        arrayGen.negative,
        arrayGen.noRound
      ),
    },
    {
      type: 'Int8MultiArray',
      arrayType: Int8Array,
      values: arrayGen.generateValues(
        Int8Array,
        arrayLength,
        128,
        arrayGen.negative,
        Math.floor
      ),
    },
    {
      type: 'Int16MultiArray',
      arrayType: Int16Array,
      values: arrayGen.generateValues(
        Int16Array,
        arrayLength,
        32768,
        arrayGen.negative,
        Math.floor
      ),
    },
    {
      type: 'Int32MultiArray',
      arrayType: Int32Array,
      values: arrayGen.generateValues(
        Int32Array,
        arrayLength,
        2147483648,
        arrayGen.negative,
        Math.floor
      ),
    },
    {
      type: 'UInt8MultiArray',
      arrayType: Uint8Array,
      values: arrayGen.generateValues(
        Uint8Array,
        arrayLength,
        256,
        arrayGen.positive,
        Math.floor
      ),
    },
    {
      type: 'UInt16MultiArray',
      arrayType: Uint16Array,
      values: arrayGen.generateValues(
        Uint16Array,
        arrayLength,
        65536,
        arrayGen.positive,
        Math.floor
      ),
    },
    {
      type: 'UInt32MultiArray',
      arrayType: Uint32Array,
      values: arrayGen.generateValues(
        Uint32Array,
        arrayLength,
        4294967296,
        arrayGen.positive,
        Math.floor
      ),
    },

    {
      type: 'ByteMultiArray',
      arrayType: Uint8Array,
      values: arrayGen.generateValues(
        Array,
        arrayLength,
        256,
        arrayGen.positive,
        Math.floor
      ),
    },
    {
      type: 'Float32MultiArray',
      arrayType: Float32Array,
      values: arrayGen.generateValues(
        Array,
        arrayLength,
        10000,
        arrayGen.negative,
        arrayGen.noRound
      ),
    },
    {
      type: 'Float64MultiArray',
      arrayType: Float64Array,
      values: arrayGen.generateValues(
        Array,
        arrayLength,
        10000,
        arrayGen.negative,
        arrayGen.noRound
      ),
    },
    {
      type: 'Int8MultiArray',
      arrayType: Int8Array,
      values: arrayGen.generateValues(
        Array,
        arrayLength,
        128,
        arrayGen.negative,
        Math.floor
      ),
    },
    {
      type: 'Int16MultiArray',
      arrayType: Int16Array,
      values: arrayGen.generateValues(
        Array,
        arrayLength,
        32768,
        arrayGen.negative,
        Math.floor
      ),
    },
    {
      type: 'Int32MultiArray',
      arrayType: Int32Array,
      values: arrayGen.generateValues(
        Array,
        arrayLength,
        2147483648,
        arrayGen.negative,
        Math.floor
      ),
    },
    {
      type: 'UInt8MultiArray',
      arrayType: Uint8Array,
      values: arrayGen.generateValues(
        Array,
        arrayLength,
        256,
        arrayGen.positive,
        Math.floor
      ),
    },
    {
      type: 'UInt16MultiArray',
      arrayType: Uint16Array,
      values: arrayGen.generateValues(
        Array,
        arrayLength,
        65536,
        arrayGen.positive,
        Math.floor
      ),
    },
    {
      type: 'UInt32MultiArray',
      arrayType: Uint32Array,
      values: arrayGen.generateValues(
        Array,
        arrayLength,
        4294967296,
        arrayGen.positive,
        Math.floor
      ),
    },
  ].forEach((testData) => {
    const topic = testData.topic || 'topic' + testData.type;
    it('Make sure ' + testData.type + ' use TypedArray', function () {
      const MessageType = rclnodejs.require('std_msgs/msg/' + testData.type);
      const msg = translator.toROSMessage(MessageType, {
        layout: {
          dim: [{ label: 'length', size: 0, stride: 0 }],

          data_offset: 0,
        },
        data: testData.values,
      });
      assert(isTypedArray(msg.data));
      assert(msg.data instanceof testData.arrayType);

      msg.data = testData.values;
      assert(isTypedArray(msg.data));
      assert(msg.data instanceof testData.arrayType);

      const msg2 = new MessageType();
      assert(isTypedArray(msg2.data));
      assert(msg2.data instanceof testData.arrayType);
    });
  });
});

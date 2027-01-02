// Copyright (c) 2025, The Robot Web Tools Contributors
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
import sinon from 'sinon';
import rclnodejs from '../index.js';
import native from '../lib/native_loader.js';
import deallocator from '../rosidl_gen/deallocator.cjs';
import primitiveTypes from '../rosidl_gen/primitive_types.cjs';
import ref from '../third_party/ref-napi/index.js';

const { serializeMessage, deserializeMessage } = rclnodejs;

function trackSequenceReleases(sandbox) {
  const addresses = [];
  const fini = primitiveTypes.finiSequence;
  sandbox.stub(primitiveTypes, 'finiSequence').callsFake((type, sequence) => {
    const data = ref.readPointer(sequence.ref(), 0, 0);
    if (!ref.isNull(data)) addresses.push(data.hexAddress());
    fini(type, sequence);
  });
  return addresses;
}

describe('rclnodejs publisher test suite', function () {
  it('rebinds copied sequence pointers to the destination storage', function () {
    const Message = rclnodejs.require('trajectory_msgs/msg/JointTrajectory');
    const original = new Message({ points: [{ positions: [1, 2] }] });
    const fromRaw = Message.createFromRefObject(original.refObject);
    const copy = new Message();
    copy.copy(original);
    const source = original.refObject.points.data;
    for (const message of [fromRaw, copy]) {
      const points = message.refObject.points.data;
      assert.ok(!ref.isNull(points.buffer));
      assert.notStrictEqual(
        points.buffer.hexAddress(),
        source.buffer.hexAddress()
      );
      assert.notStrictEqual(
        points[0].positions.data.hexAddress(),
        source[0].positions.data.hexAddress()
      );
      assert.deepStrictEqual(
        Message.createFromRefObject(message.refObject).toPlainObject(),
        original.toPlainObject()
      );
    }
  });

  it('transfers a nested numeric sequence only once', function () {
    const Event = rclnodejs.require('rcl_interfaces/msg/ParameterEvent');
    const message = new Event({
      new_parameters: [{ value: { double_array_value: [1, 2] } }],
    });
    const buffer = serializeMessage(message, Event);
    const raw = new Event();
    const received = new Event();
    const { pkgName, subFolder, interfaceName } = Event.type();
    const values = (event) =>
      event.new_parameters.data[0].value.double_array_value;
    const storage = raw.toRawROS();
    try {
      native.deserialize(pkgName, subFolder, interfaceName, buffer, storage);
      received.deserialize(raw.refObject);
      const sequence = values(raw.refObject);
      assert.ok(ref.isNull(sequence.data));
      assert.strictEqual(sequence.size, 0);
      assert.strictEqual(sequence.capacity, 0);

      const second = new Event();
      second.deserialize(raw.refObject);
      assert.strictEqual(values(second).length, 0);
    } finally {
      Event.destroyRawROS(raw);
    }
    assert.deepStrictEqual(values(received), new Float64Array([1, 2]));
  });

  it('preserves the full unsigned byte range in char sequences', function () {
    const Message = rclnodejs.require('test_msgs/msg/UnboundedSequences');
    const values = Array.from({ length: 256 }, (_, i) => i);
    const message = new Message({ char_values: values });
    const received = deserializeMessage(
      serializeMessage(message, Message),
      Message
    );
    assert.deepStrictEqual(received.char_values, Uint8Array.from(values));
  });

  it('clears untransferred primitive sequences during raw cleanup', function () {
    const Message = rclnodejs.require('test_msgs/msg/UnboundedSequences');
    const values = {
      uint8_values: [1, 2],
      char_values: [65, 66],
      byte_values: [0, 255],
      int32_values: [-1, 42],
      int64_values: [1n, 2n],
      bool_values: [true, false],
    };
    const buffer = serializeMessage(new Message(values), Message);
    const { pkgName, subFolder, interfaceName } = Message.type();
    const raw = new Message();
    const storage = raw.toRawROS();
    const sequences = Object.keys(values).map((key) => raw.refObject[key]);
    try {
      native.deserialize(pkgName, subFolder, interfaceName, buffer, storage);
      for (const sequence of sequences) {
        assert.strictEqual(sequence.size, 2);
      }
    } finally {
      Message.destroyRawROS(raw);
    }
    for (const sequence of sequences) {
      assert.ok(ref.isNull(ref.readPointer(sequence.ref(), 0, 0)));
      assert.strictEqual(sequence.size, 0);
      assert.strictEqual(sequence.capacity, 0);
    }
  });

  it('releases all allocated compound elements after a sequence shrinks', function () {
    const Message = rclnodejs.require('trajectory_msgs/msg/JointTrajectory');
    const message = new Message({
      points: [{ positions: [1] }, { positions: [2, 3] }],
    });
    const buffer = serializeMessage(message, Message);
    const { pkgName, subFolder, interfaceName } = Message.type();
    const sandbox = sinon.createSandbox();
    const free = sandbox.spy(deallocator, 'freeStructMember');
    const released = trackSequenceReleases(sandbox);
    try {
      for (const size of [0, 1]) {
        const raw = new Message();
        const storage = raw.toRawROS();
        let expected;
        try {
          native.deserialize(
            pkgName,
            subFolder,
            interfaceName,
            buffer,
            storage
          );
          const points = raw.refObject.points;
          const data = points.data;
          data.length = points.size;
          expected = Array.from(data, (p) => p.positions.data.hexAddress());
          points.size = size;
        } finally {
          Message.destroyRawROS(raw);
        }
        assert.deepStrictEqual(released, expected);
        assert.strictEqual(free.callCount, 1);
        released.length = 0;
        free.resetHistory();
      }
    } finally {
      sandbox.restore();
    }
  });

  it('releases only untransferred numeric sequences after a conversion error', function () {
    const Scan = rclnodejs.require('sensor_msgs/msg/LaserScan');
    const scan = new Scan({ ranges: [1, 2], intensities: [3, 4] });
    const buffer = serializeMessage(scan, Scan);
    const sandbox = sinon.createSandbox();
    const error = new Error('conversion failed');
    try {
      const transfer = sandbox.stub(native, 'createArrayBufferFromAddress');
      transfer.callThrough();
      transfer.onSecondCall().throws(error);
      const released = trackSequenceReleases(sandbox);

      assert.throws(
        () => deserializeMessage(buffer, Scan),
        (err) => err === error
      );
      assert.strictEqual(transfer.callCount, 2);
      assert.deepStrictEqual(released, [transfer.secondCall.args[0]]);
    } finally {
      sandbox.restore();
    }
  });

  it('preserves fieldless message entries when forwarding sequences', function () {
    for (const name of ['BoundedSequences', 'UnboundedSequences']) {
      const Message = rclnodejs.require(`test_msgs/msg/${name}`);
      const message = new Message({ constants_values: [{}, {}] });
      const received = deserializeMessage(
        serializeMessage(message, Message),
        Message
      );
      const plain = received.toPlainObject(false);
      assert.deepStrictEqual(plain.constants_values, [{}, {}]);
      assert.strictEqual(new Message(plain).refObject.constants_values.size, 2);
    }
  });

  it('rechecks fixed and bounded lengths after in-place edits', function () {
    const Arrays = rclnodejs.require('test_msgs/msg/Arrays');
    const Bounded = rclnodejs.require('test_msgs/msg/BoundedSequences');
    for (const field of ['bool_values', 'int64_values', 'basic_types_values']) {
      const fixed = new Arrays();
      const bounded = new Bounded();
      const values = (message) =>
        field === 'basic_types_values' ? message[field].data : message[field];
      values(bounded).push(...values(fixed), values(fixed)[0]);
      values(fixed).pop();
      assert.throws(() => fixed.serialize(), RangeError);
      assert.throws(() => bounded.serialize(), RangeError);
    }
  });

  it('resizes native storage when a compound sequence grows within its bound', function () {
    const Bounded = rclnodejs.require('test_msgs/msg/BoundedSequences');
    const BasicTypes = rclnodejs.require('test_msgs/msg/BasicTypes');
    const message = new Bounded();
    message.basic_types_values.data.push(new BasicTypes({ int32_value: 42 }));
    const result = deserializeMessage(
      serializeMessage(message, Bounded),
      Bounded
    );
    assert.strictEqual(result.basic_types_values.data[0].int32_value, 42);
  });

  it('releases replaced compound sequence buffers after in-place edits', async function () {
    const Polygon = rclnodejs.require('geometry_msgs/msg/Polygon');
    const Point = rclnodejs.require('geometry_msgs/msg/Point32');
    const polygon = new Polygon({ points: [{ x: 1 }] });
    const first = new WeakRef(polygon.points._refArray.buffer);
    polygon.points.data.push(new Point({ x: 2 }));
    polygon.serialize();
    const second = new WeakRef(polygon.points._refArray.buffer);
    polygon.points.data.length = 0;
    polygon.serialize();

    await new Promise(setImmediate);
    global.gc();
    assert.strictEqual(first.deref(), undefined);
    assert.strictEqual(second.deref(), undefined);
    assert.ok(ref.isNull(polygon.refObject.points.data.buffer));
  });

  it('rechecks fixed and bounded string array lengths before writing', function () {
    const Arrays = rclnodejs.require('test_msgs/msg/Arrays');
    const fixed = new Arrays();
    assert.deepStrictEqual(fixed.string_values, ['', '', '']);
    fixed.string_values.pop();
    assert.throws(() => fixed.serialize(), RangeError);

    const Bounded = rclnodejs.require('test_msgs/msg/BoundedSequences');
    const bounded = new Bounded({ string_values: ['a', 'b', 'c'] });
    bounded.string_values.push('d');
    assert.throws(() => bounded.serialize(), RangeError);
  });

  it('validates wide string arrays after in-place edits', function () {
    const Message = rclnodejs.require('test_msgs/msg/WStrings');
    const message = new Message();
    message.array_of_wstrings.pop();
    assert.throws(() => message.serialize(), RangeError);
    message.array_of_wstrings.push('');
    message.bounded_sequence_of_wstrings.push('a', 'b', 'c', 'd');
    assert.throws(() => message.serialize(), RangeError);
    message.bounded_sequence_of_wstrings.pop();
    message.unbounded_sequence_of_wstrings.length = 1;
    assert.throws(() => message.serialize(), TypeError);
  });

  it('round-trips wide string defaults, arrays and sequences', function () {
    const Message = rclnodejs.require('test_msgs/msg/WStrings');
    const values = ['', '\u4e2d', 'A\u{1d11e}B'];
    const message = new Message({
      wstring_value: values[2],
      array_of_wstrings: values,
      bounded_sequence_of_wstrings: values,
      unbounded_sequence_of_wstrings: [...values, 'last'],
    });
    assert.strictEqual(
      message.wstring_value_default2,
      'Hell\u00f6 w\u00f6rld!'
    );
    const expected = message.toPlainObject();
    const received = deserializeMessage(
      serializeMessage(message, Message),
      Message
    );
    assert.deepStrictEqual(received.toPlainObject(), expected);
    const copy = Message.createFromRefObject(received.refObject);
    assert.deepStrictEqual(copy.toPlainObject(), expected);
    const buffer = serializeMessage(received, Message);
    assert.deepStrictEqual(
      deserializeMessage(buffer, Message).toPlainObject(),
      expected
    );
  });

  [
    {
      type: 'std_msgs/msg/String',
      value: 'Hello ROS 2.0 Serialization! \u4e2d\u{1d11e}',
    },
    {
      type: 'example_interfaces/msg/WString',
      value: 'A\u{1d11e}\u4e2d',
    },
    {
      type: 'std_msgs/msg/Int32MultiArray',
      value: {
        layout: {
          dim: [{ label: 'width', size: 2, stride: 2 }],
          data_offset: 1,
        },
        data: [0, 42, -7],
      },
    },
    {
      type: 'std_msgs/msg/MultiArrayDimension',
      value: { label: 'label name 0', size: 256, stride: 4 },
    },
    {
      type: 'geometry_msgs/msg/Point',
      value: { x: 1.5, y: 2.75, z: 3.0 },
    },
    {
      type: 'geometry_msgs/msg/Pose',
      value: {
        position: { x: 3.25, y: -2, z: 5 },
        orientation: { x: 0, y: 1, z: 0, w: 0 },
      },
    },
  ].forEach((testCase) => {
    it('Test serialize a message of type ' + testCase.type, function () {
      if (
        process.platform === 'win32' &&
        testCase.type === 'std_msgs/msg/MultiArrayDimension'
      ) {
        this.skip();
      }

      const MyMessage = rclnodejs.require(testCase.type);
      const rosMsg = new MyMessage(testCase.value);
      const expected = rosMsg.toPlainObject();
      const buffer = serializeMessage(rosMsg, MyMessage);

      assert(buffer instanceof Buffer);
      const deserializedRosMsg = deserializeMessage(buffer, MyMessage);
      assert.deepStrictEqual(deserializedRosMsg.toPlainObject(), expected);

      // Check the native view before reserialization can refresh stale fields.
      const copy = MyMessage.createFromRefObject(deserializedRosMsg.refObject);
      assert.deepStrictEqual(copy.toPlainObject(), expected);
    });
  });
});

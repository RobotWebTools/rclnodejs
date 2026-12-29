// Copyright (c) 2026, The Robot Web Tools Contributors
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
import primitiveTypes from '../rosidl_gen/primitive_types.cjs';
import ref from '../third_party/ref-napi/index.js';

describe('rosidl_gen primitive_types', function () {
  for (const [name, encoding, width] of [
    ['String', 'utf8', 1],
    ['WString', 'utf16le', 2],
  ]) {
    it(`stores and reads ${name} by its code unit count`, function () {
      const create = primitiveTypes[`create${name}`];
      const read = primitiveTypes[`read${name}`];
      for (const value of ['', 'A\0B', '\u00e9\u4e2d', '\u{1d11e}']) {
        const str = create(value);
        const bytes = Buffer.byteLength(value, encoding);
        assert.strictEqual(str.size, bytes / width);
        assert.strictEqual(str.capacity, str.size + 1);
        const data = ref.readPointer(str.ref(), 0, bytes + width);
        assert.strictEqual(data.readUInt8(bytes), 0);
        if (width === 2) assert.strictEqual(data.readUInt8(bytes + 1), 0);
        assert.strictEqual(read(str), value);
      }
      assert.throws(() => create(123), TypeError);
    });

    it(`initializes and releases ROS-owned ${name} storage`, function () {
      const Type = primitiveTypes[name.toLowerCase()];
      const str = new Type();
      primitiveTypes[`init${name}`](str.ref(), true);
      try {
        assert.strictEqual(str.size, 0);
        assert.strictEqual(str.capacity, 1);
        assert.ok(!ref.isNull(ref.readPointer(str.ref(), 0, width)));
      } finally {
        primitiveTypes[`fini${name}`](str);
      }
      assert.strictEqual(str.capacity, 0);
      assert.ok(ref.isNull(ref.readPointer(str.ref(), 0, 0)));
    });
  }

  describe('initString(str, rosOwned=true)', function () {
    it('should throw TypeError when str is a number', function () {
      assert.throws(
        () => primitiveTypes.initString(123, true),
        TypeError,
        'should provide a Node Buffer'
      );
    });

    it('should throw TypeError when str is a plain string', function () {
      assert.throws(
        () => primitiveTypes.initString('hello', true),
        TypeError,
        'should provide a Node Buffer'
      );
    });

    it('should throw TypeError when str is null', function () {
      assert.throws(
        () => primitiveTypes.initString(null, true),
        TypeError,
        'should provide a Node Buffer'
      );
    });

    it('should throw TypeError when str is undefined', function () {
      assert.throws(
        () => primitiveTypes.initString(undefined, true),
        TypeError,
        'should provide a Node Buffer'
      );
    });
  });

  describe('initString(str, rosOwned=false)', function () {
    it('should throw TypeError when str is a number', function () {
      assert.throws(
        () => primitiveTypes.initString(123),
        TypeError,
        'should provide a type of StringRefStruct'
      );
    });

    it('should throw TypeError when str is a plain string', function () {
      assert.throws(
        () => primitiveTypes.initString('hello'),
        TypeError,
        'should provide a type of StringRefStruct'
      );
    });

    it('should throw TypeError when str is a Buffer', function () {
      assert.throws(
        () => primitiveTypes.initString(Buffer.alloc(10)),
        TypeError,
        'should provide a type of StringRefStruct'
      );
    });

    it('should throw TypeError when str is null', function () {
      assert.throws(
        () => primitiveTypes.initString(null),
        TypeError,
        'should provide a type of StringRefStruct'
      );
    });

    it('should initialize a valid StringRefStruct', function () {
      const str = new primitiveTypes.string();
      primitiveTypes.initString(str);
      assert.strictEqual(str.size, 0);
      assert.strictEqual(str.capacity, 1);
    });
  });
});

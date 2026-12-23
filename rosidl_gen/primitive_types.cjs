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

const ref = require('../third_party/ref-napi');
const StructType = require('../third_party/ref-struct-di')(ref);
const rclnodejs = require('../lib/native_loader.js').default;

const StringRefStruct = StructType({
  data: ref.types.CString,
  size: ref.types.size_t,
  capacity: ref.types.size_t,
});

const WStringRefStruct = StructType({
  data: ref.refType(ref.types.uint16),
  size: ref.types.size_t,
  capacity: ref.types.size_t,
});

function createString(value) {
  if (typeof value !== 'string') {
    throw new TypeError('Expected a string');
  }
  const size = Buffer.byteLength(value);
  return new StringRefStruct({ data: value, size, capacity: size + 1 });
}

function createWString(value) {
  if (typeof value !== 'string') {
    throw new TypeError('Expected a string for wstring');
  }
  const data = Buffer.from(value + '\0', 'utf16le');
  if (ref.endianness === 'BE') data.swap16();
  return new WStringRefStruct({
    data,
    size: value.length,
    capacity: value.length + 1,
  });
}

function createStringArray(
  values,
  createElement,
  maxLength = Infinity,
  isFixed = false
) {
  if (!Array.isArray(values)) {
    throw new TypeError('Expected an array of strings');
  }
  if (isFixed ? values.length !== maxLength : values.length > maxLength) {
    throw new RangeError('Invalid string array length');
  }
  return Array.from(values, createElement);
}

function readString(str) {
  if (str.size === 0) return '';
  return ref
    .readPointer(str.ref(), StringRefStruct.fields.data.offset, str.size)
    .toString('utf-8');
}

function readWString(str) {
  if (str.size === 0) return '';
  const byteLength = str.size * ref.types.uint16.size;
  return ref.reinterpret(str.data, byteLength).toString('ucs2');
}

function stringInitializer(Struct, unitSize, init) {
  return (str, own = false) => {
    if (own) {
      if (!Buffer.isBuffer(str) || str.length < Struct.size) {
        throw new TypeError('Expected a Node Buffer for ROS string storage');
      }
      init(str);
      return;
    }
    if (!(str instanceof Struct)) {
      throw new TypeError('Expected a ROS string struct');
    }
    str.data = Buffer.alloc(unitSize);
    str.size = 0;
    str.capacity = 1;
  };
}

function finiString(str) {
  rclnodejs.finiString(ref.ref(str.ref()));
}

function finiWString(str) {
  rclnodejs.finiWString(ref.ref(str.ref()));
}

function finiStringSequence(sequence) {
  rclnodejs.finiStringSequence(ref.ref(sequence.ref()));
}

function finiWStringSequence(sequence) {
  rclnodejs.finiWStringSequence(ref.ref(sequence.ref()));
}

function finiRosidlBuffer(sequence) {
  // ROS checks owns_rosidl_buffer, including for buffers with zero capacity.
  rclnodejs.finiRosidlBuffer(ref.ref(sequence.ref()));
}

module.exports = {
  bool: ref.types.bool,
  int8: ref.types.int8,
  uint8: ref.types.uint8,
  int16: ref.types.int16,
  uint16: ref.types.uint16,
  int32: ref.types.int32,
  uint32: ref.types.uint32,
  int64: ref.types.int64,
  uint64: ref.types.uint64,
  float64: ref.types.double,
  float32: ref.types.float,
  char: ref.types.char,
  byte: ref.types.byte,
  string: StringRefStruct,
  wstring: WStringRefStruct,
  createString,
  createWString,
  createStringArray,
  readString,
  readWString,
  initString: stringInitializer(StringRefStruct, 1, rclnodejs.initString),
  initWString: stringInitializer(
    WStringRefStruct,
    ref.types.uint16.size,
    rclnodejs.initWString
  ),
  finiString,
  finiWString,
  finiStringSequence,
  finiWStringSequence,
  finiRosidlBuffer,
};

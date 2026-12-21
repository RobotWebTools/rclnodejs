'use strict';

const ref = require('../third_party/ref-napi');
const StructType = require('../third_party/ref-struct-di')(ref);
const rclnodejs = require('../lib/native_loader.js').default;
const DistroUtils = require('../lib/distro.js').default;
const translator = require('./message_translator.cjs');

function sequenceType(data) {
  const fields = {
    data,
    size: ref.types.size_t,
    capacity: ref.types.size_t,
  };
  if (DistroUtils.getDistroId() >= DistroUtils.DistroId.LYRICAL) {
    fields.is_rosidl_buffer = ref.types.bool;
    fields.owns_rosidl_buffer = ref.types.bool;
  }
  return StructType(fields);
}

function typedArrayType(TypedArray, elementType) {
  const Sequence = sequenceType(ref.refType(elementType));

  return class PrimitiveArray {
    static refObjectType = Sequence;
    static useTypedArray = true;
    static isROSArray = true;

    constructor(size = 0) {
      this._resize(size);
    }

    _resize(size) {
      if (typeof size !== 'number') {
        throw new TypeError('Array size must be a number');
      }
      if (size < 0) {
        throw new RangeError('Array size must be non-negative');
      }
      this._wrappers = new TypedArray(size);
      this._refObject = new Sequence({ size, capacity: size });
    }

    get data() {
      return this._wrappers;
    }

    get size() {
      return this._wrappers.length;
    }

    set size(value) {
      this._resize(value);
    }

    get capacity() {
      return this.size;
    }

    set capacity(value) {
      this._resize(value);
    }

    get refObject() {
      return this._refObject;
    }

    get classType() {
      return this.constructor;
    }

    fill(values) {
      translator.assertNoObjectElements(values);
      this._wrappers = Array.isArray(values) ? new TypedArray(values) : values;
    }

    freeze() {
      this._refObject.size = this.size;
      this._refObject.capacity = this.size;
      this._refObject.data = this.size ? Buffer.copyBytesFrom(this.data) : null;
    }

    toRawROS() {
      return this._refObject.ref();
    }

    copyRefObject(refObject) {
      this._refObject = refObject;
      const buffer = refObject.size
        ? rclnodejs.createArrayBufferFromAddress(
            refObject.data.hexAddress(),
            refObject.size * elementType.size
          )
        : new ArrayBuffer(0);
      this._wrappers = new TypedArray(buffer);
    }

    copy(other) {
      if (!(other instanceof this.constructor)) {
        throw new TypeError('Expected an array of the same type');
      }
      this._resize(other.size);
      this._wrappers.set(other.data);
    }

    static freeArray() {}

    toPlainObject() {
      return Array.from(this.data);
    }
  };
}

const primitiveArrays = {
  int8: typedArrayType(Int8Array, ref.types.int8),
  uint8: typedArrayType(Uint8Array, ref.types.uint8),
  int16: typedArrayType(Int16Array, ref.types.int16),
  uint16: typedArrayType(Uint16Array, ref.types.uint16),
  int32: typedArrayType(Int32Array, ref.types.int32),
  uint32: typedArrayType(Uint32Array, ref.types.uint32),
  float32: typedArrayType(Float32Array, ref.types.float),
  float64: typedArrayType(Float64Array, ref.types.double),
  char: typedArrayType(Int8Array, ref.types.int8),
  byte: typedArrayType(Uint8Array, ref.types.uint8),
};

function forMessage(MessageArray, type) {
  const PrimitiveArray = primitiveArrays[type];
  if (PrimitiveArray) {
    return class extends PrimitiveArray {
      static elementType = MessageArray.elementType;
    };
  }

  const Sequence = sequenceType(MessageArray.refObjectType.fields.data.type);
  return class extends MessageArray {
    static refObjectType = Sequence;

    fill(values) {
      translator.assertNoObjectElements(values);
      this.size = values.length;
      for (let index = 0; index < values.length; ++index) {
        this.data[index].data = values[index];
      }
    }
  };
}

module.exports = { ...primitiveArrays, forMessage };

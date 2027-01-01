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

'use strict';

function getPrimitiveNameByType(type) {
  if (type.type === 'bool') {
    return 'Bool';
  } else if (type.type === 'int8') {
    return 'Int8';
  } else if (type.type === 'uint8') {
    return 'UInt8';
  } else if (type.type === 'int16') {
    return 'Int16';
  } else if (type.type === 'uint16') {
    return 'UInt16';
  } else if (type.type === 'int32') {
    return 'Int32';
  } else if (type.type === 'uint32') {
    return 'UInt32';
  } else if (type.type === 'int64') {
    return 'Int64';
  } else if (type.type === 'uint64') {
    return 'UInt64';
  } else if (type.type === 'float64') {
    return 'Float64';
  } else if (type.type === 'float32') {
    return 'Float32';
  } else if (type.type === 'char') {
    return 'Char';
  } else if (type.type === 'byte') {
    return 'Byte';
  } else if (type.type === 'string') {
    return 'String';
  } else if (type.type === 'wstring') {
    return 'WString';
  } else {
    return '';
  }
}

function getTypedArrayName(type) {
  const t = type.type.toLowerCase();
  let typedArrayName = null;

  switch (t) {
    case 'byte':
    case 'octet':
    case 'uint8':
      typedArrayName = 'Uint8Array';
      break;
    case 'char':
    case 'int8':
      typedArrayName = 'Int8Array';
      break;
    case 'int16':
    case 'short':
      typedArrayName = 'Int16Array';
      break;
    case 'uint16':
    case 'unsigned short':
      typedArrayName = 'Uint16Array';
      break;
    case 'int32':
    case 'long':
      typedArrayName = 'Int32Array';
      break;
    case 'uint32':
    case 'unsigned long':
      typedArrayName = 'Uint32Array';
      break;
    case 'float':
    case 'float32':
      typedArrayName = 'Float32Array';
      break;
    case 'double':
    case 'float64':
      typedArrayName = 'Float64Array';
      break;
    default:
      typedArrayName = '';
  }
  return typedArrayName;
}

/**
 * On Node.js, the ArrayBuffer backing each TypedArray below can take ownership
 * of a nonempty ROS-owned sequence, bounded or unbounded. Fixed-size arrays
 * are copied because their data is embedded in the ROS message struct and
 * cannot be freed separately. Borrowed sequences are also copied.
 *
 * In ROS `.msg`, `.srv`, and `.action` files, `char` is an alias for `uint8`.
 * ROS `char[]` becomes `sequence<uint8>` in the generated `.idl` file, so it
 * stays unsigned in both generation modes. A `sequence<char>` declared
 * directly in an `.idl` file maps to `Int8Array` instead.
 *
 * | Field type               | JavaScript TypedArray |
 * | ------------------------ | --------------------- |
 * | `int8[]`                 | `Int8Array`           |
 * | `uint8[]`                | `Uint8Array`          |
 * | `int16[]`                | `Int16Array`          |
 * | `uint16[]`               | `Uint16Array`         |
 * | `int32[]`                | `Int32Array`          |
 * | `uint32[]`               | `Uint32Array`         |
 * | `float32[]`              | `Float32Array`        |
 * | `float64[]`              | `Float64Array`        |
 * | `byte[]`                 | `Uint8Array`          |
 * | `char[]` (ROS `.msg`)    | `Uint8Array`          |
 * | `char[]` (native `.idl`) | `Int8Array`           |
 */
const typedArrayType = [
  'int8',
  'uint8',
  'int16',
  'uint16',
  'int32',
  'uint32',
  'float64',
  'float32',
  'char',
  'byte',
];

function isPrimitiveWrapper(spec) {
  if (spec.fields.length !== 1) {
    // A primitive wrapper has exactly one field.
    return false;
  }

  const [field] = spec.fields;
  if (field?.name !== 'data') {
    // ROS primitive wrappers expose their value through the data field.
    return false;
  }

  const fieldType = field.type;
  if (fieldType?.isPrimitiveType !== true || fieldType.isArray) {
    // The wrapped value must be a scalar primitive, not a message or array.
    return false;
  }

  const isIdlChar = spec.msgName === 'Char' && fieldType.type === 'uint8';
  // The name must match the primitive, except that IDL represents Char as uint8.
  return isIdlChar || getPrimitiveNameByType(fieldType) === spec.msgName;
}

function isTypedArrayType(type) {
  return type.isPrimitiveType && typedArrayType.includes(type.type);
}

function isStringType(type) {
  return (
    type.isPrimitiveType && (type.type === 'string' || type.type === 'wstring')
  );
}

function isBigInt(type) {
  return (
    type.isPrimitiveType && (type.type === 'int64' || type.type === 'uint64')
  );
}

function getModuleNameByType(type, messageInfo) {
  if (
    messageInfo &&
    messageInfo.subFolder === 'action' &&
    messageInfo.pkgName === type.pkgName &&
    (type.type.endsWith('_Goal') ||
      type.type.endsWith('_Result') ||
      type.type.endsWith('_Feedback'))
  ) {
    return type.pkgName + '__action__' + type.type;
  }

  // ServiceEventInfo is a message even when referenced by a service event.
  if (
    messageInfo &&
    messageInfo.isServiceEvent &&
    type.type !== 'ServiceEventInfo'
  ) {
    return type.pkgName + `__${messageInfo.subFolder}__` + type.type;
  }
  return type.pkgName + '__msg__' + type.type;
}

function extractMemberNames(fields) {
  const memberNames = [];
  fields.forEach((field) => {
    memberNames.push(field.name);
  });
  return JSON.stringify(memberNames);
}

/**
 * Generate a JavaScript message class and its array wrapper.
 * @param {Object} data - Template data
 * @param {Object} data.spec - Message specification
 * @param {Object} data.messageInfo - Message information (pkgName, subFolder, interfaceName, isServiceEvent)
 * @param {string} data.json - JSON string of spec
 * @param {boolean} data.isDebug - Debug flag
 * @returns {string} Generated JavaScript code
 */
function generateMessage(data) {
  const spec = data.spec;
  const messageInfo = data.messageInfo;
  const json = data.json;
  const isDebug = data.isDebug;
  const isPrimitiveWrapperMessage = isPrimitiveWrapper(spec);

  const objectWrapper = spec.msgName + 'Wrapper';
  const arrayWrapper = spec.msgName + 'ArrayWrapper';
  const refObjectType = spec.msgName + 'RefStruct';
  const refObjectArrayType = spec.msgName + 'RefStructArray';
  const refArrayType = spec.msgName + 'RefArray';
  const compactMsgDefJSON = JSON.stringify(JSON.parse(json));

  // rosidl_generator_c reserves one byte for empty structs, not a public field.
  const refFields = spec.fields.length
    ? spec.fields
    : [
        {
          name: '_dummy',
          type: { type: 'uint8', isPrimitiveType: true, isArray: false },
        },
      ];

  // ROS 2 Rolling (ros2/rosidl#941) added is_rosidl_buffer / owns_rosidl_buffer
  // to every primitive sequence struct. Lyrical inherits the same ABI change.
  // lib/distro.js is an ES module; require() returns its namespace, so unwrap .default.
  const DistroUtils = require('../../lib/distro.js').default;
  const needsRosidlBufferFields =
    DistroUtils.getDistroId() >= DistroUtils.DistroId.LYRICAL;

  const imports = new Set();
  const sequences = new Map();
  for (const { type } of spec.fields) {
    if (!type.isPrimitiveType) {
      const moduleName = getModuleNameByType(type, messageInfo);
      imports.add(
        `const ${moduleName}Wrapper = require('../../generated/${type.pkgName}/${moduleName}.js');`
      );
    } else if (type.isArray && !type.isFixedSizeArray) {
      sequences.set(type.type, type);
    }
  }

  function getWrapperNameByType(type) {
    return getModuleNameByType(type, messageInfo) + 'Wrapper';
  }

  function generatePrimitiveSequenceType(type) {
    const element = `primitiveTypes.${type.type}`;
    return `const ${type.type}Sequence = StructType({
  data: ${isTypedArrayType(type) ? `ref.refType(${element})` : `ArrayType(${element})`},
  size: ref.types.size_t,
  capacity: ref.types.size_t,
${
  needsRosidlBufferFields
    ? `  is_rosidl_buffer: ref.types.bool,
  owns_rosidl_buffer: ref.types.bool,`
    : ''
}
});`;
  }

  function copyPrimitiveArray({ name, type }) {
    const source = `other._${name}Array`;
    const copy = isTypedArrayType(type)
      ? `new ${getTypedArrayName(type)}(${source})`
      : `${source}.slice()`;
    return `    this._${name}Array = ${copy};`;
  }

  /**
   * Generates code for deserialize() and copyRefObject() to read fixed-size
   * primitive arrays and sequences. A TypedArray can take ownership of a ROS
   * sequence buffer, but must copy borrowed data to avoid freeing it.
   * Opaque ROSIDL backend buffers are rejected; subscriptions are CPU-only.
   */
  function readPrimitiveArray({ name, type }) {
    if (isTypedArrayType(type)) {
      const TypedArray = getTypedArrayName(type);
      if (type.isFixedSizeArray) {
        return `    this._${name}Array = ${TypedArray}.from(refObject.${name}.toArray());`;
      }
      return `    {
      // ROS 2 represents variable-length arrays as Sequence structs in C.
      const sequence = refObject.${name};
      if (sequence.is_rosidl_buffer) {
        throw new TypeError('ROSIDL buffer-backed sequences are not supported');
      }
      const { data, size } = sequence;
      const byteLength = size * ${TypedArray}.BYTES_PER_ELEMENT;
      if (takeOwnership && size) {
        const buffer = rclnodejs.createArrayBufferFromAddress(data.hexAddress(), byteLength);
        sequence.data = null;
        sequence.size = 0;
        sequence.capacity = 0;
        this._${name}Array = new ${TypedArray}(buffer);
      } else {
        this._${name}Array = new ${TypedArray}(size);
        if (size) data.copy(Buffer.from(this._${name}Array.buffer), 0, 0, byteLength);
      }
    }`;
    }
    let convert = '';
    if (isStringType(type)) {
      convert = `, primitiveTypes.read${getPrimitiveNameByType(type)}`;
    } else if (isBigInt(type)) {
      convert = ', BigInt';
    }
    const array = type.isFixedSizeArray
      ? `refObject.${name}`
      : `refObject.${name}.data`;
    const length = type.isFixedSizeArray
      ? type.arraySize
      : `refObject.${name}.size`;
    return `    {
      const data = ${array};
      data.length = ${length};
      this._${name}Array = Array.from(data${convert});
    }`;
  }

  /**
   * Generates prepareRefObject() code for bounded and unbounded primitive sequences.
   * The message keeps the backing buffers alive during serialization. When
   * receiving data, it starts with an empty sequence for ROS to populate.
   */
  function writePrimitiveArray({ name, type }) {
    let write;
    if (isTypedArrayType(type)) {
      write = 'sequence.data = Buffer.copyBytesFrom(values);';
    } else if (type.type === 'bool') {
      write = 'sequence.data = Array.from(values, Boolean);';
    } else if (isStringType(type)) {
      const bound = type.isUpperBound ? `, ${type.arraySize}` : '';
      write = `sequence.strings = primitiveTypes.createStringArray(values, primitiveTypes.create${getPrimitiveNameByType(type)}${bound});
        sequence.data = sequence.strings;`;
    } else if (isBigInt(type)) {
      write = `sequence.data = Array.from(values, (value) => {
          if (typeof value !== 'bigint') throw new TypeError('data must be type of bigint');
          return value.toString();
        });`;
    } else {
      write = 'sequence.data = values;';
    }
    return `    {
      const values = rosOwned ? [] : this._${name}Array;
      const sequence = new ${type.type}Sequence({ size: values.length, capacity: values.length });
      if (values.length) {
        translator.assertPrimitiveArray(values);
        ${write}
      }
      this._wrapperFields.${name} = sequence;
      this._refObject.${name} = sequence;
    }`;
  }

  function generateWrapperClass() {
    return `class ${objectWrapper} {
  constructor(other) {
    this._initialize();
    this._setDefaults();

    if (typeof other === 'object' && other._refObject) {
      this.copy(other);
    } else if (typeof other !== 'undefined') {
      translator.constructFromPlanObject(this, other);
    }
    this.prepareRefObject(/*rosOwned=*/ false);
  }

  _setDefaults() {
${spec.fields
  .map((field) => {
    if (isStringType(field.type) && !field.type.isArray) {
      return `    this.${field.name} = ${JSON.stringify(field.default_value ?? '')};`;
    }
    if (
      field.type.isPrimitiveType &&
      !field.type.isArray &&
      field.default_value
    ) {
      // The parser represents unsafe integers as decimal strings for ref-napi.
      return `    this._refObject.${field.name} = ${JSON.stringify(field.default_value)};`;
    } else if (
      field.type.isPrimitiveType &&
      !isTypedArrayType(field.type) &&
      field.default_value
    ) {
      if (isBigInt(field.type)) {
        return `    this._${field.name}Array = ${JSON.stringify(field.default_value)}.map((num) => BigInt(num));`;
      } else {
        return `    this._${field.name}Array = ${JSON.stringify(field.default_value)};`;
      }
    } else if (
      field.type.isPrimitiveType &&
      isTypedArrayType(field.type) &&
      field.default_value
    ) {
      return `    this._${field.name}Array = ${getTypedArrayName(field.type)}.from(${JSON.stringify(field.default_value)});`;
    }
    return '';
  })
  .filter((line) => line)
  .join('\n')}
  }

  _initialize() {
    this._wrapperFields = {};
    this._refObject = new ${refObjectType}();
${spec.fields
  .map((field) => {
    if (field.type.isArray) {
      const size = field.type.isFixedSizeArray ? field.type.arraySize : 0;
      if (!field.type.isPrimitiveType) {
        return `    this._wrapperFields.${field.name} = new ${getWrapperNameByType(field.type)}.ArrayType(${size});`;
      }
      if (isTypedArrayType(field.type)) {
        return `    this._${field.name}Array = new ${getTypedArrayName(field.type)}(${size});`;
      }
      if (!field.type.isFixedSizeArray) {
        return `    this._${field.name}Array = [];`;
      }
      const initial = isStringType(field.type)
        ? "''"
        : isBigInt(field.type)
          ? '0n'
          : 'false';
      return `    this._${field.name}Array = new Array(${size}).fill(${initial});`;
    } else if (!field.type.isPrimitiveType) {
      return `    this._wrapperFields.${field.name} = new ${getWrapperNameByType(field.type)}();`;
    }
    return '';
  })
  .filter((line) => line)
  .join('\n')}
  }

  static createFromRefObject(refObject) {
    const self = new ${objectWrapper}();
    self.copyRefObject(refObject);
    self.prepareRefObject(/*rosOwned=*/ false);
    return self;
  }

  static createArray() {
    return new ${arrayWrapper}();
  }

  static get ArrayType() {
    return ${arrayWrapper};
  }

  static get refObjectArrayType() {
    return ${refObjectArrayType};
  }

  static get refObjectType() {
    return ${refObjectType};
  }

  toRawROS() {
    this.prepareRefObject(/*rosOwned=*/ true);
    return this._refObject.ref();
  }

  prepareRefObject(rosOwned) {
${generatePrepareRefObjectMethod()}
    this._refObject[rosOwnedKey] = rosOwned;
  }

  serialize() {
    this.prepareRefObject(/*rosOwned=*/ false);
    return this._refObject.ref();
  }

  deserialize(refObject) {
    const takeOwnership = refObject[rosOwnedKey] === true;
${spec.fields
  .map((field) => {
    if (field.type.isArray && field.type.isPrimitiveType) {
      return readPrimitiveArray(field);
    } else if (
      field.type.isArray &&
      !field.type.isPrimitiveType &&
      field.type.isFixedSizeArray
    ) {
      return `    this._refObject.${field.name} = refObject.${field.name};
    this._wrapperFields.${field.name}.size = ${field.type.arraySize};
    for (let i = 0; i < ${field.type.arraySize}; i++) {
      this._wrapperFields.${field.name}.data[i].copyRefObject(refObject.${field.name}[i], takeOwnership);
    }`;
    } else if (field.type.isArray || !field.type.isPrimitiveType) {
      return `    this._wrapperFields.${field.name}.copyRefObject(refObject.${field.name}, takeOwnership);`;
    } else if (isStringType(field.type)) {
      return `    this.${field.name} = primitiveTypes.read${getPrimitiveNameByType(field.type)}(refObject.${field.name});`;
    } else if (field.type.isPrimitiveType) {
      return `    this._refObject.${field.name} = refObject.${field.name};`;
    }
    return '';
  })
  .filter((line) => line)
  .join('\n')}
  }

  toPlainObject(enableTypedArray) {
    return translator.toPlainObject(this, enableTypedArray);
  }

  static freeStruct(refObject) {
${generateFreeStructMethod()}
  }

  static destroyRawROS(msg) {
    if (!msg._refObject[rosOwnedKey]) return;
    msg.refObject[rosOwnedKey] = false;
    ${objectWrapper}.freeStruct(msg.refObject);
  }

  static type() {
    return {pkgName: '${messageInfo.pkgName}', subFolder: '${messageInfo.subFolder}', interfaceName: '${messageInfo.interfaceName}'};
  }

  static isPrimitive() {
    return ${isPrimitiveWrapperMessage};
  }

  static get isROSArray() {
    return false;
  }

  get refObject() {
    // A shallow struct copy inherits pointers but not the ownership marker.
    if (!(rosOwnedKey in this._refObject)) this.prepareRefObject(/*rosOwned=*/ false);
    return this._refObject;
  }

${generateGettersSetters()}

  copyRefObject(refObject, takeOwnership = false) {
    this._refObject = new ${refObjectType}(refObject.toObject());

${spec.fields
  .map((field) => {
    if (field.type.isArray && field.type.isPrimitiveType) {
      return readPrimitiveArray(field);
    } else if (isStringType(field.type)) {
      return `    this.${field.name} = primitiveTypes.read${getPrimitiveNameByType(field.type)}(refObject.${field.name});`;
    } else if (
      field.type.isArray &&
      !field.type.isPrimitiveType &&
      field.type.isFixedSizeArray
    ) {
      return `    this._refObject.${field.name} = refObject.${field.name};
    this._wrapperFields.${field.name}.size = ${field.type.arraySize};
    for (let i = 0; i < ${field.type.arraySize}; i++) {
      this._wrapperFields.${field.name}.data[i].copyRefObject(refObject.${field.name}[i], takeOwnership);
    }`;
    } else if (!field.type.isPrimitiveType) {
      return `    this._wrapperFields.${field.name}.copyRefObject(refObject.${field.name}, takeOwnership);`;
    }
    return '';
  })
  .filter((line) => line)
  .join('\n')}
  }

  copy(other) {
    if (!(other instanceof ${objectWrapper})) {
      throw new TypeError('Expected a ${spec.msgName} message');
    }
    this._refObject = new ${refObjectType}(other._refObject.toObject());

${spec.fields
  .map((field) => {
    if (field.type.isArray && field.type.isPrimitiveType) {
      return copyPrimitiveArray(field);
    } else if (isStringType(field.type)) {
      return `    this.${field.name} = other.${field.name};`;
    } else if (!field.type.isPrimitiveType) {
      return `    this._wrapperFields.${field.name}.copy(other._wrapperFields.${field.name});`;
    }
    return '';
  })
  .filter((line) => line)
  .join('\n')}
  }

  static get classType() {
    return ${objectWrapper};
  }

  static get ROSMessageDef() {
    return ${compactMsgDefJSON};
  }

  hasMember(name) {
    const memberNames = ${extractMemberNames(spec.fields)};
    return memberNames.includes(name);
  }
}`;
  }

  function generateArrayLengthCheck({ name, type }, length) {
    if (type.isFixedSizeArray) {
      return `    if (${length} !== ${type.arraySize}) {
      throw new RangeError('The length of the array must be ${type.arraySize}.');
    }
`;
    }
    if (type.isUpperBound) {
      return `    if (${length} > ${type.arraySize}) {
      throw new RangeError('The length of array ${name} must be <= ${type.arraySize}.');
    }
`;
    }
    return '';
  }

  function generatePrepareRefObjectMethod() {
    // Arrays may have changed since assignment. createStringArray checks strings.
    const checks = spec.fields
      .filter(({ type }) => type.isArray && !isStringType(type))
      .map((field) => {
        const length = field.type.isPrimitiveType
          ? `this._${field.name}Array.length`
          : `this._wrapperFields.${field.name}.size`;
        return generateArrayLengthCheck(field, length);
      })
      .join('');
    const fields = spec.fields
      .map((field) => {
        if (isStringType(field.type) && !field.type.isArray) {
          // Only ROS-owned storage needs the native initializer. For JS-owned
          // strings, the setter relies on CString or createWString to append
          // a NUL terminator, even for '' (size 0, capacity 1).
          return `    if (rosOwned) primitiveTypes.init${getPrimitiveNameByType(field.type)}(this._refObject.${field.name}.ref(), rosOwned);`;
        }
        if (
          field.type.isArray &&
          field.type.isPrimitiveType &&
          !isTypedArrayType(field.type) &&
          field.type.isFixedSizeArray
        ) {
          if (isStringType(field.type)) {
            const typeName = getPrimitiveNameByType(field.type);
            return `    if (rosOwned) {
      for (let index = 0; index < ${field.type.arraySize}; index++) {
        primitiveTypes.init${typeName}(this._refObject.${field.name}[index].ref(), rosOwned);
      }
    } else {
      this._wrapperFields.${field.name} = primitiveTypes.createStringArray(this._${field.name}Array, primitiveTypes.create${typeName}, ${field.type.arraySize}, true);
      this._refObject.${field.name} = this._wrapperFields.${field.name};
    }`;
          } else if (isBigInt(field.type)) {
            return `    this._refObject.${field.name} = this._${field.name}Array.map((num) => num.toString());`;
          } else {
            return `    translator.assertPrimitiveArray(this._${field.name}Array);
    this._refObject.${field.name} = this._${field.name}Array;`;
          }
        } else if (
          field.type.isArray &&
          field.type.isPrimitiveType &&
          isTypedArrayType(field.type) &&
          field.type.isFixedSizeArray
        ) {
          return `    this._refObject.${field.name} = Array.from(this._${field.name}Array);`;
        } else if (field.type.isArray && field.type.isPrimitiveType) {
          return writePrimitiveArray(field);
        } else if (
          field.type.isArray &&
          !field.type.isPrimitiveType &&
          field.type.isFixedSizeArray
        ) {
          return `    for (let i = 0; i < ${field.type.arraySize}; i++) {
      const item = this._wrapperFields.${field.name}.data[i];
      if (!(item instanceof ${getWrapperNameByType(field.type)})) {
        throw new TypeError('Unexpected ROS message type for field ${field.name}');
      }
      item.prepareRefObject(rosOwned);
      this._refObject.${field.name}[i] = item.refObject;
    }`;
        } else if (field.type.isArray || !field.type.isPrimitiveType) {
          let result = '';
          if (field.type.isArray) {
            result += `    if (rosOwned) {
      this._wrapperFields.${field.name}.fill([]);
    }
`;
          }
          result += `    this._wrapperFields.${field.name}.prepareRefObject(rosOwned);
    this._refObject.${field.name} = this._wrapperFields.${field.name}.refObject;`;
          return result;
        }
        return '';
      })
      .filter((line) => line)
      .join('\n');
    return checks + fields;
  }

  function generateFreeStructMethod() {
    return spec.fields
      .map((field) => {
        if (isStringType(field.type)) {
          const typeName = getPrimitiveNameByType(field.type);
          if (!field.type.isArray) {
            return `    primitiveTypes.fini${typeName}(refObject.${field.name});`;
          }
          if (field.type.isFixedSizeArray) {
            return `    for (let index = 0; index < ${field.type.arraySize}; index++) {
      primitiveTypes.fini${typeName}(refObject.${field.name}[index]);
    }`;
          }
          return `    primitiveTypes.fini${typeName}Sequence(refObject.${field.name});`;
        }
        if (
          field.type.isArray &&
          !field.type.isFixedSizeArray &&
          field.type.isPrimitiveType
        ) {
          if (field.type.type === 'uint8') {
            return `    primitiveTypes.finiUInt8Sequence(refObject.${field.name});`;
          }
          return `    if (refObject.${field.name}.capacity !== 0) {
      deallocator.freeStructMember(refObject.${field.name}, ${field.type.type}Sequence, 'data');
    }`;
        } else if (field.type.isArray && !field.type.isFixedSizeArray) {
          return `    if (refObject.${field.name}.capacity !== 0) {
      ${getWrapperNameByType(field.type)}.ArrayType.freeArray(refObject.${field.name});
      deallocator.freeStructMember(refObject.${field.name}, ${getWrapperNameByType(field.type)}.refObjectArrayType, 'data');
    }`;
        } else if (
          field.type.isArray &&
          !field.type.isPrimitiveType &&
          field.type.isFixedSizeArray
        ) {
          return `    for (let i = 0; i < ${field.type.arraySize}; i++) {
      ${getWrapperNameByType(field.type)}.freeStruct(refObject.${field.name}[i]);
    }`;
        } else if (!field.type.isPrimitiveType) {
          return `    ${getWrapperNameByType(field.type)}.freeStruct(refObject.${field.name});`;
        }
        return '';
      })
      .filter((line) => line)
      .join('\n');
  }

  function generateGettersSetters() {
    return spec.fields
      .map(
        (field) => `  get ${field.name}() {
${generateGetter(field)}
  }

  set ${field.name}(value) {
${generateSetter(field)}
  }`
      )
      .join('\n\n');
  }

  function generateGetter(field) {
    if (!field.type.isPrimitiveType) {
      return `    return this._wrapperFields.${field.name};`;
    } else if (field.type.isArray) {
      return `    return this._${field.name}Array;`;
    } else if (isStringType(field.type)) {
      return `    return primitiveTypes.read${getPrimitiveNameByType(field.type)}(this._refObject.${field.name});`;
    } else if (isBigInt(field.type)) {
      return `    return BigInt(this._refObject.${field.name});`;
    } else {
      return `    return this._refObject.${field.name};`;
    }
  }

  function generateSetter(field) {
    let result = '';

    if (field.type.isArray && field.type.isPrimitiveType) {
      result += `    translator.assertPrimitiveArray(value);
`;
    }
    if (field.type.isArray) {
      result += generateArrayLengthCheck(field, 'value.length');
    }

    if (field.type.isArray && field.type.isPrimitiveType) {
      const TypedArray = getTypedArrayName(field.type);
      const values = isTypedArrayType(field.type)
        ? `value instanceof ${TypedArray} ? value : new ${TypedArray}(value)`
        : 'value';
      result += `    this._${field.name}Array = ${values};`;
    } else if (field.type.isArray && !field.type.isPrimitiveType) {
      result += `    this._wrapperFields.${field.name}.fill(value);`;
    } else if (!field.type.isPrimitiveType && !field.type.isArray) {
      result += `    if (value instanceof ${getWrapperNameByType(field.type)}) {
      this._wrapperFields.${field.name}.copy(value);
    } else {
      this._wrapperFields.${field.name}.copy(new ${getWrapperNameByType(field.type)}(value));
    }`;
    } else if (isStringType(field.type)) {
      result += `    this._wrapperFields.${field.name} = primitiveTypes.create${getPrimitiveNameByType(field.type)}(value);
    this._refObject.${field.name} = this._wrapperFields.${field.name};`;
    } else if (isBigInt(field.type)) {
      result += `    if (typeof value !== "bigint") {
      throw new TypeError('${field.name} must be type of bigint');
    }
    this._refObject.${field.name} = value.toString();`;
    } else {
      result += `    this._refObject.${field.name} = value;`;
    }

    return result;
  }

  function generateArrayWrapperClass() {
    return `class ${arrayWrapper} {
  constructor(size = 0) {
    this._resize(size);
  }

  toRawROS() {
    return this._refObject.ref();
  }

  fill(values) {
    if (!Array.isArray(values) || values.some((value) =>
      value === null || typeof value !== 'object' || Array.isArray(value) || ArrayBuffer.isView(value) ||
      (value._refObject && !(value instanceof ${objectWrapper}))
    )) {
      throw new TypeError('Expected an array of ${spec.msgName} message objects');
    }
    // A nested conversion can throw. Keep the current entries until all copies succeed.
    const wrappers = Array.from(values, (value) => {
      const message = value instanceof ${objectWrapper} ? value : new ${objectWrapper}(value);
      const wrapper = new ${objectWrapper}();
      wrapper.copy(message);
      return wrapper;
    });
    this._allocateStorage(wrappers.length);
    this._wrappers = wrappers;
  }

  prepareRefObject(rosOwned) {
    if (this._refArray.length !== this._wrappers.length) {
      this._allocateStorage(this._wrappers.length);
    }
    for (let index = 0; index < this._wrappers.length; index++) {
      const wrapper = this._wrappers[index];
      if (!(wrapper instanceof ${objectWrapper})) {
        throw new TypeError('Expected a ${spec.msgName} message');
      }
      wrapper.prepareRefObject(rosOwned);
      this._refArray[index] = wrapper.refObject;
    }
  }

  get refObject() {
    return this._refObject;
  }

  get data() {
    return this._wrappers;
  }

  get size() {
    return this._wrappers.length;
  }

  set size(value) {
    if (typeof value !== 'number') {
      throw new TypeError('Invalid argument: should provide a number to ${arrayWrapper}.size setter');
    }
    return this._resize(value);
  }

  get capacity() {
    return this._wrappers.length;
  }

  set capacity(value) {
    if (typeof value !== 'number') {
      throw new TypeError('Invalid argument: should provide a number to ${arrayWrapper}.capacity setter');
    }
    return this._resize(value);
  }

  _allocateStorage(size) {
    // ref-napi retains every pointer written to a descriptor, so replace both together.
    const refArray = new ${refArrayType}(size);
    this._refObject = new ${refObjectArrayType}({
      data: size ? refArray.buffer : null,
      size,
      capacity: size,
    });
    this._refArray = refArray;
  }

  _resize(size) {
    if (size < 0) {
      throw new RangeError('Invalid argument: should provide a positive number');
    }
    this._allocateStorage(size);
    this._wrappers = [];
    for (let i = 0; i < size; i++) {
      this._wrappers.push(new ${objectWrapper}());
    }
  }

  copyRefObject(refObject, takeOwnership = false) {
    const refObjectArray = refObject.data;
    refObjectArray.length = refObject.size;
    this._resize(refObject.size);
    for (let index = 0; index < refObject.size; index++) {
      this._wrappers[index].copyRefObject(refObjectArray[index], takeOwnership);
    }
  }

  copy(other) {
    if (!(other instanceof ${arrayWrapper})) {
      throw new TypeError('Invalid argument: should provide "${arrayWrapper}".');
    }

    this._resize(other.size);
    other._wrappers.forEach((wrapper, index) => {
      this._wrappers[index].copy(wrapper);
    });
  }

  static freeArray(refObject) {
    const refObjectArray = refObject.data;
    // ROS initializes every allocated element, even if the sequence later shrinks.
    refObjectArray.length = refObject.capacity;
    for (let index = 0; index < refObject.capacity; index++) {
      ${objectWrapper}.freeStruct(refObjectArray[index]);
    }
  }

  static get elementType() {
    return ${objectWrapper};
  }

  static get isROSArray() {
    return true;
  }

  get classType() {
    return ${arrayWrapper};
  }

  toPlainObject(enableTypedArray) {
    return translator.toPlainObject(this, enableTypedArray);
  }
}`;
  }

  function generateConstants() {
    if (spec.constants && spec.constants.length > 0) {
      return spec.constants
        .map((c) => {
          const value =
            c.type === 'int64' || c.type === 'uint64'
              ? `${c.value}n`
              : JSON.stringify(c.value);
          return `Object.defineProperty(${objectWrapper}, "${c.name}", {value: ${value}, writable: false, enumerable: true, configurable: true});`;
        })
        .join('\n');
    }
    return '';
  }

  return `// This file is automatically generated by rclnodejs
//
// *** DO NOT EDIT directly
//

'use strict';

${[...sequences.values()].some(isTypedArrayType) ? "const rclnodejs = require('../../lib/native_loader.js').default;" : ''}
const ref = require('../../third_party/ref-napi');
const StructType = require('../../third_party/ref-struct-di')(ref);
const ArrayType = require('../../third_party/ref-array-di')(ref);
const primitiveTypes = require('../../rosidl_gen/primitive_types.cjs');
const deallocator = require('../../rosidl_gen/deallocator.cjs');
const translator = require('../../rosidl_gen/message_translator.cjs');
const rosOwnedKey = Symbol('rosOwned');

${[...imports].join('\n')}

${[...sequences.values()].map(generatePrimitiveSequenceType).join('\n')}

const ${refObjectType} = StructType({
${refFields
  .map((field) => {
    if (field.type.isPrimitiveType && !field.type.isArray) {
      return `  ${field.name}: primitiveTypes.${field.type.type},`;
    } else if (
      field.type.isPrimitiveType &&
      field.type.isArray &&
      field.type.isFixedSizeArray
    ) {
      return `  ${field.name}: ArrayType(primitiveTypes.${field.type.type}, ${field.type.arraySize}),`;
    } else if (
      !field.type.isPrimitiveType &&
      field.type.isArray &&
      field.type.isFixedSizeArray
    ) {
      return `  ${field.name}: ArrayType(${getWrapperNameByType(field.type)}.refObjectType, ${field.type.arraySize}),`;
    } else if (field.type.isArray && field.type.isPrimitiveType) {
      return `  ${field.name}: ${field.type.type}Sequence,`;
    } else if (field.type.isArray) {
      return `  ${field.name}: ${getWrapperNameByType(field.type)}.refObjectArrayType,`;
    } else {
      return `  ${field.name}: ${getWrapperNameByType(field.type)}.refObjectType,`;
    }
  })
  .join('\n')}
});

const ${refArrayType} = ArrayType(${refObjectType});
const ${refObjectArrayType} = StructType({
  data: ${refArrayType},
  size: ref.types.size_t,
  capacity: ref.types.size_t,
});

${generateWrapperClass()}

${generateArrayWrapperClass()}

${generateConstants()}

module.exports = ${objectWrapper};

${isDebug ? `/*\n * The following is the original spec object coming from parser:\n${json}\n*/` : ''}
`;
}

module.exports = generateMessage;

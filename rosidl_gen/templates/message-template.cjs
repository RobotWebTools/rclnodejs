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

/**
 * Generate JavaScript message class code using native template literals
 * This replaces the doT template engine with pure JavaScript
 */

// Helper functions (same as in message.dot template)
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
  } else if (type.type === 'string' || type.type === 'wstring') {
    return 'String';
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
  const [field] = spec.fields;
  return (
    spec.fields.length === 1 &&
    field?.name === 'data' &&
    field.type?.isPrimitiveType === true &&
    !field.type.isArray &&
    (getPrimitiveNameByType(field.type) === spec.msgName ||
      (spec.msgName === 'Char' && field.type.type === 'uint8'))
  );
}

function isTypedArrayType(type) {
  return type.isPrimitiveType && typedArrayType.includes(type.type);
}

function isBigInt(type) {
  return ['int64', 'uint64'].includes(type.type.toLowerCase());
}

function getModuleNameByType(type, messageInfo) {
  if (type.isPrimitiveType) {
    return 'std_msgs__msg__' + getPrimitiveNameByType(type);
  }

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

  /* We should use '__msg__' to require "service_msgs/msg/ServiceEventInfo.msg" for service event message. */
  if (
    messageInfo &&
    messageInfo.isServiceEvent &&
    type.type !== 'ServiceEventInfo'
  ) {
    return type.pkgName + `__${messageInfo.subFolder}__` + type.type;
  }
  return type.pkgName + '__msg__' + type.type;
}

function getPackageNameByType(type) {
  if (type.isPrimitiveType) {
    return 'std_msgs';
  } else {
    return type.pkgName;
  }
}

function extractMemberNames(fields) {
  let memberNames = [];
  fields.forEach((field) => {
    memberNames.push(field.name);
  });
  return JSON.stringify(memberNames);
}

/**
 * Main template generation function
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
  const isStringWrapperMessage =
    isPrimitiveWrapperMessage && spec.msgName === 'String';

  // Initialize variables
  const objectWrapper = spec.msgName + 'Wrapper';
  const arrayWrapper = spec.msgName + 'ArrayWrapper';
  const refObjectType = spec.msgName + 'RefStruct';
  const refObjectArrayType = spec.msgName + 'RefStructArray';
  const refArrayType = spec.msgName + 'RefArray';
  const compactMsgDefJSON = JSON.stringify(JSON.parse(json));

  // Add dummy field if empty (following rosidl_generator_c style)
  if (spec.fields.length === 0) {
    spec.isEmpty = true;
    spec.fields.push({
      type: {
        isArray: false,
        pkgName: null,
        type: 'bool',
        isDynamicArray: false,
        stringUpperBound: null,
        isUpperBound: false,
        isPrimitiveType: true,
        isFixedSizeArray: false,
        arraySize: null,
      },
      name: '_dummy',
    });
  }

  // ROS 2 Rolling (ros2/rosidl#941) added is_rosidl_buffer / owns_rosidl_buffer
  // to every primitive sequence struct. Lyrical inherits the same ABI change.
  // lib/distro.js is an ES module; require() returns its namespace, so unwrap .default.
  const DistroUtils = require('../../lib/distro.js').default;
  const needsRosidlBufferFields =
    DistroUtils.getDistroId() >= DistroUtils.DistroId.LYRICAL;

  // Track required modules
  const imports = new Set();
  const sequences = new Map();
  for (const { type } of spec.fields) {
    if (type.isPrimitiveType && type.isArray) {
      if (!type.isFixedSizeArray) sequences.set(type.type, type);
    } else if (
      !type.isPrimitiveType ||
      (type.type === 'string' && !isStringWrapperMessage)
    ) {
      const moduleName = getModuleNameByType(type, messageInfo);
      imports.add(
        `const ${moduleName}Wrapper = require('../../generated/${getPackageNameByType(type)}/${moduleName}.js');`
      );
    }
  }

  function getWrapperNameByType(type) {
    return getModuleNameByType(type, messageInfo) + 'Wrapper';
  }

  function generatePrimitiveSequence(type) {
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

  // Start generating the code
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
const rosOwned = Symbol('rosOwned');

${[...imports].join('\n')}

${[...sequences.values()].map(generatePrimitiveSequence).join('\n')}

${
  isStringWrapperMessage
    ? `const ${refObjectType} = primitiveTypes.string;`
    : `const ${refObjectType} = StructType({
${spec.fields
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
});`
}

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

  function copyPrimitiveArray({ name, type }) {
    const source = `other._${name}Array`;
    const copy = isTypedArrayType(type)
      ? `new ${getTypedArrayName(type)}(${source})`
      : `${source}.slice()`;
    return `    this._${name}Array = ${copy};`;
  }

  // Helper function to generate the wrapper class
  function generateWrapperClass() {
    return `class ${objectWrapper} {
  constructor(other) {
    this._initialize();
    this._setDefaults();

    if (typeof other === 'object' && other._refObject) {
      this._refObject = new ${refObjectType}(other._refObject.toObject());
${spec.fields
  .map((field) => {
    if (field.type.isArray && field.type.isPrimitiveType) {
      return `  ${copyPrimitiveArray(field)}`;
    } else if (field.type.isArray) {
      return `      this._wrapperFields.${field.name}.copy(other._wrapperFields.${field.name});`;
    } else if (
      !field.type.isPrimitiveType ||
      (field.type.type === 'string' && !isStringWrapperMessage)
    ) {
      return `      this._wrapperFields.${field.name} =  new ${getWrapperNameByType(field.type)}(other._wrapperFields.${field.name});`;
    }
    return '';
  })
  .filter((line) => line)
  .join('\n')}
    } else if (typeof other !== 'undefined') {
      translator.constructFromPlanObject(this, other);
    }
    this.freeze(/*own=*/false);
  }

  _setDefaults() {
${spec.fields
  .map((field) => {
    if (
      field.type.isPrimitiveType &&
      !field.type.isArray &&
      field.default_value
    ) {
      if (field.type.type === 'string' || field.type.type === 'wstring') {
        return `    this._refObject.${field.name} = "${field.default_value.replace(/"/g, '\\"')}";`;
      } else {
        return `    this._refObject.${field.name} = ${field.default_value};`;
      }
    } else if (
      field.type.isPrimitiveType &&
      !isTypedArrayType(field.type) &&
      field.default_value
    ) {
      if (isBigInt(field.type)) {
        return `    this._${field.name}Array = ${JSON.stringify(field.default_value)}.map(num => BigInt(num));`;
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
    if (field.type.isArray && field.type.isPrimitiveType) {
      const initial = isTypedArrayType(field.type)
        ? `new ${getTypedArrayName(field.type)}()`
        : '[]';
      let result = `    this._${field.name}Array = ${initial};`;
      if (field.type.type === 'string' && field.type.isFixedSizeArray) {
        result += `\n    for (let i = 0; i < ${field.type.arraySize}; i++) {
      primitiveTypes.initString(this._refObject.${field.name}[i]);
    }`;
      }
      return result;
    } else if (field.type.isArray) {
      const size = field.type.isFixedSizeArray ? field.type.arraySize : '';
      return `    this._wrapperFields.${field.name} = new ${getWrapperNameByType(field.type)}.ArrayType(${size});`;
    } else if (
      !field.type.isPrimitiveType ||
      (field.type.type === 'string' && !isStringWrapperMessage)
    ) {
      return `    this._wrapperFields.${field.name} = new ${getWrapperNameByType(field.type)}();`;
    } else if (isStringWrapperMessage) {
      return `    primitiveTypes.initString(this._refObject);`;
    }
    return '';
  })
  .filter((line) => line)
  .join('\n')}
  }

  static createFromRefObject(refObject) {
    let self = new ${objectWrapper}();
    self.copyRefObject(refObject);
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
    this.freeze(/*own=*/true);
    return this._refObject.ref();
  }

  freeze(own) {
    this._refObject[rosOwned] = own;
${generateFreezeMethod()}
  }

  serialize() {
    this.freeze(/*own=*/false);
    return this._refObject.ref();
  }

  deserialize(refObject) {
    const takeOwnership = refObject[rosOwned] === true;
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
    this._wrapperFields.${field.name}.size = ${field.type.arraySize}
    for (let i = 0; i < ${field.type.arraySize}; i++) {
      this._wrapperFields.${field.name}.data[i].copyRefObject(refObject.${field.name}[i], takeOwnership);
    }`;
    } else if (field.type.isArray || !field.type.isPrimitiveType) {
      return `    this._wrapperFields.${field.name}.copyRefObject(refObject.${field.name}, takeOwnership);`;
    } else if (field.type.type === 'string' && !isStringWrapperMessage) {
      return `    this._wrapperFields.${field.name}.data = refObject.${field.name}.data;`;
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
    return this._refObject;
  }

${generateGettersSetters()}

  copyRefObject(refObject, takeOwnership = false) {
    this._refObject = new ${refObjectType}(refObject.toObject());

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
    this._wrapperFields.${field.name}.size = ${field.type.arraySize}
    for (let i = 0; i < ${field.type.arraySize}; i++) {
      this._wrapperFields.${field.name}.data[i].copyRefObject(refObject.${field.name}[i], takeOwnership);
    }`;
    } else if (
      !field.type.isPrimitiveType ||
      field.type.isArray ||
      (field.type.type === 'string' && !isStringWrapperMessage)
    ) {
      return `    this._wrapperFields.${field.name}.copyRefObject(this._refObject.${field.name}, takeOwnership);`;
    }
    return '';
  })
  .filter((line) => line)
  .join('\n')}
  }

  copy(other) {
    this._refObject = new ${refObjectType}(other._refObject.toObject());

${spec.fields
  .map((field) => {
    if (field.type.isArray && field.type.isPrimitiveType) {
      return copyPrimitiveArray(field);
    } else if (
      !field.type.isPrimitiveType ||
      field.type.isArray ||
      (field.type.type === 'string' && !isStringWrapperMessage)
    ) {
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
    let memberNames = ${extractMemberNames(spec.fields)};
    return memberNames.includes(name);
  }
}`;
  }

  /**
   * Generates code for deserialize() and copyRefObject() to read fixed-size
   * primitive arrays and sequences. A TypedArray can take ownership of a ROS
   * sequence buffer, but must copy borrowed data to avoid freeing it.
   */
  function readPrimitiveArray({ name, type }) {
    if (isTypedArrayType(type)) {
      const TypedArray = getTypedArrayName(type);
      if (type.isFixedSizeArray) {
        return `    this._${name}Array = ${TypedArray}.from(refObject.${name}.toArray());`;
      }
      return `    {
      const { data, size } = refObject.${name};
      const byteLength = size * ${TypedArray}.BYTES_PER_ELEMENT;
      if (takeOwnership && size) {
        this._${name}Array = new ${TypedArray}(
          rclnodejs.createArrayBufferFromAddress(data.hexAddress(), byteLength)
        );
      } else {
        this._${name}Array = new ${TypedArray}(size);
        if (size) data.copy(Buffer.from(this._${name}Array.buffer), 0, 0, byteLength);
      }
    }`;
    }
    let convert = '';
    if (type.type === 'string' || type.type === 'wstring') {
      convert = ', value => value.data';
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
   * Generates freeze() code for bounded and unbounded primitive sequences.
   * The message keeps the backing buffers alive during serialization. When
   * receiving data, it starts with an empty sequence for ROS to populate.
   */
  function writePrimitiveArray({ name, type }) {
    let write;
    if (isTypedArrayType(type)) {
      write = 'sequence.data = Buffer.copyBytesFrom(values);';
    } else if (type.type === 'bool') {
      write = 'sequence.data = Array.from(values, Boolean);';
    } else if (type.type === 'string' || type.type === 'wstring') {
      write = `sequence.strings = values.map(value => {
          const size = Buffer.byteLength(value);
          return new primitiveTypes.string({ data: value, size, capacity: size + 1 });
        });
        sequence.data = sequence.strings;`;
    } else if (isBigInt(type)) {
      write = `sequence.data = Array.from(values, value => {
          if (typeof value !== 'bigint') throw new TypeError('data must be type of bigint');
          return value.toString();
        });`;
    } else {
      write = 'sequence.data = values;';
    }
    return `    {
      const values = own ? [] : this._${name}Array;
      const sequence = new ${type.type}Sequence({ size: values.length, capacity: values.length });
      if (values.length) {
        translator.assertNoObjectElements(values);
        ${write}
      }
      this._wrapperFields.${name} = sequence;
      this._refObject.${name} = sequence;
    }`;
  }

  // Helper function to generate freeze method
  function generateFreezeMethod() {
    return spec.fields
      .map((field) => {
        if (
          field.type.isArray &&
          field.type.isPrimitiveType &&
          !isTypedArrayType(field.type) &&
          field.type.isFixedSizeArray
        ) {
          if (field.type.type === 'string') {
            return `    for (let i = 0; i < ${field.type.arraySize}; i++) {
      if (own) {
        primitiveTypes.initString(this._refObject.${field.name}[i].ref(), own);
      } else {
        if (this._${field.name}Array.length === ${field.type.arraySize}) {
          const value = this._${field.name}Array[i];
          this._refObject.${field.name}[i].data = value;
          this._refObject.${field.name}[i].size = Buffer.byteLength(value);
          this._refObject.${field.name}[i].capacity = Buffer.byteLength(value) + 1;
        }
      }
    }`;
          } else if (isBigInt(field.type)) {
            return `    this._refObject.${field.name} = this._${field.name}Array.map(num => num.toString());`;
          } else {
            return `    translator.assertNoObjectElements(this._${field.name}Array);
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
      if (this._wrapperFields.${field.name}.data[i]) {
        this._wrapperFields.${field.name}.data[i].freeze(own);
        this._refObject.${field.name}[i] = this._wrapperFields.${field.name}.data[i].refObject;
      }
    }`;
        } else if (field.type.isArray || !field.type.isPrimitiveType) {
          let result = '';
          if (field.type.isArray) {
            result += `    if (own) {
      this._wrapperFields.${field.name}.fill([]);
    }
`;
          }
          result += `    this._wrapperFields.${field.name}.freeze(own);
    this._refObject.${field.name} = this._wrapperFields.${field.name}.refObject;`;
          return result;
        } else if (field.type.type === 'string' && !isStringWrapperMessage) {
          return `    if (own) {
      this._wrapperFields.${field.name}.freeze(own);
    }
    this._refObject.${field.name} = this._wrapperFields.${field.name}.refObject;`;
        } else if (isStringWrapperMessage) {
          return `    if (own) {
      primitiveTypes.initString(this._refObject.ref(), own);
    }`;
        }
        return '';
      })
      .filter((line) => line)
      .join('\n');
  }

  // Helper function to generate freeStruct method
  function generateFreeStructMethod() {
    return spec.fields
      .map((field) => {
        if (
          field.type.isArray &&
          !field.type.isFixedSizeArray &&
          field.type.isPrimitiveType
        ) {
          if (isTypedArrayType(field.type)) return '';
          const strings =
            field.type.type === 'string' || field.type.type === 'wstring';
          return `    if (refObject.${field.name}.size != 0) {
${
  strings
    ? `      const data = refObject.${field.name}.data;
      data.length = refObject.${field.name}.size;
      for (let index = 0; index < data.length; index++) {
        deallocator.freeStructMember(data[index], primitiveTypes.string, 'data');
      }\n`
    : ''
}      deallocator.freeStructMember(refObject.${field.name}, ${field.type.type}Sequence, 'data');
    }`;
        } else if (field.type.isArray && !field.type.isFixedSizeArray) {
          return `    if (refObject.${field.name}.size != 0) {
      ${getWrapperNameByType(field.type)}.ArrayType.freeArray(refObject.${field.name});
      if (!${getWrapperNameByType(field.type)}.ArrayType.useTypedArray) {
        deallocator.freeStructMember(refObject.${field.name}, ${getWrapperNameByType(field.type)}.refObjectArrayType, 'data');
      }
    }`;
        } else if (
          field.type.isArray &&
          !field.type.isPrimitiveType &&
          field.type.isFixedSizeArray
        ) {
          return `    for (let i = 0; i < ${field.type.arraySize}; i++) {
      ${getWrapperNameByType(field.type)}.freeStruct(refObject.${field.name}[i]);
    }`;
        } else if (
          field.type.isArray &&
          field.type.type === 'string' &&
          field.type.isFixedSizeArray
        ) {
          return `    for (let i = 0; i < ${field.type.arraySize}; i++) {
      deallocator.freeStructMember(refObject.${field.name}[i], primitiveTypes.string, 'data');
    }`;
        } else if (
          !field.type.isPrimitiveType ||
          (field.type.type === 'string' && !isStringWrapperMessage)
        ) {
          return `    ${getWrapperNameByType(field.type)}.freeStruct(refObject.${field.name});`;
        } else if (isStringWrapperMessage) {
          return `    deallocator.freeStructMember(refObject, ${objectWrapper}.refObjectType, '${field.name}');`;
        }
        return '';
      })
      .filter((line) => line)
      .join('\n');
  }

  // Helper function to generate getters and setters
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
    if (field.type.isArray && field.type.type === 'Constants') {
      return `    const { fields } = ${getWrapperNameByType(field.type)}.ROSMessageDef;
    return fields.some(field => field.name !== 'structure_needs_at_least_one_member')
      ? this._wrapperFields.${field.name}
      : [];`;
    } else if (field.type.isArray && field.type.isPrimitiveType) {
      return `    return this._${field.name}Array;`;
    } else if (field.type.isArray && !field.type.isPrimitiveType) {
      return `    return this._wrapperFields.${field.name};`;
    } else if (!field.type.isPrimitiveType && !field.type.isArray) {
      return `    return this._wrapperFields.${field.name};`;
    } else if (
      !field.type.isArray &&
      field.type.type === 'string' &&
      !isStringWrapperMessage
    ) {
      return `    return this._wrapperFields.${field.name}.data;`;
    } else if (isBigInt(field.type)) {
      return `    return BigInt(this._refObject.${field.name});`;
    } else {
      return `    return this._refObject.${field.name};`;
    }
  }

  function generateSetter(field) {
    let result = '';

    if (field.type.isArray && field.type.isFixedSizeArray) {
      result += `    if (value.length !== ${field.type.arraySize}) {
      throw new RangeError('The length of the array must be ${field.type.arraySize}.');
    }

`;
    }
    if (field.type.isArray && field.type.isUpperBound) {
      result += `    if (value.length > ${field.type.arraySize}) {
      throw new RangeError('The length of array ${field.name} must be <= ${field.type.arraySize}.');
    }
`;
    }

    if (field.type.isArray && field.type.isPrimitiveType) {
      result += `    translator.assertNoObjectElements(value);
    this._${field.name}Array = ${isTypedArrayType(field.type) ? `Array.isArray(value) ? new ${getTypedArrayName(field.type)}(value) : value` : 'value'};`;
    } else if (field.type.isArray && !field.type.isPrimitiveType) {
      result += `    this._wrapperFields.${field.name}.fill(value);`;
    } else if (!field.type.isPrimitiveType && !field.type.isArray) {
      result += `    if (value instanceof ${getWrapperNameByType(field.type)}) {
      this._wrapperFields.${field.name}.copy(value);
    } else {
      this._wrapperFields.${field.name}.copy(new ${getWrapperNameByType(field.type)}(value));
    }`;
    } else if (
      !field.type.isArray &&
      field.type.type === 'string' &&
      !isStringWrapperMessage
    ) {
      result += `    this._wrapperFields.${field.name}.data = value;`;
    } else if (isBigInt(field.type)) {
      result += `    if (typeof value !== "bigint") {
      throw new TypeError('${field.name} must be type of bigint');
    }
    this._refObject.${field.name} = value.toString();`;
    } else {
      if (isStringWrapperMessage) {
        result += `    this._refObject.size = Buffer.byteLength(value);
    this._refObject.capacity = Buffer.byteLength(value) + 1;
`;
      }
      result += `    this._refObject.${field.name} = value;`;
    }

    return result;
  }

  // Helper function to generate array wrapper class
  function generateArrayWrapperClass() {
    return `class ${arrayWrapper} {
  constructor(size = 0) {
    this._resize(size);
  }

  toRawROS() {
    return this._refObject.ref();
  }

  fill(values) {
    if (!Array.isArray(values) || values.some(value =>
      value === null || typeof value !== 'object' || Array.isArray(value) || ArrayBuffer.isView(value)
    )) {
      throw new TypeError('Expected an array of ${spec.msgName} message objects');
    }
    this._resize(values.length);
    values.forEach((value, index) => {
      const message = value instanceof ${objectWrapper} ? value : new ${objectWrapper}(value);
      this._wrappers[index].copy(message);
    });
  }

  freeze(own) {
    this._wrappers.forEach((wrapper, index) => {
      wrapper.freeze(own);
      this._refArray[index] = wrapper.refObject;
    });
    this._refObject.size = this._wrappers.length;
    this._refObject.capacity = this._wrappers.length;

    if (this._refObject.capacity === 0) {
      this._refObject.data = null
    } else {
      this._refObject.data = this._refArray.buffer;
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
    if (typeof value != 'number') {
      throw new TypeError('Invalid argument: should provide a number to ${arrayWrapper}.size setter');
    }
    return this._resize(value);
  }

  get capacity() {
    return this._wrappers.length;
  }

  set capacity(value) {
    if (typeof value != 'number') {
      throw new TypeError('Invalid argument: should provide a number to ${arrayWrapper}.capacity setter');
    }
    return this._resize(value);
  }

  _resize(size) {
    if (size < 0) {
      throw new RangeError('Invalid argument: should provide a positive number');
    }
    this._refArray = new ${refArrayType}(size);
    this._refObject = new ${refObjectArrayType}();
    this._refObject.size = size;
    this._refObject.capacity = size;

    this._wrappers = new Array();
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
    if (! (other instanceof ${arrayWrapper})) {
      throw new TypeError('Invalid argument: should provide "${arrayWrapper}".');
    }

    this._resize(other.size);
    other._wrappers.forEach((wrapper, index) => {
      this._wrappers[index].copy(wrapper);
    });
  }

  static freeArray(refObject) {
    let refObjectArray = refObject.data;
    refObjectArray.length = refObject.size;
    for (let index = 0; index < refObject.size; index++) {
      ${objectWrapper}.freeStruct(refObjectArray[index]);
    }
  }

  static get elementType() {
    return ${objectWrapper};
  }

  static get isROSArray() {
    return true;
  }

  static get useTypedArray() {
    return false;
  }

  get classType() {
    return ${arrayWrapper};
  }

  toPlainObject(enableTypedArray) {
    return translator.toPlainObject(this, enableTypedArray);
  }
}`;
  }

  // Helper function to generate constants
  function generateConstants() {
    if (spec.constants && spec.constants.length > 0) {
      return spec.constants
        .map((c) => {
          const value = c.type === 'string' ? `"${c.value}"` : c.value;
          return `Object.defineProperty(${objectWrapper}, "${c.name}", {value: ${value}, writable: false, enumerable: true, configurable: true});`;
        })
        .join('\n');
    }
    return '';
  }
}

module.exports = generateMessage;

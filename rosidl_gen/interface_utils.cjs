// Copyright (c) 2026 RobotWebTools Contributors. All rights reserved.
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

const path = require('node:path');

const primitiveWrapperNames = new Map([
  ['bool', 'Bool'],
  ['int8', 'Int8'],
  ['uint8', 'UInt8'],
  ['int16', 'Int16'],
  ['uint16', 'UInt16'],
  ['int32', 'Int32'],
  ['uint32', 'UInt32'],
  ['int64', 'Int64'],
  ['uint64', 'UInt64'],
  ['float64', 'Float64'],
  ['float32', 'Float32'],
  ['char', 'Char'],
  ['byte', 'Byte'],
  ['string', 'String'],
  ['wstring', 'String'],
]);

const interfaceParts = {
  srv: ['Request', 'Response'],
  action: ['Goal', 'Result', 'Feedback'],
};

function getActionDependencies(type) {
  return {
    SendGoalService: { type: `${type}_SendGoal`, kind: 'srv' },
    GetResultService: { type: `${type}_GetResult`, kind: 'srv' },
    FeedbackMessage: { type: `${type}_FeedbackMessage`, kind: 'msg' },
    CancelGoal: { type: 'action_msgs/srv/CancelGoal', kind: 'srv' },
    GoalStatusArray: { type: 'action_msgs/msg/GoalStatusArray', kind: 'msg' },
  };
}

function getInterfaceIdentifier({ pkgName, subFolder, interfaceName }) {
  return `${pkgName}__${subFolder}__${interfaceName}`;
}

function getInterfaceFileName(info) {
  return `${getInterfaceIdentifier(info)}.js`;
}

function getInterfaceFilePath(
  generatedRoot,
  pkgName,
  subFolder,
  interfaceName
) {
  const file = getInterfaceFileName({ pkgName, subFolder, interfaceName });
  return path.join(generatedRoot, pkgName, file);
}

function isPrimitiveWrapper(spec) {
  const [field] = spec.fields;
  return (
    spec.fields.length === 1 &&
    field?.name === 'data' &&
    field.type?.isPrimitiveType === true &&
    !field.type.isArray &&
    (getMessageName(field.type) === spec.msgName ||
      (spec.msgName === 'Char' && field.type.type === 'uint8'))
  );
}

function getMessageName(type) {
  return type?.isPrimitiveType
    ? primitiveWrapperNames.get(type.type) || ''
    : type?.type;
}

function getFieldDependency(type, messageInfo) {
  const name = getMessageName(type);
  if (type?.isPrimitiveType) return `std_msgs/msg/${name}`;

  let kind = 'msg';
  if (
    messageInfo?.subFolder === 'action' &&
    messageInfo.pkgName === type?.pkgName &&
    /_(Goal|Result|Feedback)$/.test(name)
  ) {
    kind = 'action';
  } else if (messageInfo?.isServiceEvent && name !== 'ServiceEventInfo') {
    kind = messageInfo.subFolder;
  }
  return `${type?.pkgName}/${kind}/${name}`;
}

function getMessageDependencies(spec, messageInfo) {
  const dependencies = new Set();
  if (isPrimitiveWrapper(spec)) return dependencies;

  for (const field of spec.fields) {
    const type = field?.type;
    if (!type?.isPrimitiveType || type.isArray || type.type === 'string') {
      dependencies.add(getFieldDependency(type, messageInfo));
    }
  }
  return dependencies;
}

module.exports = {
  interfaceParts,
  getActionDependencies,
  getInterfaceIdentifier,
  getInterfaceFileName,
  getInterfaceFilePath,
  getFieldDependency,
  getMessageDependencies,
  isPrimitiveWrapper,
};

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

import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { ValidationError } from '../lib/errors.js';
import {
  entryParts,
  getActionHelpers,
  getInterfaceFilePath,
  getMessageDependencies,
} from '../rosidl_gen/interface_utils.cjs';

const DEFAULT_PACKAGE_ROOT = fileURLToPath(new URL('../', import.meta.url));
const ENTRY_TYPE =
  /static type\(\)\s*\{\s*return\s*\{\s*pkgName:\s*['"](\w+)['"],\s*subFolder:\s*['"](\w+)['"],\s*interfaceName:\s*['"](\w+)['"]\s*\}/;
const MESSAGE_DEFINITION =
  /static get ROSMessageDef\(\)\s*\{\s*return (\{.*\});/;

function isInterfaceType(type) {
  return (
    typeof type === 'string' &&
    /^[a-z][a-z0-9_]*\/(msg|srv|action)\/[A-Z][A-Za-z0-9_]*$/.test(type)
  );
}

function readGeneratedFile(file) {
  try {
    return fs.readFileSync(file, 'utf8');
  } catch (error) {
    if (error.code === 'ENOENT') return null;
    throw error;
  }
}

function parseBindingMetadata(source, subFolder, kind) {
  if (!source) return null;
  if (kind !== 'msg') {
    const type = source.match(ENTRY_TYPE)?.slice(1).join('/');
    if (!type) return null;
    const dependencies = entryParts[kind].map((part) => ({
      type: `${type}_${part}`,
      kind: 'msg',
      part,
    }));
    if (kind === 'action') {
      dependencies.push(...Object.values(getActionHelpers(type)));
    }
    return { type, dependencies };
  }

  const match = source.match(MESSAGE_DEFINITION);
  if (!match) return null;
  let schema;
  try {
    schema = JSON.parse(match[1]);
  } catch {
    return null;
  }
  const pkgName = schema.baseType?.pkgName;
  if (!pkgName || !schema.msgName || !Array.isArray(schema.fields)) return null;
  const messages = getMessageDependencies(schema, { pkgName, subFolder });
  return {
    type: `${pkgName}/${subFolder}/${schema.msgName}`,
    dependencies: Array.from(messages, (type) => ({ type, kind: 'msg' })),
  };
}

function validateInterface(type, packageRoot = DEFAULT_PACKAGE_ROOT) {
  if (!isInterfaceType(type)) {
    throw new ValidationError(`Invalid interface type: ${type}`, {
      code: 'INVALID_INTERFACE_FORMAT',
    });
  }

  const generatedRoot = path.join(packageRoot, 'generated');
  const [pkg, kind, name] = type.split('/');
  const modulePath = getInterfaceFilePath(generatedRoot, pkg, kind, name);
  const javascript = readGeneratedFile(modulePath);
  const declarations = path.join(packageRoot, 'types', 'interfaces.d.ts');
  const declared =
    readGeneratedFile(declarations)?.includes(`'${type}':`) ?? false;
  const visited = new Set();
  const missing = [];
  const mismatches = [];

  function visit(current, bindingKind, label = current) {
    if (visited.has(current)) return;
    visited.add(current);

    const parts = current.split('/');
    const source =
      current === type
        ? javascript
        : readGeneratedFile(getInterfaceFilePath(generatedRoot, ...parts));
    const metadata = parseBindingMetadata(source, parts[1], bindingKind);
    if (!metadata) {
      missing.push(label);
      return;
    }
    if (metadata.type !== current) {
      mismatches.push(`expected ${current}, found ${metadata.type}`);
      return;
    }
    for (const dependency of metadata.dependencies) {
      if (!isInterfaceType(dependency.type)) {
        mismatches.push(`invalid field type in ${current}`);
        return;
      }
      visit(
        dependency.type,
        dependency.kind,
        current === type ? dependency.part : undefined
      );
    }
  }

  visit(type, kind, kind === 'msg' ? name : type);
  const bindings = {
    modulePath,
    declarations,
    hasJavaScript: Boolean(javascript),
    declared,
    missing,
    mismatches,
  };
  if (
    !bindings.hasJavaScript ||
    !declared ||
    missing.length ||
    mismatches.length
  ) {
    throw new ValidationError(`Incomplete generated bindings for ${type}.`, {
      code: 'INCOMPLETE_INTERFACE_BINDINGS',
      details: bindings,
    });
  }
  return bindings;
}

export { isInterfaceType, validateInterface };

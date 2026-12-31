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
import fs from 'fs';
import os from 'os';
import path from 'path';
import generator from '../rosidl_gen/index.cjs';
import interfaceLoader from '../lib/interface_loader.js';

describe('Interface loader name checks', function () {
  const originalRoot = generator.generatedRoot;
  let tmpDir;

  const write = (relativePath, value) => {
    const file = path.join(tmpDir, relativePath);
    fs.mkdirSync(path.dirname(file), { recursive: true });
    fs.writeFileSync(file, `module.exports = '${value}';\n`);
  };

  before(function () {
    tmpDir = fs.mkdtempSync(path.join(os.tmpdir(), 'interface-loader-'));
    write('generated/my_msgs/my_msgs__msg__Point2.js', 'inside');
    write('generated/my_msgs/my_msgs__srv__Get_Request.js', 'request');
    write('..__x__y.js', 'outside');
    write('..__msg__y.js', 'outside');
    generator.generatedRoot = path.join(tmpDir, 'generated/');
  });

  after(function () {
    generator.generatedRoot = originalRoot;
    fs.rmSync(tmpDir, { recursive: true, force: true });
  });

  it('loads valid names', function () {
    assert.strictEqual(
      interfaceLoader.loadInterface('my_msgs/msg/Point2'),
      'inside'
    );
    assert.strictEqual(
      interfaceLoader.loadInterface('my_msgs', 'srv', 'Get_Request'),
      'request'
    );
    assert.strictEqual(
      interfaceLoader.loadInterface({
        package: 'my_msgs',
        type: 'msg',
        name: 'Point2',
      }),
      'inside'
    );
    assert.strictEqual(
      interfaceLoader.loadInterface('my_msgs').msg.Point2,
      'inside'
    );
  });

  [
    ['../x/y'],
    ['../msg/y'],
    ['..'],
    ['.'],
    [''],
    ['..\\x'],
    ['my_msgs/msg/Point2/extra'],
    ['my_msgs/other/Point2'],
    ['..', 'x', 'y'],
    ['..', 'msg', 'y'],
    ['my_msgs', 'msg', '../../y'],
    ['my_msgs', '../msg', 'Point2'],
    ['my_msgs', 'msg', 'Point2\n'],
    [{ package: '..', type: 'msg', name: 'y' }],
    ['my_msgs/msg/'],
    ['my_msgs/msg'],
    ['my_msgs//Point2'],
    ['/msg/Point2'],
    ['my_msgs', '', 'Point2'],
    ['my_msgs', 'msg'],
  ].forEach((args) => {
    it(`rejects ${JSON.stringify(args)}`, function () {
      assert.throws(
        () => interfaceLoader.loadInterface(...args),
        (err) => err.code === 'INVALID_INTERFACE_FORMAT'
      );
    });
  });
});

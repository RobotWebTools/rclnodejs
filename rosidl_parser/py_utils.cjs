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

const os = require('os');
const path = require('path');
const childProcess = require('child_process');

function isPython3(executable, args) {
  const result = childProcess.spawnSync(
    executable,
    [...args, '-c', 'import sys; print(sys.version_info[0])'],
    { encoding: 'utf8', shell: false, windowsHide: true, timeout: 5000 }
  );
  return result.status === 0 && result.stdout.trim() === '3';
}

module.exports = {
  /**
   * Get the Python 3 executable and arguments for *child_process.execFile*.
   * Non-Windows platforms use python3 without probing. Windows checks explicit
   * overrides, the active Pixi/Conda environment, PATH, then the py -3 launcher.
   * Invalid explicit overrides raise an error without falling back.
   * @return {[string, string[]]} A command to execute directly and additional arguments as an array.
   */
  getPythonExecutable() {
    if (os.type() !== 'Windows_NT') {
      return ['python3', []];
    }

    const override = ['RCLNODEJS_PYTHON', 'PYTHON'].find(
      (variable) => process.env[variable]
    );
    const candidates = [];
    if (override) {
      candidates.push([process.env[override], []]);
    } else {
      if (process.env.CONDA_PREFIX) {
        candidates.push([
          path.win32.join(process.env.CONDA_PREFIX, 'python.exe'),
          [],
        ]);
      }
      candidates.push(['python', []], ['python3', []], ['py', ['-3']]);
    }
    for (const [executable, args] of candidates) {
      if (isPython3(executable, args)) return [executable, args];
    }
    if (override) {
      throw new Error(
        `Cannot run Python 3 using ${override}=${JSON.stringify(process.env[override])}. ` +
          'Set it to a Python 3 executable, without quotes or arguments.'
      );
    }
    throw new Error(
      'Could not find Python 3. Activate your ROS/Pixi environment or set ' +
        'RCLNODEJS_PYTHON to its Python executable. Tried: ' +
        candidates
          .map(([executable, args]) => [executable, ...args].join(' '))
          .join(', ')
    );
  },
};

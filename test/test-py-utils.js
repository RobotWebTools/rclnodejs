import assert from 'node:assert/strict';
import childProcess from 'node:child_process';
import os from 'node:os';
import sinon from 'sinon';
import pyUtils from '../rosidl_parser/py_utils.cjs';

describe('ROS interface generator Python discovery', function () {
  const sandbox = sinon.createSandbox();
  let originalEnv;
  let probe;

  beforeEach(function () {
    originalEnv = process.env;
    process.env = {};
    sandbox.stub(os, 'type').returns('Windows_NT');
    probe = sandbox.stub(childProcess, 'spawnSync').returns({
      status: null,
      error: new Error('not found'),
      stdout: '',
      stderr: '',
    });
  });

  afterEach(function () {
    process.env = originalEnv;
    sandbox.restore();
  });

  function available(executable, args = []) {
    probe
      .withArgs(
        executable,
        [...args, '-c', sinon.match.string],
        sinon.match.object
      )
      .returns({ status: 0, stdout: '3\n', stderr: '' });
  }

  it('prefers an explicit override and preserves a path containing spaces', function () {
    const executable = 'D:\\My Python\\python.exe';
    process.env.RCLNODEJS_PYTHON = executable;
    process.env.PYTHON = 'another-python';
    process.env.CONDA_PREFIX = 'D:\\Another Environment';
    available(executable);

    assert.deepEqual(pyUtils.getPythonExecutable(), [executable, []]);
    assert.equal(probe.callCount, 1);
    assert.equal(probe.firstCall.args[2].shell, false);
    assert.ok(probe.firstCall.args[2].timeout > 0);
  });

  it('honors the conventional PYTHON override when no dedicated override is set', function () {
    process.env.PYTHON = 'custom-python';
    available('custom-python');
    assert.deepEqual(pyUtils.getPythonExecutable(), ['custom-python', []]);
  });

  for (const variable of ['RCLNODEJS_PYTHON', 'PYTHON']) {
    it(`does not silently fall back from an invalid ${variable} override`, function () {
      process.env[variable] = 'missing-python';
      available('python');
      assert.throws(() => pyUtils.getPythonExecutable(), new RegExp(variable));
      assert.equal(probe.callCount, 1);
    });
  }

  it('uses the active Windows Pixi/Conda interpreter without requiring py', function () {
    process.env.CONDA_PREFIX = 'E:\\Portable ROS Environment';
    const executable = 'E:\\Portable ROS Environment\\python.exe';
    available(executable);
    assert.deepEqual(pyUtils.getPythonExecutable(), [executable, []]);
    assert.equal(probe.callCount, 1);
  });

  it('uses an active POSIX Conda interpreter before system Python', function () {
    os.type.returns('Linux');
    process.env.CONDA_PREFIX = '/opt/ros environment';
    const executable = '/opt/ros environment/bin/python3';
    available(executable);
    assert.deepEqual(pyUtils.getPythonExecutable(), [executable, []]);
  });

  it('finds Python on Windows PATH when no launcher is installed', function () {
    available('python');
    assert.deepEqual(pyUtils.getPythonExecutable(), ['python', []]);
  });

  it('skips Python 2 on PATH and tries the next candidate', function () {
    probe.withArgs('python').returns({ status: 0, stdout: '2\n', stderr: '' });
    available('python3');
    assert.deepEqual(pyUtils.getPythonExecutable(), ['python3', []]);
  });

  it('retains the Windows launcher as a fallback with its -3 argument', function () {
    available('py', ['-3']);
    assert.deepEqual(pyUtils.getPythonExecutable(), ['py', ['-3']]);
  });

  it('keeps python3 first on Linux and macOS', function () {
    for (const platform of ['Linux', 'Darwin']) {
      os.type.returns(platform);
      available('python3');
      assert.deepEqual(pyUtils.getPythonExecutable(), ['python3', []]);
    }
  });

  it('rejects an explicit interpreter that is not Python 3', function () {
    process.env.RCLNODEJS_PYTHON = 'python2';
    probe.withArgs('python2').returns({ status: 0, stdout: '2\n', stderr: '' });
    assert.throws(() => pyUtils.getPythonExecutable(), /Python 3/);
  });

  it('reports how to configure Python when all candidates fail', function () {
    assert.throws(
      () => pyUtils.getPythonExecutable(),
      /Python 3.*RCLNODEJS_PYTHON/
    );
  });
});

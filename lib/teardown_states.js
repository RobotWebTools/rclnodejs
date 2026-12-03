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

export const NodeTeardownState = Object.freeze({
  // Teardown is idle; the node may still be spinning.
  IDLE: 'idle',
  // Stop execution and destroy entities; ignore reentrant destruction.
  TEARING_DOWN: 'tearing_down',
  // Entity cleanup finished; final node cleanup is in progress.
  FINALIZING: 'finalizing',
  // New work stays blocked, but destroy() can retry incomplete cleanup.
  CLOSED: 'closed',
});

export const ContextTeardownState = Object.freeze({
  // Shutdown is idle; ROS initialization is checked separately.
  IDLE: 'idle',
  // Shutdown is running; reject new work and ignore reentrant shutdown calls.
  TEARING_DOWN: 'tearing_down',
  // Defer native shutdown until active node teardowns finish.
  WAITING_FOR_NODE_TEARDOWN: 'waiting_for_node_teardown',
  // Context shutdown completed; further shutdown calls are ignored.
  CLOSED: 'closed',
});

/** @ignore */
export function assertEntityCreationAllowed(node) {
  if (node._teardownState !== NodeTeardownState.IDLE) {
    throw new Error(
      'Cannot create entities while the node is being destroyed or has been destroyed.'
    );
  }
  if (node.context._teardownState !== ContextTeardownState.IDLE) {
    throw new Error(
      'Cannot create entities while the context is shutting down or shut down.'
    );
  }
}

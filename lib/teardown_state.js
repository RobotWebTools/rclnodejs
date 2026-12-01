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

export const TeardownState = Object.freeze({
  // Teardown is idle, not necessarily the node; ROS initialization is separate.
  IDLE: 'idle',
  // Teardown is running; reject new work and ignore reentrant teardown calls.
  TEARING_DOWN: 'tearing_down',
  // Node-only: entity cleanup finished; native node cleanup is in progress.
  FINALIZING: 'finalizing',
  // Context-only: defer native shutdown until active node teardowns finish.
  WAITING_FOR_NODE_TEARDOWN: 'waiting_for_node_teardown',
  // New work stays blocked, but incomplete cleanup can still be retried.
  CLOSED: 'closed',
});

/** @ignore */
export function assertEntityCreationAllowed(node) {
  if (node._lifecycleState !== TeardownState.IDLE) {
    throw new Error(
      'Cannot create entities while the node is being destroyed or has been destroyed.'
    );
  }
  if (node.context._lifecycleState !== TeardownState.IDLE) {
    throw new Error(
      'Cannot create entities while the context is shutting down or shut down.'
    );
  }
}

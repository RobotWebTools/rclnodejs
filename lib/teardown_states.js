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

// Transitions:
//   ALIVE -> TEARING_DOWN -> FINALIZING -> INVALIDATED
//   TEARING_DOWN -> previous state (ALIVE or INVALIDATED) on early error
//   INVALIDATED -> TEARING_DOWN (retry only; never returns to ALIVE)
export const NodeTeardownState = Object.freeze({
  // Node is alive and not tearing down; it may or may not be spinning.
  ALIVE: 'alive',
  // Stop spinning and destroy child entities; ignore reentrant destruction.
  TEARING_DOWN: 'tearing_down',
  // Child entities destroyed; releasing the node's own resources.
  FINALIZING: 'finalizing',
  // New work stays blocked, but destroy() can retry incomplete cleanup.
  INVALIDATED: 'invalidated',
});

// Transitions:
//   ALIVE -> TEARING_DOWN -> DONE (terminal; never returns to ALIVE)
//   TEARING_DOWN -> WAITING_FOR_NODE_TEARDOWN -> ALIVE (resumes/retries shutdown)
//   TEARING_DOWN -> ALIVE on error
export const ContextTeardownState = Object.freeze({
  // Context is alive and not shutting down; ROS initialization is checked separately.
  ALIVE: 'alive',
  // Shutdown is running; reject new work and ignore reentrant shutdown calls.
  TEARING_DOWN: 'tearing_down',
  // Defer native shutdown until active node teardowns finish.
  WAITING_FOR_NODE_TEARDOWN: 'waiting_for_node_teardown',
  // Context shutdown completed; further shutdown calls are ignored.
  DONE: 'done',
});

/** @ignore */
export function assertEntityCreationAllowed(node) {
  if (node._teardownState !== NodeTeardownState.ALIVE) {
    throw new Error(
      'Cannot create entities while the node is being destroyed or has been destroyed.'
    );
  }
  if (node.context._teardownState !== ContextTeardownState.ALIVE) {
    throw new Error(
      'Cannot create entities while the context is shutting down or shut down.'
    );
  }
}

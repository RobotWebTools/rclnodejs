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

export const LifecycleState = Object.freeze({
  OPEN: 'open',
  CLOSING: 'closing',
  FINALIZING: 'finalizing',
  WAITING_FOR_NODE_TEARDOWN: 'waiting_for_node_teardown',
  CLOSED: 'closed',
});

/** @ignore */
export function assertEntityCreationAllowed(node) {
  if (node._lifecycleState !== LifecycleState.OPEN) {
    throw new Error(
      'Cannot create entities while the node is being destroyed or has been destroyed.'
    );
  }
  if (node.context._lifecycleState !== LifecycleState.OPEN) {
    throw new Error(
      'Cannot create entities while the context is shutting down or shut down.'
    );
  }
}

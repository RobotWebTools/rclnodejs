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

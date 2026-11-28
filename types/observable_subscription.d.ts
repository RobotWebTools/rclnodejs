declare module 'rclnodejs' {
  /**
   * A wrapper that provides RxJS Observable support for ROS 2 subscriptions.
   * The node owns the underlying subscription and completes the observable
   * when that subscription or the node is destroyed.
   */
  class ObservableSubscription<T = any> {
    /**
     * Get the RxJS Observable for this subscription.
     * Use this to pipe operators and subscribe to messages.
     */
    readonly observable: import('rxjs').Observable<T>;

    /**
     * Get the underlying ROS 2 subscription.
     */
    readonly subscription: Subscription;

    /**
     * Get the topic name.
     */
    readonly topic: string;

    /**
     * Check if the underlying subscription has been destroyed, including by
     * node teardown.
     */
    readonly isDestroyed: boolean;

    /**
     * Destroy the underlying ROS 2 subscription through its node and complete
     * the observable. Destruction is idempotent and can be retried if handle
     * synchronization fails before native cleanup.
     * Unsubscribing from the observable alone does not destroy the subscription.
     */
    complete(): void;

    /**
     * Alias for complete() for consistency with RxJS naming.
     */
    destroy(): void;
  }
}

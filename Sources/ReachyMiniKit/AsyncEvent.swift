import Foundation

/// `threading.Event` equivalent awaitable from Swift concurrency:
/// `set()` wakes all waiters; `wait(timeout:)` returns whether the event was
/// set before the deadline.
public final class AsyncEvent: @unchecked Sendable {
    private let lock = NSLock()
    private var isSetFlag = false
    private var waiters: [UUID: CheckedContinuation<Void, Never>] = [:]

    public init() {}

    public func set() {
        let resumed: [CheckedContinuation<Void, Never>] = lock.withLock {
            isSetFlag = true
            let all = Array(waiters.values)
            waiters.removeAll()
            return all
        }
        for waiter in resumed {
            waiter.resume()
        }
    }

    public func clear() {
        lock.withLock { isSetFlag = false }
    }

    public var isSet: Bool {
        lock.withLock { isSetFlag }
    }

    /// Wait until set or timeout; returns true if the event was set.
    public func wait(timeout: TimeInterval) async -> Bool {
        if isSet { return true }
        let id = UUID()
        let waitTask = Task {
            await withCheckedContinuation { (continuation: CheckedContinuation<Void, Never>) in
                let alreadySet: Bool = lock.withLock {
                    if isSetFlag { return true }
                    waiters[id] = continuation
                    return false
                }
                if alreadySet {
                    continuation.resume()
                }
            }
        }
        let timeoutTask = Task { [weak self] in
            try? await Task.sleep(for: .seconds(timeout))
            guard let self else { return }
            let continuation: CheckedContinuation<Void, Never>? = self.lock.withLock {
                self.waiters.removeValue(forKey: id)
            }
            continuation?.resume()
        }
        await waitTask.value
        timeoutTask.cancel()
        return isSet
    }
}

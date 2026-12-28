//! Threads that evaluate cross sections, counted over the whole program. The
//! optimizer evaluates several designs at once, each with a thread per core
//! for its sections: 8 designs on 8 cores were 64 threads, and as the memory
//! allocator keeps what a thread has freed, 4 GB for matrices of which 1 GB
//! was in use (Legacy wing). Now a design gets its workers as others end.

use std::sync::{Condvar, Mutex};

/// Free slots; None before the first use.
static FREE: Mutex<Option<usize>> = Mutex::new(None);
static RETURNED: Condvar = Condvar::new();

/// The right to run one worker, given back when dropped. A holder must not ask
/// for a second one.
pub(super) struct WorkerSlot(());

impl WorkerSlot {
    /// Wait for one of as many slots as there are cores.
    pub(super) fn wait() -> Self {
        let mut free = FREE.lock().unwrap_or_else(|e| e.into_inner());
        loop {
            let cores = || std::thread::available_parallelism().map_or(1, |n| n.get());
            let count = free.get_or_insert_with(cores);
            if *count > 0 {
                *count -= 1;
                return WorkerSlot(());
            }
            free = RETURNED.wait(free).unwrap_or_else(|e| e.into_inner());
        }
    }
}

impl Drop for WorkerSlot {
    fn drop(&mut self) {
        let mut free = FREE.lock().unwrap_or_else(|e| e.into_inner());
        if let Some(count) = free.as_mut() {
            *count += 1;
        }
        RETURNED.notify_one();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::{AtomicUsize, Ordering};

    /// Four times as many threads as cores: never more than one per core
    /// inside, and all of them get their turn.
    #[test]
    fn no_more_workers_than_cores_at_once() {
        let cores = std::thread::available_parallelism().map_or(1, |n| n.get());
        let (inside, most, done) = (
            AtomicUsize::new(0),
            AtomicUsize::new(0),
            AtomicUsize::new(0),
        );
        std::thread::scope(|scope| {
            for _ in 0..4 * cores {
                scope.spawn(|| {
                    let _slot = WorkerSlot::wait();
                    let now = inside.fetch_add(1, Ordering::SeqCst) + 1;
                    most.fetch_max(now, Ordering::SeqCst);
                    std::thread::sleep(std::time::Duration::from_millis(5));
                    inside.fetch_sub(1, Ordering::SeqCst);
                    done.fetch_add(1, Ordering::SeqCst);
                });
            }
        });
        assert!(most.load(Ordering::SeqCst) <= cores);
        assert_eq!(done.load(Ordering::SeqCst), 4 * cores);
    }
}

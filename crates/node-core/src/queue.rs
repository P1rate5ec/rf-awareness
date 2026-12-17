//! Bounded FIFO with drop accounting.
//!
//! Policy: when full, the *new* item is dropped (tail drop) and counted. Old events keep
//! their sequence order and the hub sees a gap it can attribute via `Health.dropped_events`.

use core::sync::atomic::{AtomicU32, Ordering};
use heapless::Deque;

/// Lock-free drop counter, for places where the queue itself is an Embassy channel
/// (e.g. a failed `try_send` from the Wi-Fi callback).
#[derive(Debug, Default)]
pub struct DropCounter(AtomicU32);

impl DropCounter {
    pub const fn new() -> Self {
        Self(AtomicU32::new(0))
    }
    /// Count one dropped item (saturating at `u32::MAX`).
    pub fn inc(&self) {
        // Explicit CAS loop: `fetch_update` is deprecated on newer toolchains and its
        // replacement `try_update` is not available on the 1.97 baseline.
        let mut cur = self.0.load(Ordering::Relaxed);
        while let Some(next) = cur.checked_add(1) {
            match self
                .0
                .compare_exchange_weak(cur, next, Ordering::Relaxed, Ordering::Relaxed)
            {
                Ok(_) => return,
                Err(actual) => cur = actual,
            }
        }
    }
    pub fn get(&self) -> u32 {
        self.0.load(Ordering::Relaxed)
    }
}

/// Bounded FIFO of capacity `N` that counts what it had to drop.
#[derive(Debug)]
pub struct EventQueue<T, const N: usize> {
    q: Deque<T, N>,
    dropped: u32,
    high_water: usize,
}

impl<T, const N: usize> Default for EventQueue<T, N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<T, const N: usize> EventQueue<T, N> {
    pub const fn new() -> Self {
        Self {
            q: Deque::new(),
            dropped: 0,
            high_water: 0,
        }
    }

    /// Enqueue; returns `false` (and counts a drop) if the queue is full.
    pub fn push(&mut self, item: T) -> bool {
        match self.q.push_back(item) {
            Ok(()) => {
                self.high_water = self.high_water.max(self.q.len());
                true
            }
            Err(_) => {
                self.dropped = self.dropped.saturating_add(1);
                false
            }
        }
    }

    pub fn pop(&mut self) -> Option<T> {
        self.q.pop_front()
    }

    pub fn len(&self) -> usize {
        self.q.len()
    }

    pub fn is_empty(&self) -> bool {
        self.q.is_empty()
    }

    pub const fn capacity(&self) -> usize {
        N
    }

    /// Total items dropped since creation (saturating).
    pub fn dropped(&self) -> u32 {
        self.dropped
    }

    /// Highest occupancy seen; useful for sizing in Phase 1.
    pub fn high_water(&self) -> usize {
        self.high_water
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn tail_drop_and_counts() {
        let mut q: EventQueue<u32, 2> = EventQueue::new();
        assert!(q.push(1));
        assert!(q.push(2));
        assert!(!q.push(3));
        assert_eq!(q.dropped(), 1);
        assert_eq!(q.pop(), Some(1));
        assert!(q.push(4));
        assert_eq!(q.pop(), Some(2));
        assert_eq!(q.pop(), Some(4));
        assert_eq!(q.pop(), None);
        assert_eq!(q.high_water(), 2);
    }

    #[test]
    fn drop_counter_saturates() {
        let c = DropCounter(AtomicU32::new(u32::MAX - 1));
        c.inc();
        c.inc();
        assert_eq!(c.get(), u32::MAX);
    }

    proptest! {
        /// Conservation: everything pushed is either popped (in order) or counted as dropped.
        #[test]
        fn conservation(ops in proptest::collection::vec(any::<bool>(), 0..500)) {
            let mut q: EventQueue<u32, 8> = EventQueue::new();
            let mut pushed = 0u32;
            let mut accepted = std::vec::Vec::new();
            let mut popped = std::vec::Vec::new();
            for push in ops {
                if push {
                    if q.push(pushed) { accepted.push(pushed); }
                    pushed += 1;
                } else if let Some(v) = q.pop() {
                    popped.push(v);
                }
                prop_assert!(q.len() <= 8);
            }
            while let Some(v) = q.pop() { popped.push(v); }
            prop_assert_eq!(&popped, &accepted);
            prop_assert_eq!(popped.len() as u32 + q.dropped(), pushed);
        }
    }
}

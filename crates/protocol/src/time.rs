//! The system's time, and how nodes keep it.
//!
//! The core holds the time: the ground station sets it with
//! [`Request::SetTime`], and the core sends it in its every
//! [`Message::Heartbeat`]. Every other node:
//!
//! - takes its time only from the core's heartbeat (`from` is [`Node::Core`]),
//!   never from another node's, so no node can sync from a node that synced
//!   from it;
//! - ties that time to the moment the heartbeat's frame was received, not to
//!   when it got round to handling it, so its own queues add no error;
//! - sends its time back in its own heartbeat, `None` until it has one, so the
//!   core can check it;
//! - stamps its sensor messages with it.
//!
//! [`SyncedClock`] keeps the first two rules.
//!
//! Every sync moves the clock by the drift since the last one, a few tens of
//! µs with 20 to 50 ppm crystals. A move forward is applied at once. A move
//! back of up to [`MAX_HOLD_US`] is applied by holding the clock still until
//! it catches up, so the time a node reads never goes backwards. A larger one
//! means the time itself was set back, by the ground station, and is applied
//! at once.
//!
//! [`Request::SetTime`]: crate::packet::Request::SetTime
//! [`Message::Heartbeat`]: crate::packet::Message::Heartbeat
//! [`Node::Core`]: crate::packet::Node::Core

/// Largest move back a sync makes by holding the clock still rather than
/// setting it back.
pub const MAX_HOLD_US: u64 = 1_000;

/// A node's Unix time (µs, UTC), kept from the core's heartbeats on top of a
/// local monotonic clock in µs, such as the time since boot.
#[derive(Debug, Clone, Copy, Default)]
pub struct SyncedClock {
    anchor: Option<Anchor>,
}

#[derive(Debug, Clone, Copy)]
struct Anchor {
    /// The time was `unix_us` at local time `local_us`.
    unix_us: u64,
    local_us: u64,
    /// From local time `floor_local_us` on the clock reads at least
    /// `floor_unix_us`: what it read when it was moved back.
    floor_local_us: u64,
    floor_unix_us: u64,
}

/// What a [`SyncedClock::sync`] did.
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub enum Sync {
    /// The clock had no time yet.
    First,
    /// Moved by `offset_us`: positive if it was behind the core.
    Adjusted { offset_us: i64 },
    /// More than [`MAX_HOLD_US`] ahead of the core: set back at once.
    Reset { offset_us: i64 },
}

impl SyncedClock {
    pub const fn new() -> Self {
        Self { anchor: None }
    }

    /// The time at local time `local_us`, `None` until the first sync.
    ///
    /// It never goes backwards for local times from the last sync on. An
    /// earlier local time, such as a sample taken before the sync, reads on
    /// the new time without the hold, as the sync's correction applies to it
    /// too.
    pub fn unix_us_at(&self, local_us: u64) -> Option<u64> {
        let a = self.anchor?;
        let unix_us = shift(a.unix_us, a.local_us, local_us);
        Some(if local_us >= a.floor_local_us {
            unix_us.max(a.floor_unix_us)
        } else {
            unix_us
        })
    }

    /// Take the time from one of the core's heartbeats: `unix_us` is the time
    /// it carries, `received_us` the local time its frame was received, and
    /// `now_us` the local time now, no earlier than any time read so far.
    pub fn sync(&mut self, unix_us: u64, received_us: u64, now_us: u64) -> Sync {
        let Some(old_us) = self.unix_us_at(now_us) else {
            self.anchor = Some(Anchor::new(unix_us, received_us));
            return Sync::First;
        };

        let new_us = shift(unix_us, received_us, now_us);
        let offset_us = new_us as i64 - old_us as i64;
        let mut anchor = Anchor::new(unix_us, received_us);

        if offset_us < -(MAX_HOLD_US as i64) {
            self.anchor = Some(anchor);
            return Sync::Reset { offset_us };
        }
        // Hold at what the clock reads now until the new time passes it.
        anchor.floor_local_us = now_us;
        anchor.floor_unix_us = old_us;
        self.anchor = Some(anchor);
        Sync::Adjusted { offset_us }
    }
}

impl Anchor {
    fn new(unix_us: u64, local_us: u64) -> Self {
        Self {
            unix_us,
            local_us,
            floor_local_us: 0,
            floor_unix_us: 0,
        }
    }
}

/// The time at local time `to`, if it was `unix_us` at local time `from`.
fn shift(unix_us: u64, from: u64, to: u64) -> u64 {
    if to >= from {
        unix_us + (to - from)
    } else {
        unix_us.saturating_sub(from - to)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const T: u64 = 1_700_000_000_000_000;

    #[test]
    fn no_time_until_synced() {
        let mut clock = SyncedClock::new();
        assert_eq!(clock.unix_us_at(5), None);

        // Received at local 100, handled at local 150.
        assert_eq!(clock.sync(T, 100, 150), Sync::First);
        assert_eq!(clock.unix_us_at(150), Some(T + 50));
        assert_eq!(clock.unix_us_at(90), Some(T - 10));
    }

    #[test]
    fn steps_forward() {
        let mut clock = SyncedClock::new();
        clock.sync(T, 0, 0);

        // One second later the core is 40 µs ahead of this clock.
        let sync = clock.sync(T + 1_000_040, 1_000_000, 1_000_010);
        assert_eq!(sync, Sync::Adjusted { offset_us: 40 });
        assert_eq!(clock.unix_us_at(1_000_010), Some(T + 1_000_050));
    }

    #[test]
    fn holds_instead_of_going_back() {
        let mut clock = SyncedClock::new();
        clock.sync(T, 0, 0);

        // The core is 40 µs behind: the clock read T + 1_000_010 at 1_000_010.
        let sync = clock.sync(T + 999_960, 1_000_000, 1_000_010);
        assert_eq!(sync, Sync::Adjusted { offset_us: -40 });

        let mut last = 0;
        for local in 1_000_010..1_000_100 {
            let now = clock.unix_us_at(local).unwrap();
            assert!(now >= last, "went back at {local}");
            last = now;
        }
        // Held until the new time caught up, then follows it.
        assert_eq!(clock.unix_us_at(1_000_049), Some(T + 1_000_010));
        assert_eq!(clock.unix_us_at(1_000_060), Some(T + 1_000_020));

        // A sample from before the sync gets the corrected time.
        assert_eq!(clock.unix_us_at(1_000_000), Some(T + 999_960));
    }

    #[test]
    fn resets_when_set_back() {
        let mut clock = SyncedClock::new();
        clock.sync(T, 0, 0);

        // The ground station set the time back an hour.
        let hour = 3_600_000_000;
        let sync = clock.sync(T + 1_000_000 - hour, 1_000_000, 1_000_000);
        assert_eq!(
            sync,
            Sync::Reset {
                offset_us: -(hour as i64)
            }
        );
        assert_eq!(clock.unix_us_at(1_000_001), Some(T + 1_000_001 - hour));
    }
}

use core::cell::{Cell, RefCell};
use defmt::warn;
use embassy_stm32::{
    Peri,
    peripherals::RTC,
    rtc::{self, DateTime, DayOfWeek, RtcConfig, RtcError, RtcTimeProvider},
    time::Hertz,
};
use embassy_sync::blocking_mutex::{Mutex, raw::CriticalSectionRawMutex};
use embassy_time::Instant;
use static_cell::StaticCell;

#[derive(Clone, Copy)]
struct Anchor {
    unix_us: u64,
    at: Instant,
}

struct Inner {
    rtc: rtc::Rtc,
    provider: RtcTimeProvider,
}

static RTC: StaticCell<Mutex<CriticalSectionRawMutex, RefCell<Inner>>> = StaticCell::new();
static ANCHOR: Mutex<CriticalSectionRawMutex, Cell<Option<Anchor>>> = Mutex::new(Cell::new(None));

pub struct Config {
    pub p: Peri<'static, RTC>,
    pub subsec_freq: Hertz,
}

#[derive(Clone, Copy)]
pub struct Rtc {
    inner: &'static Mutex<CriticalSectionRawMutex, RefCell<Inner>>,
}

impl Rtc {
    pub fn init(config: Config) -> (Self, Clock) {
        let Config { p, subsec_freq } = config;

        let mut config = RtcConfig::default();
        config.frequency = subsec_freq;

        let (rtc, provider) = rtc::Rtc::new(p, config);

        let rtc = Self {
            inner: RTC.init(Mutex::new(RefCell::new(Inner { rtc, provider }))),
        };

        if let Err(e) = rtc.resync() {
            warn!("rtc not set yet: {}", e);
        }

        (rtc, Clock)
    }

    pub fn set_datetime(&self, t: DateTime) -> Result<(), RtcError> {
        self.inner.lock(|i| i.borrow_mut().rtc.set_datetime(t))?;
        self.resync()
    }

    pub fn resync(&self) -> Result<(), RtcError> {
        let dt = self.inner.lock(|i| i.borrow().provider.now())?;
        let at = Instant::now();
        let anchor = Anchor {
            unix_us: to_unix_us(&dt),
            at,
        };
        ANCHOR.lock(|a| a.set(Some(anchor)));
        Ok(())
    }

    /// Set the time: it was `unix_us` at `at`.
    ///
    /// The clock takes it to the µs. Reading it back from the RTC, which
    /// keeps it across resets, would truncate it to the RTC's 1/256 s.
    pub fn set_unix_us_at(&self, unix_us: u64, at: Instant) -> Result<(), RtcError> {
        let now_us = unix_us + Instant::now().saturating_duration_since(at).as_micros();
        let dt = from_unix_us(now_us).map_err(RtcError::InvalidDateTime)?;
        self.inner.lock(|i| i.borrow_mut().rtc.set_datetime(dt))?;
        ANCHOR.lock(|a| a.set(Some(Anchor { unix_us, at })));
        Ok(())
    }
}

#[derive(Clone, Copy)]
pub struct Clock;

impl Clock {
    pub fn now(&self) -> Instant {
        Instant::now()
    }

    pub fn unix_us(&self) -> Option<u64> {
        self.unix_us_at(Instant::now())
    }

    pub fn unix_us_at(&self, t: Instant) -> Option<u64> {
        let anchor = ANCHOR.lock(|anchor| anchor.get())?;
        Some(if t >= anchor.at {
            anchor.unix_us + (t - anchor.at).as_micros()
        } else {
            anchor.unix_us.saturating_sub((anchor.at - t).as_micros())
        })
    }
}

fn to_unix_us(dt: &DateTime) -> u64 {
    let (y, m, d) = (dt.year() as i64, dt.month() as i64, dt.day() as i64);
    let y = if m <= 2 { y - 1 } else { y };
    let era = y.div_euclid(400);
    let yoe = y - era * 400;
    let doy = (153 * ((m + 9) % 12) + 2) / 5 + d - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    let days = era * 146_097 + doe - 719_468;
    let secs =
        days * 86_400 + dt.hour() as i64 * 3600 + dt.minute() as i64 * 60 + dt.second() as i64;
    secs as u64 * 1_000_000 + dt.microsecond() as u64
}

fn from_unix_us(unix_us: u64) -> Result<DateTime, rtc::DateTimeError> {
    let secs = unix_us / 1_000_000;
    let usecond = (unix_us % 1_000_000) as u32;
    let days = (secs / 86_400) as i64;
    let sod = secs % 86_400;

    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    let y = yoe + era * 400 + if m <= 2 { 1 } else { 0 };

    // 1970-01-01 was a Thursday.
    let dow = match days.rem_euclid(7) {
        0 => DayOfWeek::Thursday,
        1 => DayOfWeek::Friday,
        2 => DayOfWeek::Saturday,
        3 => DayOfWeek::Sunday,
        4 => DayOfWeek::Monday,
        5 => DayOfWeek::Tuesday,
        _ => DayOfWeek::Wednesday,
    };

    // The RTC stores the year as two BCD digits on top of 2000: embassy
    // underflows below that and writes garbage past 2099.
    if !(2000..=2099).contains(&y) {
        return Err(rtc::DateTimeError::InvalidYear);
    }

    DateTime::from(
        y as u16,
        m as u8,
        d as u8,
        dow,
        (sod / 3600) as u8,
        (sod / 60 % 60) as u8,
        (sod % 60) as u8,
        usecond,
    )
}

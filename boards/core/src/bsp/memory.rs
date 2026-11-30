use super::spi::SpiDevice;
use core::fmt::{self, Debug, Display};
use defmt::Format;
use embassy_sync::{
    blocking_mutex::raw::CriticalSectionRawMutex,
    mutex::{Mutex, MutexGuard},
};
use embassy_time::{Duration, Instant, Timer};
use embedded_hal_async::spi::{self, Operation};
use embedded_storage_async::nor_flash::{
    ErrorType, NorFlash, NorFlashError, NorFlashErrorKind, ReadNorFlash,
};
use static_cell::StaticCell;

pub const CAPACITY: u32 = 32 * 1024 * 1024;
pub const PAGE_SIZE: u32 = 256;
pub const SECTOR_SIZE: u32 = 4 * 1024;
pub const BLOCK_SIZE: u32 = 64 * 1024;
pub const JEDEC_ID: [u8; 3] = [0x01, 0x60, 0x19];

const MAX_READ_CHUNK: usize = 32 * 1024;

mod cmd {
    pub const WRITE_ENABLE: u8 = 0x06;
    pub const READ_SR1: u8 = 0x05;
    pub const READ_SR2: u8 = 0x07;
    pub const CLEAR_STATUS: u8 = 0x30;
    pub const READ_JEDEC_ID: u8 = 0x9F;
    pub const FAST_READ_4B: u8 = 0x0C;
    pub const PAGE_PROGRAM_4B: u8 = 0x12;
    pub const SECTOR_ERASE_4B: u8 = 0x21;
    pub const BLOCK_ERASE_4B: u8 = 0xDC;
    pub const CHIP_ERASE: u8 = 0x60;
    pub const POWER_DOWN: u8 = 0xB9;
    pub const RELEASE_POWER_DOWN: u8 = 0xAB;
    pub const RESET_ENABLE: u8 = 0x66;
    pub const RESET: u8 = 0x99;
}

mod sr1 {
    pub const WIP: u8 = 1 << 0;
    pub const WEL: u8 = 1 << 1;
}

mod sr2 {
    pub const P_ERR: u8 = 1 << 5;
    pub const E_ERR: u8 = 1 << 6;
}

#[derive(Clone, Copy)]
struct Timing {
    poll: Duration,
    timeout: Duration,
}

const PAGE_PROGRAM: Timing = Timing {
    poll: Duration::from_micros(100),
    timeout: Duration::from_millis(20),
};
const SECTOR_ERASE: Timing = Timing {
    poll: Duration::from_millis(1),
    timeout: Duration::from_secs(2),
};
const BLOCK_ERASE: Timing = Timing {
    poll: Duration::from_millis(5),
    timeout: Duration::from_secs(5),
};
const CHIP_ERASE: Timing = Timing {
    poll: Duration::from_millis(100),
    timeout: Duration::from_secs(600),
};
const RESET_RECOVERY: Timing = Timing {
    poll: Duration::from_millis(1),
    timeout: Duration::from_secs(2),
};

#[derive(Debug)]
pub enum Error<E> {
    Spi(E),
    UnexpectedId([u8; 3]),
    NotAligned,
    OutOfBounds,
    WriteNotEnabled,
    ProgramFailed,
    EraseFailed,
    Timeout,
}

impl<E: Debug> NorFlashError for Error<E> {
    fn kind(&self) -> NorFlashErrorKind {
        match self {
            Error::NotAligned => NorFlashErrorKind::NotAligned,
            Error::OutOfBounds => NorFlashErrorKind::OutOfBounds,
            _ => NorFlashErrorKind::Other,
        }
    }
}

impl<E: Debug> Format for Error<E> {
    fn format(&self, f: defmt::Formatter) {
        match self {
            Error::Spi(e) => defmt::write!(f, "Spi({})", defmt::Debug2Format(e)),
            Error::UnexpectedId(id) => defmt::write!(f, "UnexpectedId({:02x})", id),
            Error::NotAligned => defmt::write!(f, "NotAligned"),
            Error::OutOfBounds => defmt::write!(f, "OutOfBounds"),
            Error::WriteNotEnabled => defmt::write!(f, "WriteNotEnabled"),
            Error::ProgramFailed => defmt::write!(f, "ProgramFailed"),
            Error::EraseFailed => defmt::write!(f, "EraseFailed"),
            Error::Timeout => defmt::write!(f, "Timeout"),
        }
    }
}

impl<E: Debug> Display for Error<E> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Error::Spi(e) => write!(f, "SPI transfer failed: {e:?}"),
            Error::UnexpectedId([m, t, c]) => write!(
                f,
                "unexpected JEDEC ID {m:02x} {t:02x} {c:02x} (expected {:02x} {:02x} {:02x})",
                JEDEC_ID[0], JEDEC_ID[1], JEDEC_ID[2]
            ),
            Error::NotAligned => f.write_str("address or length not aligned"),
            Error::OutOfBounds => f.write_str("access out of bounds"),
            Error::WriteNotEnabled => f.write_str("write enable latch did not set"),
            Error::ProgramFailed => f.write_str("program operation failed"),
            Error::EraseFailed => f.write_str("erase operation failed"),
            Error::Timeout => f.write_str("operation timed out"),
        }
    }
}

type Flash = S25fl256l<SpiDevice>;

static MEMORY: StaticCell<Mutex<CriticalSectionRawMutex, Flash>> = StaticCell::new();

/// Shared handle to the board's flash. Cheap to copy; lock it for each
/// sequence of operations that must not be interleaved with other users.
#[derive(Clone, Copy)]
pub struct Memory {
    flash: &'static Mutex<CriticalSectionRawMutex, Flash>,
}

impl Memory {
    pub async fn init(spi: SpiDevice) -> Result<Self, Error<<SpiDevice as spi::ErrorType>::Error>> {
        let flash = S25fl256l::new(spi).await?;
        Ok(Self {
            flash: MEMORY.init(Mutex::new(flash)),
        })
    }

    pub async fn lock(&self) -> MutexGuard<'static, CriticalSectionRawMutex, Flash> {
        self.flash.lock().await
    }
}

pub struct S25fl256l<SPI> {
    spi: SPI,
}

impl<SPI: spi::SpiDevice> S25fl256l<SPI> {
    pub async fn new(spi: SPI) -> Result<Self, Error<SPI::Error>> {
        let mut flash = Self { spi };

        flash.command(cmd::RELEASE_POWER_DOWN).await?;
        Timer::after_micros(50).await;

        flash.command(cmd::RESET_ENABLE).await?;
        flash.command(cmd::RESET).await?;
        Timer::after_millis(1).await;
        flash.wait_idle(RESET_RECOVERY).await?;
        flash.command(cmd::CLEAR_STATUS).await?;

        let id = flash.jedec_id().await?;
        if id != JEDEC_ID {
            return Err(Error::UnexpectedId(id));
        }

        Ok(flash)
    }

    pub fn release(self) -> SPI {
        self.spi
    }

    pub async fn jedec_id(&mut self) -> Result<[u8; 3], Error<SPI::Error>> {
        let mut id = [0u8; 3];
        self.spi
            .transaction(&mut [
                Operation::Write(&[cmd::READ_JEDEC_ID]),
                Operation::Read(&mut id),
            ])
            .await
            .map_err(Error::Spi)?;
        Ok(id)
    }

    pub async fn erase_chip(&mut self) -> Result<(), Error<SPI::Error>> {
        self.write_enable().await?;
        self.command(cmd::CHIP_ERASE).await?;
        self.wait_idle(CHIP_ERASE).await
    }

    pub async fn power_down(&mut self) -> Result<(), Error<SPI::Error>> {
        self.command(cmd::POWER_DOWN).await
    }

    pub async fn wake_up(&mut self) -> Result<(), Error<SPI::Error>> {
        self.command(cmd::RELEASE_POWER_DOWN).await?;
        Timer::after_micros(50).await;
        Ok(())
    }

    async fn command(&mut self, op: u8) -> Result<(), Error<SPI::Error>> {
        self.spi.write(&[op]).await.map_err(Error::Spi)
    }

    async fn read_register(&mut self, op: u8) -> Result<u8, Error<SPI::Error>> {
        let mut value = [0u8];
        self.spi
            .transaction(&mut [Operation::Write(&[op]), Operation::Read(&mut value)])
            .await
            .map_err(Error::Spi)?;
        Ok(value[0])
    }

    async fn write_enable(&mut self) -> Result<(), Error<SPI::Error>> {
        self.command(cmd::WRITE_ENABLE).await?;
        if self.read_register(cmd::READ_SR1).await? & sr1::WEL == 0 {
            return Err(Error::WriteNotEnabled);
        }
        Ok(())
    }

    async fn wait_idle(&mut self, timing: Timing) -> Result<(), Error<SPI::Error>> {
        let deadline = Instant::now() + timing.timeout;
        loop {
            let status2 = self.read_register(cmd::READ_SR2).await?;
            if status2 & (sr2::P_ERR | sr2::E_ERR) != 0 {
                self.command(cmd::CLEAR_STATUS).await?;
                return Err(if status2 & sr2::E_ERR != 0 {
                    Error::EraseFailed
                } else {
                    Error::ProgramFailed
                });
            }

            if self.read_register(cmd::READ_SR1).await? & sr1::WIP == 0 {
                return Ok(());
            }

            if Instant::now() >= deadline {
                return Err(Error::Timeout);
            }
            Timer::after(timing.poll).await;
        }
    }

    async fn erase_unit(
        &mut self,
        op: u8,
        addr: u32,
        timing: Timing,
    ) -> Result<(), Error<SPI::Error>> {
        self.write_enable().await?;
        self.spi
            .write(&addr_command(op, addr))
            .await
            .map_err(Error::Spi)?;
        self.wait_idle(timing).await
    }
}

fn addr_command(op: u8, addr: u32) -> [u8; 5] {
    let a = addr.to_be_bytes();
    [op, a[0], a[1], a[2], a[3]]
}

fn check_bounds<E>(offset: u32, len: usize) -> Result<(), Error<E>> {
    match (offset as usize).checked_add(len) {
        Some(end) if end <= CAPACITY as usize => Ok(()),
        _ => Err(Error::OutOfBounds),
    }
}

impl<SPI: spi::SpiDevice> ErrorType for S25fl256l<SPI> {
    type Error = Error<SPI::Error>;
}

impl<SPI: spi::SpiDevice> ReadNorFlash for S25fl256l<SPI> {
    const READ_SIZE: usize = 1;

    async fn read(&mut self, offset: u32, bytes: &mut [u8]) -> Result<(), Self::Error> {
        check_bounds(offset, bytes.len())?;

        let mut addr = offset;
        for chunk in bytes.chunks_mut(MAX_READ_CHUNK) {
            let mut header = [0u8; 6]; // opcode + 4 address bytes + 1 dummy byte (8 cycles)
            header[..5].copy_from_slice(&addr_command(cmd::FAST_READ_4B, addr));
            self.spi
                .transaction(&mut [Operation::Write(&header), Operation::Read(chunk)])
                .await
                .map_err(Error::Spi)?;
            addr += chunk.len() as u32;
        }
        Ok(())
    }

    fn capacity(&self) -> usize {
        CAPACITY as usize
    }
}

impl<SPI: spi::SpiDevice> NorFlash for S25fl256l<SPI> {
    const WRITE_SIZE: usize = 1;
    const ERASE_SIZE: usize = SECTOR_SIZE as usize;

    async fn erase(&mut self, from: u32, to: u32) -> Result<(), Self::Error> {
        if from > to || to > CAPACITY {
            return Err(Error::OutOfBounds);
        }
        if !from.is_multiple_of(SECTOR_SIZE) || !to.is_multiple_of(SECTOR_SIZE) {
            return Err(Error::NotAligned);
        }

        let mut addr = from;
        while addr < to {
            if addr.is_multiple_of(BLOCK_SIZE) && to - addr >= BLOCK_SIZE {
                self.erase_unit(cmd::BLOCK_ERASE_4B, addr, BLOCK_ERASE)
                    .await?;
                addr += BLOCK_SIZE;
            } else {
                self.erase_unit(cmd::SECTOR_ERASE_4B, addr, SECTOR_ERASE)
                    .await?;
                addr += SECTOR_SIZE;
            }
        }
        Ok(())
    }

    async fn write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), Self::Error> {
        check_bounds(offset, bytes.len())?;

        let mut addr = offset;
        let mut rest = bytes;
        while !rest.is_empty() {
            // A page program wraps around inside its 256-byte page, so never cross one.
            let room = (PAGE_SIZE - addr % PAGE_SIZE) as usize;
            let (chunk, tail) = rest.split_at(room.min(rest.len()));

            self.write_enable().await?;
            self.spi
                .transaction(&mut [
                    Operation::Write(&addr_command(cmd::PAGE_PROGRAM_4B, addr)),
                    Operation::Write(chunk),
                ])
                .await
                .map_err(Error::Spi)?;
            self.wait_idle(PAGE_PROGRAM).await?;

            addr += chunk.len() as u32;
            rest = tail;
        }
        Ok(())
    }
}

//! W25Q128JV SPI NOR flash. References: Winbond W25Q128JV datasheet.

use embedded_hal_async::delay::DelayNs;
use embedded_hal_async::spi::{Operation, SpiDevice};

const CMD_JEDEC_ID: u8 = 0x9F;
const CMD_READ_SR1: u8 = 0x05;
const CMD_READ_SR2: u8 = 0x35;
const CMD_READ_SR3: u8 = 0x15;
const CMD_WRITE_ENABLE: u8 = 0x06;
const CMD_READ_DATA: u8 = 0x03;
const CMD_PAGE_PROGRAM: u8 = 0x02;
const CMD_SECTOR_ERASE: u8 = 0x20;
const CMD_CHIP_ERASE: u8 = 0xC7;

pub const PAGE_LEN: usize = 256;
pub const SECTOR_LEN: u32 = 4096;
pub const CAPACITY: u32 = 16 * 1024 * 1024;

pub const PAGE_CNT: u32 = CAPACITY / PAGE_LEN as u32;

/// Winbond EFh, W25Q128JV-IQ/JQ 4018h. IM/JM parts report EF 70 18.
pub const JEDEC_ID: [u8; 3] = [0xEF, 0x40, 0x18];

/// tPUW: write instructions are ignored until 5 ms after power-up.
const POWER_UP_MS: u32 = 5;

const SR1_BUSY: u8 = 1 << 0;
const SR1_WEL: u8 = 1 << 1;
const SR1_BP: u8 = 0b111 << 2;
const SR2_CMP: u8 = 1 << 6;
const SR3_WPS: u8 = 1 << 2;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Status {
    pub sr1: u8,
    pub sr2: u8,
    pub sr3: u8,
}

impl Status {
    pub fn busy(&self) -> bool {
        self.sr1 & SR1_BUSY != 0
    }

    /// BP2..0 = 0, CMP = 0, WPS = 0. CMP = 1 with BP = 0 protects the whole array.
    pub fn unprotected(&self) -> bool {
        self.sr1 & SR1_BP == 0 && self.sr2 & SR2_CMP == 0 && self.sr3 & SR3_WPS == 0
    }
}

#[derive(Debug, PartialEq, Eq)]
pub enum Error<E> {
    Spi(E),
    JedecId([u8; 3]),
    /// SR1 after Write Enable: WEL not set, or still BUSY (the chip ignores commands while busy).
    WriteEnable(u8),
    /// SR1 at the last poll.
    Timeout(u8),
    Unaligned(u32),
    OutOfRange(u32),
}

/// 24-bit address, MSB first.
fn addr_bytes(addr: u32) -> [u8; 3] {
    let [_, a2, a1, a0] = addr.to_be_bytes();
    [a2, a1, a0]
}

fn check<E>(addr: u32, align: u32, len: usize) -> Result<(), Error<E>> {
    if !addr.is_multiple_of(align) {
        return Err(Error::Unaligned(addr));
    }
    if addr as usize + len > CAPACITY as usize {
        return Err(Error::OutOfRange(addr));
    }
    Ok(())
}

pub struct W25q<SPI> {
    spi: SPI,
}

impl<SPI: SpiDevice> W25q<SPI> {
    pub fn new(spi: SPI) -> Self {
        Self { spi }
    }

    /// Waits tPUW, then checks the JEDEC ID.
    pub async fn init(&mut self, delay: &mut impl DelayNs) -> Result<(), Error<SPI::Error>> {
        delay.delay_ms(POWER_UP_MS).await;
        let id = self.jedec_id().await?;
        if id != JEDEC_ID {
            return Err(Error::JedecId(id));
        }
        Ok(())
    }

    pub async fn jedec_id(&mut self) -> Result<[u8; 3], Error<SPI::Error>> {
        let mut id = [0u8; 3];
        self.cmd_read(CMD_JEDEC_ID, &mut id).await?;
        Ok(id)
    }

    pub async fn status(&mut self) -> Result<Status, Error<SPI::Error>> {
        Ok(Status {
            sr1: self.read_reg(CMD_READ_SR1).await?,
            sr2: self.read_reg(CMD_READ_SR2).await?,
            sr3: self.read_reg(CMD_READ_SR3).await?,
        })
    }

    pub async fn read(&mut self, addr: u32, buf: &mut [u8]) -> Result<(), Error<SPI::Error>> {
        check(addr, 1, buf.len())?;
        let [a2, a1, a0] = addr_bytes(addr);
        self.spi
            .transaction(&mut [
                Operation::Write(&[CMD_READ_DATA, a2, a1, a0]),
                Operation::Read(buf),
            ])
            .await
            .map_err(Error::Spi)
    }

    /// Starts programming one page and returns; follow with `wait_ready`.
    pub async fn page_program(
        &mut self,
        addr: u32,
        data: &[u8; PAGE_LEN],
    ) -> Result<(), Error<SPI::Error>> {
        check(addr, PAGE_LEN as u32, PAGE_LEN)?;
        self.write_enable().await?;
        let [a2, a1, a0] = addr_bytes(addr);
        self.spi
            .transaction(&mut [
                Operation::Write(&[CMD_PAGE_PROGRAM, a2, a1, a0]),
                Operation::Write(data),
            ])
            .await
            .map_err(Error::Spi)
    }

    /// Starts erasing one 4 KB sector and returns; follow with `wait_ready`.
    pub async fn sector_erase(&mut self, addr: u32) -> Result<(), Error<SPI::Error>> {
        check(addr, SECTOR_LEN, SECTOR_LEN as usize)?;
        self.write_enable().await?;
        let [a2, a1, a0] = addr_bytes(addr);
        self.spi
            .write(&[CMD_SECTOR_ERASE, a2, a1, a0])
            .await
            .map_err(Error::Spi)
    }

    /// Starts erasing the whole chip and returns; poll with `busy`.
    /// The chip ignores it if any block is protected.
    pub async fn chip_erase(&mut self) -> Result<(), Error<SPI::Error>> {
        self.write_enable().await?;
        self.spi.write(&[CMD_CHIP_ERASE]).await.map_err(Error::Spi)
    }

    /// One SR1 read. A missing chip reads 0xFF: busy forever, so callers need a deadline.
    pub async fn busy(&mut self) -> Result<bool, Error<SPI::Error>> {
        Ok(self.read_reg(CMD_READ_SR1).await? & SR1_BUSY != 0)
    }

    /// Polls BUSY in separate short transactions, `poll_us` apart.
    pub async fn wait_ready(
        &mut self,
        delay: &mut impl DelayNs,
        poll_us: u32,
        max_polls: u32,
    ) -> Result<(), Error<SPI::Error>> {
        let mut sr1 = 0;
        for _ in 0..max_polls {
            sr1 = self.read_reg(CMD_READ_SR1).await?;
            if sr1 & SR1_BUSY == 0 {
                return Ok(());
            }
            delay.delay_us(poll_us).await;
        }
        Err(Error::Timeout(sr1))
    }

    async fn write_enable(&mut self) -> Result<(), Error<SPI::Error>> {
        self.spi
            .write(&[CMD_WRITE_ENABLE])
            .await
            .map_err(Error::Spi)?;
        let sr1 = self.read_reg(CMD_READ_SR1).await?;
        if sr1 & (SR1_WEL | SR1_BUSY) != SR1_WEL {
            return Err(Error::WriteEnable(sr1));
        }
        Ok(())
    }

    async fn read_reg(&mut self, cmd: u8) -> Result<u8, Error<SPI::Error>> {
        let mut b = [0u8];
        self.cmd_read(cmd, &mut b).await?;
        Ok(b[0])
    }

    async fn cmd_read(&mut self, cmd: u8, buf: &mut [u8]) -> Result<(), Error<SPI::Error>> {
        self.spi
            .transaction(&mut [Operation::Write(&[cmd]), Operation::Read(buf)])
            .await
            .map_err(Error::Spi)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use embassy_futures::block_on;
    use embedded_hal_async::spi::ErrorKind;
    use embedded_hal_mock::eh1::delay::NoopDelay;
    use embedded_hal_mock::eh1::spi::{Mock, Transaction as T};

    fn rd(cmd: u8, data: &[u8]) -> Vec<T<u8>> {
        vec![
            T::transaction_start(),
            T::write_vec(vec![cmd]),
            T::read_vec(data.to_vec()),
            T::transaction_end(),
        ]
    }

    fn wr(bytes: &[u8]) -> Vec<T<u8>> {
        vec![
            T::transaction_start(),
            T::write_vec(bytes.to_vec()),
            T::transaction_end(),
        ]
    }

    fn write_enable(sr1: u8) -> Vec<T<u8>> {
        [wr(&[CMD_WRITE_ENABLE]), rd(CMD_READ_SR1, &[sr1])].concat()
    }

    fn with_dev<R>(expect: &[T<u8>], f: impl AsyncFnOnce(&mut W25q<Mock<u8>>) -> R) -> R {
        let mut spi = Mock::new(expect);
        let mut dev = W25q::new(spi.clone());
        let r = block_on(f(&mut dev));
        spi.done();
        r
    }

    fn init(id: [u8; 3]) -> Result<(), Error<ErrorKind>> {
        with_dev(&rd(CMD_JEDEC_ID, &id), async |d| {
            d.init(&mut NoopDelay::new()).await
        })
    }

    #[test]
    fn init_ok() {
        assert_eq!(init(JEDEC_ID), Ok(()));
    }

    #[test]
    fn init_rejects_im_variant() {
        assert_eq!(
            init([0xEF, 0x70, 0x18]),
            Err(Error::JedecId([0xEF, 0x70, 0x18]))
        );
    }

    #[test]
    fn init_rejects_no_device() {
        assert_eq!(init([0xFF; 3]), Err(Error::JedecId([0xFF; 3])));
    }

    #[test]
    fn status_reads_three_registers() {
        let expect = [
            rd(CMD_READ_SR1, &[0x00]),
            rd(CMD_READ_SR2, &[0x02]),
            rd(CMD_READ_SR3, &[0x60]),
        ]
        .concat();
        let st = with_dev(&expect, async |d| d.status().await).unwrap();
        assert_eq!(
            st,
            Status {
                sr1: 0x00,
                sr2: 0x02,
                sr3: 0x60
            }
        );
        assert!(!st.busy());
        assert!(st.unprotected());
    }

    #[test]
    fn protection_bits() {
        let s = |sr1, sr2, sr3| Status { sr1, sr2, sr3 };
        assert!(!s(0x04, 0x02, 0x00).unprotected()); // BP0
        assert!(!s(0x00, 0x42, 0x00).unprotected()); // CMP, BP = 0: all protected
        assert!(!s(0x00, 0x02, 0x04).unprotected()); // WPS: individual block locks
        assert!(s(0x03, 0x02, 0x00).unprotected()); // BUSY, WEL are not protection
        assert!(s(0x03, 0x02, 0x00).busy());
    }

    #[test]
    fn read_sends_address_msb_first() {
        let expect = [
            T::transaction_start(),
            T::write_vec(vec![CMD_READ_DATA, 0x12, 0x34, 0x56]),
            T::read_vec(vec![1, 2, 3, 4]),
            T::transaction_end(),
        ];
        let mut buf = [0u8; 4];
        let r = with_dev(&expect, async |d| d.read(0x123456, &mut buf).await);
        assert_eq!(r, Ok(()));
        assert_eq!(buf, [1, 2, 3, 4]);
    }

    #[test]
    fn page_program_bytes() {
        let data: [u8; PAGE_LEN] = core::array::from_fn(|i| i as u8);
        let expect = [
            write_enable(SR1_WEL),
            vec![
                T::transaction_start(),
                T::write_vec(vec![CMD_PAGE_PROGRAM, 0x12, 0x30, 0x00]),
                T::write_vec(data.to_vec()),
                T::transaction_end(),
            ],
        ]
        .concat();
        let r = with_dev(&expect, async |d| d.page_program(0x123000, &data).await);
        assert_eq!(r, Ok(()));
    }

    #[test]
    fn sector_erase_bytes() {
        let expect = [
            write_enable(SR1_WEL),
            wr(&[CMD_SECTOR_ERASE, 0x12, 0x30, 0x00]),
        ]
        .concat();
        let r = with_dev(&expect, async |d| d.sector_erase(0x123000).await);
        assert_eq!(r, Ok(()));
    }

    #[test]
    fn bad_addresses_send_nothing() {
        let page = [0u8; PAGE_LEN];
        let mut buf = [0u8; 2];
        with_dev(&[], async |d| {
            assert_eq!(
                d.page_program(0x123080, &page).await,
                Err(Error::Unaligned(0x123080))
            );
            assert_eq!(
                d.sector_erase(0x123100).await,
                Err(Error::Unaligned(0x123100))
            );
            assert_eq!(
                d.page_program(CAPACITY, &page).await,
                Err(Error::OutOfRange(CAPACITY))
            );
            assert_eq!(
                d.read(CAPACITY - 1, &mut buf).await,
                Err(Error::OutOfRange(CAPACITY - 1))
            );
        });
    }

    #[test]
    fn write_enable_not_latched() {
        let r = with_dev(&write_enable(0x00), async |d| d.sector_erase(0).await);
        assert_eq!(r, Err(Error::WriteEnable(0x00)));
    }

    #[test]
    fn write_enable_while_busy() {
        let r = with_dev(&write_enable(SR1_WEL | SR1_BUSY), async |d| {
            d.sector_erase(0).await
        });
        assert_eq!(r, Err(Error::WriteEnable(0x03)));
    }

    #[test]
    fn wait_ready_after_busy_polls() {
        let expect = [
            rd(CMD_READ_SR1, &[0x03]),
            rd(CMD_READ_SR1, &[0x03]),
            rd(CMD_READ_SR1, &[0x00]),
        ]
        .concat();
        let r = with_dev(&expect, async |d| {
            d.wait_ready(&mut NoopDelay::new(), 100, 5).await
        });
        assert_eq!(r, Ok(()));
    }

    #[test]
    fn wait_ready_times_out_on_missing_chip() {
        let expect = [rd(CMD_READ_SR1, &[0xFF]), rd(CMD_READ_SR1, &[0xFF])].concat();
        let r = with_dev(&expect, async |d| {
            d.wait_ready(&mut NoopDelay::new(), 100, 2).await
        });
        assert_eq!(r, Err(Error::Timeout(0xFF)));
    }

    #[test]
    fn chip_erase_bytes() {
        let expect = [write_enable(SR1_WEL), wr(&[CMD_CHIP_ERASE])].concat();
        let r = with_dev(&expect, async |d| d.chip_erase().await);
        assert_eq!(r, Ok(()));
    }

    #[test]
    fn chip_erase_refused_while_busy() {
        // No C7h goes out if write enable fails.
        let r = with_dev(&write_enable(SR1_WEL | SR1_BUSY), async |d| {
            d.chip_erase().await
        });
        assert_eq!(r, Err(Error::WriteEnable(0x03)));
    }

    #[test]
    fn busy_is_one_sr1_read() {
        let expect = [
            rd(CMD_READ_SR1, &[0x03]),
            rd(CMD_READ_SR1, &[0x00]),
            rd(CMD_READ_SR1, &[0xFF]),
        ]
        .concat();
        let r = with_dev(&expect, async |d| {
            [d.busy().await, d.busy().await, d.busy().await]
        });
        assert_eq!(r, [Ok(true), Ok(false), Ok(true)]); // 0xFF: missing chip reads busy
    }
}

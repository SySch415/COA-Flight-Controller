//! BMP581 barometer over SPI. Register references: BST-BMP581-DS004-13.

use embedded_hal_async::delay::DelayNs;
use embedded_hal_async::spi::{Operation, SpiDevice};

const READ: u8 = 0x80;

const REG_CHIP_ID: u8 = 0x01;
const REG_INT_CONFIG: u8 = 0x14;
const REG_INT_SOURCE: u8 = 0x15;
/// Start of the data burst: TEMP XLSB..MSB (0x1D-0x1F), PRESS XLSB..MSB (0x20-0x22).
const REG_TEMP_XLSB: u8 = 0x1D;
const REG_INT_STATUS: u8 = 0x27;
const REG_STATUS: u8 = 0x28;
const REG_DSP_CONFIG: u8 = 0x30;
const REG_DSP_IIR: u8 = 0x31;
const REG_OSR_CONFIG: u8 = 0x36;
const REG_ODR_CONFIG: u8 = 0x37;
const REG_OSR_EFF: u8 = 0x38;
const REG_CMD: u8 = 0x7E;

pub const CHIP_ID: u8 = 0x50;
const CMD_SOFT_RESET: u8 = 0xB6;

const STATUS_NVM_RDY: u8 = 1 << 1;
const STATUS_NVM_ERR: u8 = 1 << 2;
/// INT_STATUS after power-up or soft reset (DS 4.3.9).
const INT_STATUS_POR: u8 = 1 << 4;
const OSR_PRESS_EN: u8 = 1 << 6;
const OSR_EFF_ODR_VALID: u8 = 1 << 7;
const ODR_DEEP_DIS: u8 = 1 << 7;
const MODE_STANDBY: u8 = 0b00;
const MODE_NORMAL: u8 = 0b01;
/// Pad drive 0x3 (reset value), enabled, push-pull, active high, pulsed (90-121 µs).
const INT_CONFIG: u8 = 0x3A;
const INT_SOURCE_DRDY: u8 = 1 << 0;

/// t_powup and tsoft_res: 2 ms max.
const RESET_MS: u32 = 2;
/// tstandby 2.5 ms, t_startup 3 ms.
const MODE_CHANGE_MS: u32 = 3;

/// ODR_CONFIG.odr code for 50.056 Hz.
pub const ODR_50HZ: u8 = 0x0F;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Osr {
    X1 = 0,
    X2,
    X4,
    X8,
    X16,
    X32,
    X64,
    X128,
}

/// IIR stays bypassed (reset value): raw data is logged, filtering is done on the host side.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    pub osr_p: Osr,
    pub osr_t: Osr,
    /// ODR_CONFIG.odr code (5 bits).
    pub odr: u8,
}

impl Config {
    /// OSR_P ×16 is the highest that still allows 50 Hz (DS Table 7).
    pub const M2: Self = Self {
        osr_p: Osr::X16,
        osr_t: Osr::X1,
        odr: ODR_50HZ,
    };

    fn osr_reg(&self) -> u8 {
        OSR_PRESS_EN | (self.osr_p as u8) << 3 | self.osr_t as u8
    }

    fn odr_reg(&self, mode: u8) -> u8 {
        ODR_DEEP_DIS | (self.odr & 0x1F) << 2 | mode
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Raw {
    /// 1/64 Pa, 24 bits.
    pub pressure: u32,
    /// 1/65536 °C, sign-extended from 24 bits.
    pub temp: i32,
}

impl Raw {
    pub fn pressure_pa(&self) -> f32 {
        self.pressure as f32 / 64.0
    }

    pub fn temp_c(&self) -> f32 {
        self.temp as f32 / 65536.0
    }

    /// 1/256 °C, as stored in the log.
    pub fn temp_log(&self) -> i16 {
        (self.temp >> 8) as i16
    }
}

#[derive(Debug, PartialEq, Eq)]
pub enum Error<E> {
    Spi(E),
    ChipId(u8),
    /// STATUS: NVM not ready or NVM error.
    Nvm(u8),
    /// INT_STATUS after reset is not POR only.
    NoPor(u8),
    /// OSR_EFF: ODR/OSR combination rejected; the sensor fell back to default OSR.
    InvalidOdr(u8),
}

pub struct Bmp581<SPI> {
    spi: SPI,
}

impl<SPI: SpiDevice> Bmp581<SPI> {
    pub fn new(spi: SPI) -> Self {
        Self { spi }
    }

    /// Soft reset, self-check, configure, start NORMAL mode.
    pub async fn init(
        &mut self,
        delay: &mut impl DelayNs,
        cfg: &Config,
    ) -> Result<(), Error<SPI::Error>> {
        delay.delay_ms(RESET_MS).await;
        // The interface starts in I2C and after soft reset returns to I2C; one
        // SPI access switches it to SPI, and that read returns invalid data.
        self.read_reg(REG_CHIP_ID).await?;
        self.write_reg(REG_CMD, CMD_SOFT_RESET).await?;
        delay.delay_ms(RESET_MS).await;
        self.read_reg(REG_CHIP_ID).await?;

        let id = self.read_reg(REG_CHIP_ID).await?;
        if id != CHIP_ID {
            return Err(Error::ChipId(id));
        }
        let status = self.read_reg(REG_STATUS).await?;
        if status & (STATUS_NVM_RDY | STATUS_NVM_ERR) != STATUS_NVM_RDY {
            return Err(Error::Nvm(status));
        }
        let int_status = self.read_reg(REG_INT_STATUS).await?;
        if int_status != INT_STATUS_POR {
            return Err(Error::NoPor(int_status));
        }

        // deep_dis takes it from DEEP STANDBY to STANDBY, where all config is writable.
        self.write_reg(REG_ODR_CONFIG, cfg.odr_reg(MODE_STANDBY))
            .await?;
        delay.delay_ms(MODE_CHANGE_MS).await;
        self.write_reg(REG_OSR_CONFIG, cfg.osr_reg()).await?;
        self.write_reg(REG_INT_SOURCE, INT_SOURCE_DRDY).await?;
        self.write_reg(REG_INT_CONFIG, INT_CONFIG).await?;
        self.write_reg(REG_ODR_CONFIG, cfg.odr_reg(MODE_NORMAL))
            .await?;
        delay.delay_ms(MODE_CHANGE_MS).await;

        // The ODR/OSR check only runs in NORMAL mode.
        let osr_eff = self.read_reg(REG_OSR_EFF).await?;
        if osr_eff & OSR_EFF_ODR_VALID == 0 {
            return Err(Error::InvalidOdr(osr_eff));
        }
        Ok(())
    }

    /// One burst over all data registers; shadowing keeps P and T from the same sample (DS 4.5.1).
    pub async fn read(&mut self) -> Result<Raw, Error<SPI::Error>> {
        let mut b = [0u8; 6];
        self.read_regs(REG_TEMP_XLSB, &mut b).await?;
        Ok(Raw {
            temp: i32::from_le_bytes([0, b[0], b[1], b[2]]) >> 8,
            pressure: u32::from_le_bytes([b[3], b[4], b[5], 0]),
        })
    }

    async fn read_regs(&mut self, reg: u8, buf: &mut [u8]) -> Result<(), Error<SPI::Error>> {
        self.spi
            .transaction(&mut [Operation::Write(&[reg | READ]), Operation::Read(buf)])
            .await
            .map_err(Error::Spi)
    }

    async fn read_reg(&mut self, reg: u8) -> Result<u8, Error<SPI::Error>> {
        let mut b = [0u8];
        self.read_regs(reg, &mut b).await?;
        Ok(b[0])
    }

    async fn write_reg(&mut self, reg: u8, val: u8) -> Result<(), Error<SPI::Error>> {
        self.spi.write(&[reg, val]).await.map_err(Error::Spi)
    }

    /// returns actual configued values for osr, odr, dsp, and iir
    pub async fn config_regs(&mut self) -> Result<[u8; 4], Error<SPI::Error>> {
        Ok([
            self.read_reg(REG_OSR_CONFIG).await?,
            self.read_reg(REG_ODR_CONFIG).await?,
            self.read_reg(REG_DSP_CONFIG).await?,
            self.read_reg(REG_DSP_IIR).await?,
        ])
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use embassy_futures::block_on;
    use embedded_hal_mock::eh1::delay::NoopDelay;
    use embedded_hal_mock::eh1::spi::{Mock, Transaction as T};

    fn rd(reg: u8, data: &[u8]) -> Vec<T<u8>> {
        vec![
            T::transaction_start(),
            T::write_vec(vec![reg | READ]),
            T::read_vec(data.to_vec()),
            T::transaction_end(),
        ]
    }

    fn wr(reg: u8, val: u8) -> Vec<T<u8>> {
        vec![
            T::transaction_start(),
            T::write_vec(vec![reg, val]),
            T::transaction_end(),
        ]
    }

    /// Init up to and including the INT_STATUS read.
    fn checks(id: u8, status: u8, int_status: u8) -> Vec<T<u8>> {
        [
            rd(REG_CHIP_ID, &[0x00]),
            wr(REG_CMD, CMD_SOFT_RESET),
            rd(REG_CHIP_ID, &[0x00]),
            rd(REG_CHIP_ID, &[id]),
            rd(REG_STATUS, &[status]),
            rd(REG_INT_STATUS, &[int_status]),
        ]
        .concat()
    }

    fn config(osr_eff: u8) -> Vec<T<u8>> {
        [
            wr(REG_ODR_CONFIG, 0xBC),
            wr(REG_OSR_CONFIG, 0x60),
            wr(REG_INT_SOURCE, 0x01),
            wr(REG_INT_CONFIG, 0x3A),
            wr(REG_ODR_CONFIG, 0xBD),
            rd(REG_OSR_EFF, &[osr_eff]),
        ]
        .concat()
    }

    fn run_init(expect: &[T<u8>]) -> Result<(), Error<embedded_hal_async::spi::ErrorKind>> {
        let mut spi = Mock::new(expect);
        let mut dev = Bmp581::new(spi.clone());
        let r = block_on(dev.init(&mut NoopDelay::new(), &Config::M2));
        spi.done();
        r
    }

    #[test]
    fn m2_register_values() {
        let c = Config::M2;
        assert_eq!(c.osr_reg(), 0x60); // press_en, OSR_P ×16, OSR_T ×1
        assert_eq!(c.odr_reg(MODE_STANDBY), 0xBC); // deep_dis, 50 Hz, standby
        assert_eq!(c.odr_reg(MODE_NORMAL), 0xBD);
    }

    #[test]
    fn init_ok() {
        let expect = [checks(CHIP_ID, 0x02, 0x10), config(0x84)].concat();
        assert_eq!(run_init(&expect), Ok(()));
    }

    #[test]
    fn init_wrong_chip_id() {
        let expect = checks(0x00, 0x02, 0x10);
        let expect = &expect[..expect.len() - 8]; // stops after the CHIP_ID check
        assert_eq!(run_init(expect), Err(Error::ChipId(0x00)));
    }

    #[test]
    fn init_nvm_error() {
        let expect = checks(CHIP_ID, 0x06, 0x10);
        let expect = &expect[..expect.len() - 4];
        assert_eq!(run_init(expect), Err(Error::Nvm(0x06)));
    }

    #[test]
    fn init_no_por() {
        let expect = checks(CHIP_ID, 0x02, 0x00);
        assert_eq!(run_init(&expect), Err(Error::NoPor(0x00)));
    }

    #[test]
    fn init_invalid_odr() {
        let expect = [checks(CHIP_ID, 0x02, 0x10), config(0x09)].concat();
        assert_eq!(run_init(&expect), Err(Error::InvalidOdr(0x09)));
    }

    fn read(data: [u8; 6]) -> Raw {
        let mut spi = Mock::new(&rd(REG_TEMP_XLSB, &data));
        let mut dev = Bmp581::new(spi.clone());
        let raw = block_on(dev.read()).unwrap();
        spi.done();
        raw
    }

    #[test]
    fn read_sea_level_25c() {
        // T = 25 °C = 0x190000, P = 101325 Pa = 0x62F340
        let raw = read([0x00, 0x00, 0x19, 0x40, 0xF3, 0x62]);
        assert_eq!(raw.pressure_pa(), 101_325.0);
        assert_eq!(raw.temp_c(), 25.0);
        assert_eq!(raw.temp_log(), 25 * 256);
    }

    #[test]
    fn read_negative_temp() {
        // -10.5 °C = -0x0A8000 = 0xF58000 (24-bit)
        let raw = read([0x00, 0x80, 0xF5, 0x40, 0xF3, 0x62]);
        assert_eq!(raw.temp, -0x0A_8000);
        assert_eq!(raw.temp_c(), -10.5);
        assert_eq!(raw.temp_log(), -2688);
    }

    #[test]
    fn config_regs_in_header_order() {
        // Distinct values: a swapped pair would fail.
        let expect = [
            rd(REG_OSR_CONFIG, &[0x60]),
            rd(REG_ODR_CONFIG, &[0xBD]),
            rd(REG_DSP_CONFIG, &[0x2B]),
            rd(REG_DSP_IIR, &[0x00]),
        ]
        .concat();
        let mut spi = Mock::new(&expect);
        let mut dev = Bmp581::new(spi.clone());
        let regs = block_on(dev.config_regs());
        spi.done();
        assert_eq!(regs, Ok([0x60, 0xBD, 0x2B, 0x00]));
    }
}

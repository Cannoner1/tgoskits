// Adapted from SlieNce810/tgoskits at 5574bb2ff (Apache-2.0),
// drivers/soc/esp32p4/src/lp_i2c.rs.
//! ESP32-P4 LP I2C (`LP_I2C_NUM_0`) master driver over LP GPIO Matrix.
//!
//! Used primarily for camera sensor SCCB configuration (`SDA = GPIO9`, `SCL = GPIO10` on ESPP4-A).

use super::{Peripherals, regs};

const LP_I2C_CMD_WRITE: u32 = 1;
const LP_I2C_CMD_STOP: u32 = 2;
const LP_I2C_CMD_READ: u32 = 3;
const LP_I2C_CMD_RSTART: u32 = 6;

const LP_I2C_INTR_END_DETECT: u32 = 1 << 3;
const LP_I2C_INTR_ARBITRATION_LOST: u32 = 1 << 5;
const LP_I2C_INTR_TRANS_COMPLETE: u32 = 1 << 7;
const LP_I2C_INTR_TIME_OUT: u32 = 1 << 8;
const LP_I2C_INTR_NACK: u32 = 1 << 10;

/// Errors returned by [`LpI2cMaster`] transfers.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum LpI2cError {
    /// Target pin is outside `LP_GPIO` (`0..=15`) or `sda_pin == scl_pin`.
    InvalidPin,
    /// Target device did not acknowledge an address or data byte.
    Nack,
    /// Multi-master arbitration was lost on the bus.
    ArbitrationLost,
    /// Hardware SCL stretch or software polling timed out.
    Timeout,
}

/// Polling master controller for ESP32-P4 `LP_I2C` (`0x5012_2000`).
pub struct LpI2cMaster<'a> {
    periph: &'a Peripherals,
}

impl<'a> LpI2cMaster<'a> {
    /// Initializes `LP_I2C_NUM_0` on LP GPIO pins `sda_pin` and `scl_pin` (`0..=15`)
    /// at standard 100 kHz using `LP_FAST` (~17.5 MHz) as clock source.
    pub fn init(periph: &'a Peripherals, sda_pin: u8, scl_pin: u8) -> Result<Self, LpI2cError> {
        if sda_pin >= 16 || scl_pin >= 16 || sda_pin == scl_pin {
            return Err(LpI2cError::InvalidPin);
        }

        // Enable LP_I2C clock in LPPERI, select LP_FAST clock (sel = 0), and reset controller.
        let lpperi = periph.window(regs::LPPERI_BASE, regs::LPPERI_SIZE);
        let clk_en = lpperi.read::<u32>(regs::LPPERI_CLK_EN_OFFSET);
        lpperi.write::<u32>(
            regs::LPPERI_CLK_EN_OFFSET,
            clk_en | regs::LPPERI_CK_EN_LP_I2C,
        );
        let clk_sel = lpperi.read::<u32>(regs::LPPERI_CORE_CLK_SEL_OFFSET);
        lpperi.write::<u32>(
            regs::LPPERI_CORE_CLK_SEL_OFFSET,
            clk_sel & !regs::LPPERI_LP_I2C_CLK_SEL_MASK,
        );
        let rst = lpperi.read::<u32>(regs::LPPERI_RESET_EN_OFFSET);
        lpperi.write::<u32>(
            regs::LPPERI_RESET_EN_OFFSET,
            rst | regs::LPPERI_RST_EN_LP_I2C,
        );
        lpperi.write::<u32>(
            regs::LPPERI_RESET_EN_OFFSET,
            rst & !regs::LPPERI_RST_EN_LP_I2C,
        );

        // Configure LP_IOMUX pads: LP GPIO MUX_SEL=1, FUN_SEL=1 (RTCIO_LL_PIN_FUNC),
        // internal pull-up RUE=1, FUN_IE=1, DRV=2.
        let lp_iomux = periph.window(regs::LP_IOMUX_BASE, regs::LP_IOMUX_SIZE);
        let pad_val = (2u32 << regs::LP_IOMUX_PAD_DRV_SHIFT)
            | regs::LP_IOMUX_PAD_RUE
            | regs::LP_IOMUX_PAD_MUX_SEL
            | (1u32 << regs::LP_IOMUX_PAD_FUN_SEL_SHIFT)
            | regs::LP_IOMUX_PAD_FUN_IE;
        lp_iomux.write::<u32>(regs::LP_IOMUX_PAD0_OFFSET + (sda_pin as usize) * 4, pad_val);
        lp_iomux.write::<u32>(regs::LP_IOMUX_PAD0_OFFSET + (scl_pin as usize) * 4, pad_val);

        // Route open-drain bidirectional SCL/SDA signals via LP_GPIO Matrix.
        let lp_gpio = periph.window(regs::LP_GPIO_BASE, regs::LP_GPIO_SIZE);
        let pin_mask = (1u32 << sda_pin) | (1u32 << scl_pin);
        lp_gpio.write::<u32>(regs::LP_GPIO_OUT_W1TS_OFFSET, pin_mask);
        lp_gpio.write::<u32>(
            regs::LP_GPIO_PIN0_OFFSET + (sda_pin as usize) * 4,
            regs::LP_GPIO_PIN_PAD_DRIVER,
        );
        lp_gpio.write::<u32>(
            regs::LP_GPIO_PIN0_OFFSET + (scl_pin as usize) * 4,
            regs::LP_GPIO_PIN_PAD_DRIVER,
        );
        lp_gpio.write::<u32>(
            regs::LP_GPIO_FUNC0_OUT_SEL_CFG_OFFSET + (scl_pin as usize) * 4,
            regs::LP_GPIO_SIG_I2C_SCL_IDX << 3,
        );
        lp_gpio.write::<u32>(
            regs::LP_GPIO_FUNC0_OUT_SEL_CFG_OFFSET + (sda_pin as usize) * 4,
            regs::LP_GPIO_SIG_I2C_SDA_IDX << 3,
        );
        lp_gpio.write::<u32>(regs::LP_GPIO_ENABLE_W1TS_OFFSET, pin_mask);
        // sig_in_sel (bit 1) = 1 routes from LP_GPIO Matrix; func_in_sel bits [7:2] = pad index.
        lp_gpio.write::<u32>(
            regs::LP_GPIO_FUNC0_IN_SEL_CFG_OFFSET + (regs::LP_GPIO_SIG_I2C_SCL_IDX as usize) * 4,
            (1u32 << 1) | ((scl_pin as u32) << 2),
        );
        lp_gpio.write::<u32>(
            regs::LP_GPIO_FUNC0_IN_SEL_CFG_OFFSET + (regs::LP_GPIO_SIG_I2C_SDA_IDX as usize) * 4,
            (1u32 << 1) | ((sda_pin as u32) << 2),
        );

        let master = Self { periph };
        master.configure_100khz();
        Ok(master)
    }

    fn configure_100khz(&self) {
        let i2c = self.periph.window(regs::LP_I2C_BASE, regs::LP_I2C_SIZE);

        // Open-drain outputs (`sda/scl_force_out = 0`), `rx_full_ack_level = 0`,
        // MSB first, `clk_en = 1`, `arbitration_en = 0`.
        i2c.write::<u32>(regs::LP_I2C_CTR_OFFSET, 1 << 8);
        // Activate module sclk: LP_FAST (`sclk_sel = 0`), divider = 1 (`div_num = 0`), active = 1.
        i2c.write::<u32>(regs::LP_I2C_CLK_CONF_OFFSET, 1 << 21);

        // Timing derived from `i2c_ll_master_cal_bus_clk(17_500_000, 100_000)` -> `half_cycle = 87`.
        let half_cycle = 87u32;
        let scl_wait_high = half_cycle / 2 - 2; // 41
        let scl_high = half_cycle - scl_wait_high; // 46
        i2c.write::<u32>(regs::LP_I2C_SCL_LOW_PERIOD_OFFSET, half_cycle - 1);
        i2c.write::<u32>(
            regs::LP_I2C_SCL_HIGH_PERIOD_OFFSET,
            (scl_wait_high << 9) | scl_high,
        );
        i2c.write::<u32>(regs::LP_I2C_SDA_HOLD_OFFSET, (half_cycle / 4) - 1);
        i2c.write::<u32>(regs::LP_I2C_SDA_SAMPLE_OFFSET, (half_cycle / 2) - 1);
        i2c.write::<u32>(regs::LP_I2C_SCL_RSTART_SETUP_OFFSET, half_cycle - 1);
        i2c.write::<u32>(regs::LP_I2C_SCL_STOP_SETUP_OFFSET, half_cycle - 1);
        i2c.write::<u32>(regs::LP_I2C_SCL_START_HOLD_OFFSET, half_cycle - 1);
        i2c.write::<u32>(regs::LP_I2C_SCL_STOP_HOLD_OFFSET, half_cycle - 1);
        // Enable hardware timeout (1 << 5 | tout=11).
        i2c.write::<u32>(regs::LP_I2C_TO_OFFSET, (1u32 << 5) | 11);

        self.reset_fifos();
        // `CONF_UPGATE` (bit 11) commits timing/control shadow registers.
        i2c.write::<u32>(regs::LP_I2C_CTR_OFFSET, (1 << 8) | (1 << 11));
    }

    fn reset_fifos(&self) {
        let i2c = self.periph.window(regs::LP_I2C_BASE, regs::LP_I2C_SIZE);
        // Keep `FIFO_PRT_EN` (bit 14), toggle `RX_FIFO_RST` (bit 12) and `TX_FIFO_RST` (bit 13).
        let base = 1u32 << 14;
        i2c.write::<u32>(regs::LP_I2C_FIFO_CONF_OFFSET, base | (1 << 12) | (1 << 13));
        i2c.write::<u32>(regs::LP_I2C_FIFO_CONF_OFFSET, base);
    }

    fn clear_and_start(&self) -> Result<(), LpI2cError> {
        let i2c = self.periph.window(regs::LP_I2C_BASE, regs::LP_I2C_SIZE);
        i2c.write::<u32>(regs::LP_I2C_INT_CLR_OFFSET, 0xffff_ffff);
        i2c.write::<u32>(
            regs::LP_I2C_CTR_OFFSET,
            (1 << 8) | (1 << 11) | (1 << 5), // CLK_EN | CONF_UPGATE | TRANS_START
        );

        let err_mask = LP_I2C_INTR_NACK | LP_I2C_INTR_TIME_OUT | LP_I2C_INTR_ARBITRATION_LOST;
        for _ in 0..500_000 {
            let raw = i2c.read::<u32>(regs::LP_I2C_INT_RAW_OFFSET);
            if (raw & err_mask) != 0 {
                i2c.write::<u32>(regs::LP_I2C_CTR_OFFSET, (1 << 8) | (1 << 10)); // FSM_RST
                i2c.write::<u32>(regs::LP_I2C_INT_CLR_OFFSET, 0xffff_ffff);
                self.reset_fifos();
                if (raw & LP_I2C_INTR_NACK) != 0 {
                    return Err(LpI2cError::Nack);
                }
                if (raw & LP_I2C_INTR_ARBITRATION_LOST) != 0 {
                    return Err(LpI2cError::ArbitrationLost);
                }
                return Err(LpI2cError::Timeout);
            }
            if (raw & LP_I2C_INTR_TRANS_COMPLETE) != 0 || (raw & LP_I2C_INTR_END_DETECT) != 0 {
                i2c.write::<u32>(regs::LP_I2C_INT_CLR_OFFSET, 0xffff_ffff);
                return Ok(());
            }
            core::hint::spin_loop();
        }
        i2c.write::<u32>(regs::LP_I2C_CTR_OFFSET, (1 << 8) | (1 << 10));
        self.reset_fifos();
        Err(LpI2cError::Timeout)
    }

    /// Sends `START + addr7(W) + STOP` and reports whether a device acknowledged.
    /// Returns `Ok(false)` for an unpopulated address instead of an error.
    pub fn probe_addr(&self, addr7: u8) -> Result<bool, LpI2cError> {
        let i2c = self.periph.window(regs::LP_I2C_BASE, regs::LP_I2C_SIZE);
        self.reset_fifos();

        i2c.write::<u32>(regs::LP_I2C_DATA_OFFSET, (addr7 as u32) << 1);
        i2c.write::<u32>(
            regs::LP_I2C_COMD0_OFFSET,
            cmd_word(LP_I2C_CMD_RSTART, 0, false, false),
        );
        i2c.write::<u32>(
            regs::LP_I2C_COMD0_OFFSET + 4,
            cmd_word(LP_I2C_CMD_WRITE, 1, true, false),
        );
        i2c.write::<u32>(
            regs::LP_I2C_COMD0_OFFSET + 8,
            cmd_word(LP_I2C_CMD_STOP, 0, false, false),
        );

        match self.clear_and_start() {
            Ok(()) => Ok(true),
            Err(LpI2cError::Nack) => Ok(false),
            Err(error) => Err(error),
        }
    }

    /// Writes a single byte `val` to a 16-bit big-endian register `reg` on `addr7`.
    pub fn write_reg16(&self, addr7: u8, reg: u16, val: u8) -> Result<(), LpI2cError> {
        let i2c = self.periph.window(regs::LP_I2C_BASE, regs::LP_I2C_SIZE);
        self.reset_fifos();

        i2c.write::<u32>(regs::LP_I2C_DATA_OFFSET, (addr7 as u32) << 1);
        i2c.write::<u32>(regs::LP_I2C_DATA_OFFSET, ((reg >> 8) & 0xff) as u32);
        i2c.write::<u32>(regs::LP_I2C_DATA_OFFSET, (reg & 0xff) as u32);
        i2c.write::<u32>(regs::LP_I2C_DATA_OFFSET, val as u32);

        i2c.write::<u32>(
            regs::LP_I2C_COMD0_OFFSET,
            cmd_word(LP_I2C_CMD_RSTART, 0, false, false),
        );
        i2c.write::<u32>(
            regs::LP_I2C_COMD0_OFFSET + 4,
            cmd_word(LP_I2C_CMD_WRITE, 4, true, false),
        );
        i2c.write::<u32>(
            regs::LP_I2C_COMD0_OFFSET + 8,
            cmd_word(LP_I2C_CMD_STOP, 0, false, false),
        );

        self.clear_and_start()
    }

    /// Reads a single byte from a 16-bit big-endian register `reg` on `addr7`.
    pub fn read_reg16(&self, addr7: u8, reg: u16) -> Result<u8, LpI2cError> {
        let i2c = self.periph.window(regs::LP_I2C_BASE, regs::LP_I2C_SIZE);
        self.reset_fifos();

        // First phase writes `[addr_w, reg_hi, reg_lo]`; repeated START sends `[addr_r]`.
        i2c.write::<u32>(regs::LP_I2C_DATA_OFFSET, (addr7 as u32) << 1);
        i2c.write::<u32>(regs::LP_I2C_DATA_OFFSET, ((reg >> 8) & 0xff) as u32);
        i2c.write::<u32>(regs::LP_I2C_DATA_OFFSET, (reg & 0xff) as u32);
        i2c.write::<u32>(regs::LP_I2C_DATA_OFFSET, ((addr7 as u32) << 1) | 1);

        i2c.write::<u32>(
            regs::LP_I2C_COMD0_OFFSET,
            cmd_word(LP_I2C_CMD_RSTART, 0, false, false),
        );
        i2c.write::<u32>(
            regs::LP_I2C_COMD0_OFFSET + 4,
            cmd_word(LP_I2C_CMD_WRITE, 3, true, false),
        );
        i2c.write::<u32>(
            regs::LP_I2C_COMD0_OFFSET + 8,
            cmd_word(LP_I2C_CMD_RSTART, 0, false, false),
        );
        i2c.write::<u32>(
            regs::LP_I2C_COMD0_OFFSET + 12,
            cmd_word(LP_I2C_CMD_WRITE, 1, true, false),
        );
        // Send NACK (`ack_val = true`) on the single read byte before STOP.
        i2c.write::<u32>(
            regs::LP_I2C_COMD0_OFFSET + 16,
            cmd_word(LP_I2C_CMD_READ, 1, false, true),
        );
        i2c.write::<u32>(
            regs::LP_I2C_COMD0_OFFSET + 20,
            cmd_word(LP_I2C_CMD_STOP, 0, false, false),
        );

        self.clear_and_start()?;
        Ok((i2c.read::<u32>(regs::LP_I2C_DATA_OFFSET) & 0xff) as u8)
    }
}

const fn cmd_word(op_code: u32, byte_num: u8, ack_en: bool, ack_val: bool) -> u32 {
    (byte_num as u32) | ((ack_en as u32) << 8) | ((ack_val as u32) << 10) | (op_code << 11)
}

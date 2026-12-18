// Adapted from SlieNce810/tgoskits at 5574bb2ff (Apache-2.0),
// drivers/soc/esp32p4/src/gc4023.rs.
//! GalaxyCore GC4023 4MP MIPI CSI camera sensor driver (RAW10 RGGB, full or cropped output).
//!
//! Register sequences follow the ESPP4-A BSP `components/gc4023` configuration.

use super::{
    Peripherals,
    lp_i2c::{LpI2cError, LpI2cMaster},
};

/// Default 7-bit SCCB address of the GC4023 sensor.
pub const GC4023_SCCB_ADDR: u8 = 0x29;
/// Expected 16-bit chip ID (`0x03f0 << 8 | 0x03f1`).
pub const GC4023_CHIP_ID: u16 = 0x4023;
/// GC4023 output window. Offsets are even to preserve RGGB alignment.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(super) struct Window {
    pub width: u16,
    pub height: u16,
}

impl Window {
    pub const FULL: Self = Self {
        width: 1920,
        height: 1080,
    };
    // 480 pixels per LCD line. 896 rows make a whole number of 4 KiB
    // bridge requests while leaving room for a centered 854-line scanout.
    pub const PORTRAIT: Self = Self {
        width: 480,
        height: 896,
    };
    pub const PREVIEW: Self = Self {
        width: 640,
        height: 360,
    };

    const fn bytes(self) -> [u8; 8] {
        // The existing 1920x1080 table uses (row, column) = (184, 324).
        let row = 184 + (Self::FULL.height - self.height) / 2;
        let col = 324 + (Self::FULL.width - self.width) / 2;
        let [wh, wl] = self.width.to_be_bytes();
        let [hh, hl] = self.height.to_be_bytes();
        let [rh, rl] = row.to_be_bytes();
        let [ch, cl] = col.to_be_bytes();
        [wh, wl, hh, hl, rh, rl, ch, cl]
    }
}

const GC4023_REG_CHIP_ID_H: u16 = 0x03f0;
const GC4023_REG_CHIP_ID_L: u16 = 0x03f1;
const GC4023_REG_STREAM_CTRL: u16 = 0x0100;
const GC4023_REG_DELAY: u16 = 0xfffe;

/// Errors returned while probing or configuring the GC4023 sensor.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Gc4023Error {
    /// SCCB/I2C transfer failure.
    Sccb(LpI2cError),
    /// Read chip ID did not match `0x4023`.
    UnexpectedChipId(u16),
    /// Output window did not latch in standby.
    WindowReadback { reg: u16, expected: u8, actual: u8 },
}

impl From<LpI2cError> for Gc4023Error {
    fn from(value: LpI2cError) -> Self {
        Self::Sccb(value)
    }
}

/// Identity, output window and frame timing read back from the sensor.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Gc4023Info {
    /// `0x03f0`/`0x03f1`, expected to be `0x4023`. 芯片ID 
    pub chip_id: u16,
    /// Output width in pixels (`0x0094`/`0x0095`).
    pub width: u16,
    /// Output height in rows (`0x0096`/`0x0097`).
    pub height: u16,
    /// First output row (`0x0098`/`0x0099`).
    pub row: u16,
    /// First output column (`0x009a`/`0x009b`).
    pub col: u16,
    /// Line length in sensor clock periods (`0x0342`/`0x0343`).
    pub line_length: u16,
    /// Frame length in lines (`0x0340`/`0x0341`).
    pub frame_length: u16,
    /// `0x0113`, `2` selects 10-bit RAW output.
    pub data_type: u8,
    /// Whether `0x0100` has the streaming bit set.
    pub streaming: bool,
}

/// Centered `1920x1080` crop @ 25fps RAW10 over 2-lane MIPI CSI (720 Mbps/lane, 24 MHz XCLK).
const GC4023_1920X1080_25FPS_REGS: &[(u16, u8)] = &[
    (0x03fe, 0xf0),
    (0x03fe, 0x00),
    (0x03fe, 0x10),
    (0x0a38, 0x00),
    (0x0a38, 0x01),
    (0x0a20, 0x17),
    (0x061c, 0x50),
    (0x061d, 0x21),
    (0x061e, 0x60),
    (0x061f, 0x06),
    (0x0a21, 0x10),
    (0x0a34, 0x40),
    (0x0a35, 0x01),
    (0x0a36, 0x4e),
    (0x0a37, 0x06),
    (0x0314, 0x50),
    (0x0315, 0x00),
    (0x031c, 0xce),
    (0x0219, 0x47),
    (0x0342, 0x04),
    (0x0343, 0xb0),
    (0x0259, 0x05),
    (0x025a, 0xa0),
    (0x0340, 0x06),
    (0x0341, 0x72),
    (0x0347, 0x02),
    (0x0348, 0x0a),
    (0x0349, 0x08),
    (0x034a, 0x05),
    (0x034b, 0xa8),
    (0x0094, 0x07),
    (0x0095, 0x80),
    (0x0096, 0x04),
    (0x0097, 0x38),
    (0x0098, 0x00),
    (0x0099, 0xb8),
    (0x009a, 0x01),
    (0x009b, 0x44),
    (0x0709, 0x40),
    (0x0719, 0x40),
    (0x060c, 0x01),
    (0x060e, 0x08),
    (0x060f, 0x05),
    (0x070c, 0x01),
    (0x070e, 0x08),
    (0x070f, 0x05),
    (0x0909, 0x03),
    (0x0902, 0x04),
    (0x0904, 0x0b),
    (0x0907, 0x54),
    (0x0908, 0x06),
    (0x0903, 0x9d),
    (0x072a, 0x18),
    (0x0724, 0x0a),
    (0x0727, 0x0a),
    (0x072a, 0x1c),
    (0x072b, 0x0a),
    (0x1466, 0x14),
    (0x1468, 0x24),
    (0x1467, 0x24),
    (0x1469, 0x80),
    (0x146a, 0xe8),
    (0x0707, 0x07),
    (0x0737, 0x0f),
    (0x0704, 0x01),
    (0x0706, 0x02),
    (0x0716, 0x02),
    (0x0708, 0xc8),
    (0x0718, 0xc8),
    (0x061a, 0x00),
    (0x1430, 0x80),
    (0x1407, 0x10),
    (0x1408, 0x16),
    (0x1409, 0x03),
    (0x146d, 0x0e),
    (0x146e, 0x42),
    (0x146f, 0x43),
    (0x1470, 0x3c),
    (0x1471, 0x3d),
    (0x1472, 0x3a),
    (0x1473, 0x3a),
    (0x1474, 0x40),
    (0x1475, 0x46),
    (0x1420, 0x14),
    (0x1464, 0x15),
    (0x146c, 0x40),
    (0x146d, 0x40),
    (0x1423, 0x08),
    (0x1428, 0x10),
    (0x1462, 0x18),
    (0x02ce, 0x06),
    (0x143a, 0x0f),
    (0x142b, 0x88),
    (0x0245, 0xc9),
    (0x023a, 0x0c),
    (0x02cd, 0x92),
    (0x0612, 0x01),
    (0x0613, 0xc1),
    (0x0243, 0x03),
    (0x021b, 0x09),
    (0x0181, 0x0c),
    (0x0182, 0x05),
    (0x0185, 0x01),
    (0x0180, 0x46),
    (0x0100, 0x08),
    (0x0106, 0x38),
    (0x010d, 0x60),
    (0x010e, 0x09),
    (0x0113, 0x02),
    (0x0114, 0x01),
    (0x0115, 0x10),
    (0x03fe, 0x00),
    (0x0709, 0x40),
    (0x0719, 0x40),
    (0x070c, 0x01),
    (0x070e, 0x08),
    (0x070f, 0x05),
    (0x072a, 0x18),
    (0x0724, 0x0a),
    (0x0727, 0x0a),
    (0x072a, 0x1c),
    (0x072b, 0x0a),
    (0x0707, 0x07),
    (0x0737, 0x0f),
    (0x0704, 0x01),
    (0x0706, 0x02),
    (0x0716, 0x02),
    (0x0708, 0xc8),
    (0x0718, 0xc8),
    (0x0089, 0x03),
    (0x0040, 0xa3),
    (0x0075, 0x64),
    (0x0004, 0x0f),
    (0x0002, 0xab),
    (0x0053, 0x0a),
    (0x0205, 0x0c),
    (0x0202, 0x06),
    (0x0203, 0x27),
    (0x0614, 0x00),
    (0x0615, 0x00),
    (0x0238, 0x00),
    (0x027c, 0x00),
    (0x0052, 0x02),
    (0x0076, 0x01),
    (0x021a, 0x10),
    (0x0434, 0x6d),
    (0x0435, 0x6d),
    (0x0436, 0x6d),
    (0x0437, 0x6d),
    (0x0430, 0x12),
    (0x0431, 0x12),
    (0x0432, 0x12),
    (0x0433, 0x12),
    (0x0a67, 0x80),
    (0x0a54, 0x0e),
    (0x0a65, 0x10),
    (0x0a98, 0x10),
    (0x05be, 0x00),
    (0x05a9, 0x01),
    (0x0029, 0x08),
    (0x002b, 0xa8),
    (0x0a83, 0xe0),
    (0x0a72, 0x02),
    (0x0a73, 0x60),
    (0x0a75, 0x41),
    (0x0a70, 0x03),
    (0x0a5a, 0x80),
    (GC4023_REG_DELAY, 20),
    (0x05be, 0x01),
    (0x0a70, 0x00),
    (0x0080, 0x02),
    (0x0a67, 0x00),
];

/// GalaxyCore GC4023 SCCB controller wrapper.
pub struct Gc4023;

impl Gc4023 {
    /// Resets the sensor and reads back its identity, output window and frame
    /// timing. No register table is written, so every value is the sensor's
    /// own power-on default.
    pub fn probe(
        periph: &Peripherals,
        sccb: &LpI2cMaster<'_>,
        reset_pin: u8,
    ) -> Result<Gc4023Info, Gc4023Error> {
        periph.gpio_configure_output(reset_pin, false);
        periph.systimer_delay_ms(5);
        periph.gpio_set_level(reset_pin, true);
        periph.systimer_delay_ms(10);

        let pair = |hi: u16, lo: u16| -> Result<u16, Gc4023Error> {
            let high = sccb.read_reg16(GC4023_SCCB_ADDR, hi)?;
            let low = sccb.read_reg16(GC4023_SCCB_ADDR, lo)?;
            Ok(((high as u16) << 8) | low as u16)
        };

        Ok(Gc4023Info {
            chip_id: pair(GC4023_REG_CHIP_ID_H, GC4023_REG_CHIP_ID_L)?,
            width: pair(0x0094, 0x0095)?,
            height: pair(0x0096, 0x0097)?,
            row: pair(0x0098, 0x0099)?,
            col: pair(0x009a, 0x009b)?,
            line_length: pair(0x0342, 0x0343)?,
            frame_length: pair(0x0340, 0x0341)?,
            data_type: sccb.read_reg16(GC4023_SCCB_ADDR, 0x0113)?,
            streaming: sccb.read_reg16(GC4023_SCCB_ADDR, GC4023_REG_STREAM_CTRL)? & 1 != 0,
        })
    }

    /// Resets GC4023 on `reset_pin`, verifies chip ID (`0x4023`), and uploads the
    /// RAW10 table and selected output window with streaming initially paused.
    pub fn init(
        periph: &Peripherals,
        sccb: &LpI2cMaster<'_>,
        reset_pin: u8,
        window: Window,
    ) -> Result<(), Gc4023Error> {
        //使用i2c通信
        //复位引脚先拉低，再拉高
        periph.gpio_configure_output(reset_pin, false);
        periph.systimer_delay_ms(5);
        periph.gpio_set_level(reset_pin, true);
        periph.systimer_delay_ms(10);
        //获取芯片ID 
        let pid_h = sccb.read_reg16(GC4023_SCCB_ADDR, GC4023_REG_CHIP_ID_H)?;
        let pid_l = sccb.read_reg16(GC4023_SCCB_ADDR, GC4023_REG_CHIP_ID_L)?;
        let chip_id = ((pid_h as u16) << 8) | (pid_l as u16);
        //芯片id不是4023就报err
        if chip_id != GC4023_CHIP_ID {
            return Err(Gc4023Error::UnexpectedChipId(chip_id));
        }
        //写寄存器表
        let bytes = window.bytes();
        for &(reg, mut val) in GC4023_1920X1080_25FPS_REGS {
            if (0x0094..=0x009b).contains(&reg) {
                val = bytes[usize::from(reg - 0x0094)];
            }
            if reg == GC4023_REG_DELAY {
                periph.systimer_delay_ms(val as u32);
            } else {
                sccb.write_reg16(GC4023_SCCB_ADDR, reg, val)?;
            }
        }
        // Verify the actual dimensions before enabling CSI or DMA.
        //写到窗口寄存器 0x0094..=0x009B，用当前 Window 算出宽、高、起始行、起始列覆盖原值
        for (reg, expected) in (0x0094..=0x0097).zip(bytes) {
            let actual = sccb.read_reg16(GC4023_SCCB_ADDR, reg)?;
            if actual != expected {
                return Err(Gc4023Error::WindowReadback {
                    reg,
                    expected,
                    actual,
                });
            }
        }
        Ok(())
    }

    /// Starts (`enable = true`) or stops (`enable = false`) MIPI CSI sensor output.
    pub fn set_stream(sccb: &LpI2cMaster<'_>, enable: bool) -> Result<(), Gc4023Error> {
        let val = if enable { 0x09 } else { 0x08 };
        sccb.write_reg16(GC4023_SCCB_ADDR, GC4023_REG_STREAM_CTRL, val)?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn windows_match_table_and_preserve_bayer_phase() {
        let mut old = [0; 8];
        for &(reg, val) in GC4023_1920X1080_25FPS_REGS {
            if (0x0094..=0x009b).contains(&reg) {
                old[usize::from(reg - 0x0094)] = val;
            }
        }
        assert_eq!(Window::FULL.bytes(), old);
        assert_eq!(Window::PORTRAIT.bytes(), [1, 224, 3, 128, 1, 20, 4, 20]);
        assert_eq!(Window::PREVIEW.bytes(), [2, 128, 1, 104, 2, 32, 3, 196]);
    }
}

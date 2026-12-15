// Adapted from SlieNce810/tgoskits at 5574bb2ff (Apache-2.0),
// drivers/soc/esp32p4/src/gpio.rs.
//! ESP32-P4 HP GPIO and IO_MUX basic pin control (`GPIO0..GPIO54`).

use super::{Peripherals, regs};

/// Maximum valid HP GPIO pin index on ESP32-P4 (`0..55`).
pub const MAX_HP_GPIO: u8 = 54;

impl Peripherals {
    /// Configures an HP GPIO pin (`0..=54`) as a push-pull software output driven to `high`.
    pub fn gpio_configure_output(&self, pin: u8, high: bool) {
        self.gpio_configure_matrix_output(pin, regs::GPIO_SIG_GPIO_OUT_IDX, high);
    }

    /// Configures an HP GPIO pin (`0..=54`) as an output driven by peripheral `signal_idx`.
    pub fn gpio_configure_signal_output(&self, pin: u8, signal_idx: u32, high: bool) {
        self.gpio_configure_matrix_output(pin, signal_idx | regs::GPIO_FUNC_OUT_OEN_SEL, high);
    }

    fn gpio_configure_matrix_output(&self, pin: u8, signal_idx: u32, high: bool) {
        assert!(pin <= MAX_HP_GPIO, "invalid ESP32-P4 HP GPIO pin {pin}");

        // Release internal USB PHY pad ownership on GPIO24/25 (USJ) and GPIO26/27 (OTG).
        if pin == 24 || pin == 25 {
            let usj = self.window(regs::USB_SERIAL_JTAG_BASE, regs::USB_SERIAL_JTAG_SIZE);
            let conf0 = usj.read::<u32>(regs::USB_SERIAL_JTAG_CONF0_OFFSET);
            usj.write::<u32>(
                regs::USB_SERIAL_JTAG_CONF0_OFFSET,
                conf0 & !regs::USB_SERIAL_JTAG_USB_PAD_ENABLE,
            );
        } else if pin == 26 || pin == 27 {
            let wrap = self.window(regs::USB_WRAP_BASE, regs::USB_WRAP_SIZE);
            let conf = wrap.read::<u32>(regs::USB_WRAP_OTG_CONF_OFFSET);
            wrap.write::<u32>(
                regs::USB_WRAP_OTG_CONF_OFFSET,
                conf & !regs::USB_WRAP_USB_PAD_ENABLE,
            );
        }

        // Clear any LP_IOMUX ownership on shared pads GPIO0..GPIO15 before digital use.
        if pin < 16 {
            let lp_iomux = self.window(regs::LP_IOMUX_BASE, regs::LP_IOMUX_SIZE);
            let lp_pad_offset = regs::LP_IOMUX_PAD0_OFFSET + (pin as usize) * 4;
            let lp_pad = lp_iomux.read::<u32>(lp_pad_offset);
            lp_iomux.write::<u32>(lp_pad_offset, lp_pad & !regs::LP_IOMUX_PAD_MUX_SEL);
        }

        // Set initial output level before enabling the output driver to avoid glitches.
        self.gpio_set_level(pin, high);

        // Route the selected output signal through the GPIO Matrix to this pin.
        let gpio = self.window(regs::GPIO_BASE, regs::GPIO_SIZE);
        let func_offset = regs::GPIO_FUNC0_OUT_SEL_CFG_OFFSET + (pin as usize) * 4;
        gpio.write::<u32>(func_offset, signal_idx);

        // Select GPIO function (`MCU_SEL = 1`) and default drive strength in IO_MUX.
        let iomux = self.window(regs::IO_MUX_BASE, regs::IO_MUX_SIZE);
        let pad_offset = regs::IO_MUX_GPIO0_OFFSET + (pin as usize) * 4;
        let pad = (iomux.read::<u32>(pad_offset)
            & !(regs::IO_MUX_MCU_SEL_MASK | regs::IO_MUX_FUN_IE | regs::IO_MUX_FUN_DRV_MASK))
            | (regs::IO_MUX_FUNC_GPIO << regs::IO_MUX_MCU_SEL_SHIFT)
            | (2u32 << regs::IO_MUX_FUN_DRV_SHIFT);
        iomux.write::<u32>(pad_offset, pad);

        // Enable output driver.
        if pin < 32 {
            gpio.write::<u32>(regs::GPIO_ENABLE_W1TS_OFFSET, 1u32 << pin);
        } else {
            gpio.write::<u32>(regs::GPIO_ENABLE1_W1TS_OFFSET, 1u32 << (pin - 32));
        }
    }

    /// Drives an HP GPIO output pin (`0..=54`) high or low.
    pub fn gpio_set_level(&self, pin: u8, high: bool) {
        assert!(pin <= MAX_HP_GPIO, "invalid ESP32-P4 HP GPIO pin {pin}");
        let gpio = self.window(regs::GPIO_BASE, regs::GPIO_SIZE);
        if pin < 32 {
            let offset = if high {
                regs::GPIO_OUT_W1TS_OFFSET
            } else {
                regs::GPIO_OUT_W1TC_OFFSET
            };
            gpio.write::<u32>(offset, 1u32 << pin);
        } else {
            let offset = if high {
                regs::GPIO_OUT1_W1TS_OFFSET
            } else {
                regs::GPIO_OUT1_W1TC_OFFSET
            };
            gpio.write::<u32>(offset, 1u32 << (pin - 32));
        }
    }
}

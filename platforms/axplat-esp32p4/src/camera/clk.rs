// Adapted from SlieNce810/tgoskits at 5574bb2ff (Apache-2.0),
// drivers/soc/esp32p4/src/clk.rs.
use super::{Peripherals, SensorClock, regs};
impl Peripherals {
    /// Drive the sensor from SPLL without changing CPU, PSRAM or LCD clocks.
    pub fn configure_camera_xclk(&self, gpio_pin: u8, clock: Option<SensorClock>) {
        let clkrst = self.window(regs::HP_SYS_CLKRST_BASE, regs::HP_SYS_CLKRST_SIZE);
        let ctrl1 = clkrst.read::<u32>(regs::HP_SYS_CLKRST_DBG_CLK_CTRL1_OFFSET);
        if let Some(clock) = clock {
            let divider = 480 / clock.mhz();
            let ctrl0 = clkrst.read::<u32>(regs::HP_SYS_CLKRST_DBG_CLK_CTRL0_OFFSET);
            let next_ctrl0 = (ctrl0
                & !(regs::HP_SYS_CLKRST_DBG_CH0_SEL_MASK
                    | regs::HP_SYS_CLKRST_DBG_CH0_DIV_NUM_MASK))
                | (1u32 << regs::HP_SYS_CLKRST_DBG_CH0_SEL_SHIFT)
                | ((divider - 1) << regs::HP_SYS_CLKRST_DBG_CH0_DIV_NUM_SHIFT);
            clkrst.write::<u32>(regs::HP_SYS_CLKRST_DBG_CLK_CTRL0_OFFSET, next_ctrl0);
            clkrst.write::<u32>(
                regs::HP_SYS_CLKRST_DBG_CLK_CTRL1_OFFSET,
                ctrl1 | regs::HP_SYS_CLKRST_DBG_CH0_EN,
            );
            self.gpio_configure_signal_output(gpio_pin, regs::GPIO_SIG_DBG_CH0_CLK_OUT_IDX, false);
        } else {
            clkrst.write::<u32>(
                regs::HP_SYS_CLKRST_DBG_CLK_CTRL1_OFFSET,
                ctrl1 & !regs::HP_SYS_CLKRST_DBG_CH0_EN,
            );
            self.gpio_configure_output(gpio_pin, false);
        }
    }
}

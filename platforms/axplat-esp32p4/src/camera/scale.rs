//! Rotate GC4023 frames onto the portrait LCD.

use super::{CaptureMode, PANEL};

const WIDTH: usize = PANEL.width as usize;
const HEIGHT: usize = PANEL.height as usize;

// Fill complete rows in address order, matching the LCD DMA stride.
pub(super) fn color_bars(fb: &mut [u16]) {
    const COLORS: [u16; 6] = [0xffff, 0xf800, 0x07e0, 0x001f, 0xffe0, 0xf81f];
    assert_eq!(fb.len(), WIDTH * HEIGHT);
    let (first, rest) = fb.split_at_mut(WIDTH);
    for (x, pixel) in first.iter_mut().enumerate() {
        *pixel = COLORS[x * COLORS.len() / WIDTH];
    }
    for row in rest.chunks_exact_mut(WIDTH) {
        row.copy_from_slice(first);
    }
}

fn source<const W: usize, const H: usize>(x: usize, y: usize) -> usize {
    (x * H / WIDTH) * W + (HEIGHT - 1 - y) * W / HEIGHT
}

/// Hash a grid in each horizontal third. Use byte strides so the same
/// sampling works for RGB565, RAW8 and packed RAW10.
pub(super) fn band_hashes(bytes: &[u8], rows: usize) -> [u32; 3] {
    let stride = bytes.len() / rows;
    core::array::from_fn(|band| {
        let mut hash = 0x811c9dc5u32;
        for row in 0..6 {
            let y = (band * 12 + 2 * row + 1) * rows / 36;
            for col in 0..16 {
                let x = (2 * col + 1) * (stride / 2) / 32 * 2;
                let i = y * stride + x;
                let value = u16::from_le_bytes([bytes[i], bytes[i + 1]]);
                hash = (hash ^ u32::from(value)).wrapping_mul(0x01000193);
            }
        }
        hash
    })
}

// One RGGB cell supplies one RGB565 color. Both green samples contribute.
fn bayer565(top: u16, bottom: u16) -> u16 {
    let red = top & 0xff;
    let green = ((top >> 8) + (bottom & 0xff)) / 2;
    let blue = bottom >> 8;
    ((red >> 3) << 11) | ((green >> 2) << 5) | (blue >> 3)
}

/// # Safety
/// The aligned input must cover mode.frame_bytes() and be owned by the CPU.
/// The separate output must hold the entire panel and have one writer.
pub(super) unsafe fn draw(mode: CaptureMode, input: *const u16, output: *mut u16) {
    // SAFETY: Each specialization matches the sensor window and ISP byte
    // count of its mode. Both Bayer dimensions and buffer addresses are even.
    unsafe {
        match mode {
            CaptureMode::Full => render::<1920, 1080, false>(input, output),
            CaptureMode::Preview => render::<640, 360, false>(input, output),
            CaptureMode::Bayer => render::<640, 360, true>(input, output),
            // Packed RAW10 has no RGB565 view yet. The raw mode only proves
            // that the bridge and DMA deliver a frame.
            CaptureMode::Raw => {}
            CaptureMode::Portrait => unreachable!("portrait uses the display DMA"),
        }
    }
}

unsafe fn render<const W: usize, const H: usize, const BAYER: bool>(
    input: *const u16,
    output: *mut u16,
) {
    for row in (0..HEIGHT).step_by(16) {
        for x in 0..WIDTH {
            for y in row..(row + 16).min(HEIGHT) {
                let i = source::<W, H>(x, y);
                // SAFETY: i < W*H. For RAW8 each aligned u16 is a pair of
                // columns, and clearing the row parity keeps y+1 in range.
                unsafe {
                    let pixel = if BAYER {
                        let pair = (((i / W) & !1) * W + i % W) / 2;
                        bayer565(
                            input.add(pair).read_volatile(),
                            input.add(pair + W / 2).read_volatile(),
                        )
                    } else {
                        input.add(i).read_volatile()
                    };
                    output.add(y * WIDTH + x).write_volatile(pixel);
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn band_hashes_isolate_changes_in_last_third() {
        let mut bytes = [0u8; 36 * 64];
        let first = band_hashes(&bytes, 36);
        bytes[24 * 64..].fill(0x81);
        let second = band_hashes(&bytes, 36);
        assert_eq!(first[..2], second[..2]);
        assert_ne!(first[2], second[2]);
    }

    #[test]
    fn panel_rows_match_rgb565_stride() {
        let mut surface = [0u16; WIDTH * HEIGHT];
        color_bars(&mut surface);
        for row in surface.chunks_exact(WIDTH) {
            assert_eq!(row[0], 0xffff);
            assert_eq!(row[WIDTH / 6].to_le_bytes(), [0, 0xf8]);
            assert_eq!(row[WIDTH - 1], 0xf81f);
        }
    }

    #[test]
    fn rotation_and_bounds() {
        assert_eq!(source::<1920, 1080>(0, HEIGHT - 1), 0);
        assert_eq!(source::<1920, 1080>(0, 0), 1917);
        for x in 0..WIDTH {
            for y in 0..HEIGHT {
                assert!(source::<1920, 1080>(x, y) < 1920 * 1080);
                let i = source::<640, 360>(x, y);
                assert!(i < 640 * 360);
                let pair = (((i / 640) & !1) * 640 + i % 640) / 2;
                assert!(pair + 320 < 640 * 360 / 2);
            }
        }
    }

    #[test]
    fn rggb_colors() {
        assert_eq!(bayer565(0xff, 0), 0xf800);
        assert_eq!(bayer565(0xff00, 0xff), 0x07e0);
        assert_eq!(bayer565(0, 0xff00), 0x001f);
        assert_eq!(bayer565(0xffff, 0xffff), 0xffff);
    }
}

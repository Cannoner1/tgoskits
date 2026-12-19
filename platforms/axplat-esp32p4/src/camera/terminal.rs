// Panel orientation adapted from SlieNce810/tgoskits, 5574bb2ff,
// os/arceos/api/arceos_api/src/imp/fbterm.rs (Apache-2.0).
//! UART mirror for the ST7102. Only the foreground shell touches the LCD.

use core::cell::UnsafeCell;

mod font;
use super::{DISPLAY, Error, FRAME, HW, PANEL, Preview, regs, sync};
use crate::sync::IrqSpinLock;

const WIDTH: usize = PANEL.width as usize;
const HEIGHT: usize = PANEL.height as usize;
const CELL: usize = 11;
const MARGIN: usize = 9;
const COLS: usize = 42;
const ROWS: usize = 36;
const LINES: usize = 192;
const PITCH: usize = 22;
const TOP: usize = 40;
const _: () = {
    assert!(COLS * CELL + 2 * MARGIN == WIDTH);
    assert!(TOP + (ROWS + 1) * PITCH == HEIGHT);
    assert!((WIDTH * PITCH * 2).is_multiple_of(crate::cache::PSRAM_CACHE_ALIGNMENT));
};

type Row = [u8; COLS];

struct History {
    cells: [Row; LINES],
    drawn: [Row; ROWS],
    line: usize,
    col: usize,
    used: usize,
    wraps: usize,
    back: usize,
    dirty: usize,
    escape: u8,
    paused: bool,
}

impl History {
    const fn new() -> Self {
        Self {
            cells: [[0; COLS]; LINES],
            drawn: [[0; COLS]; ROWS],
            line: 0,
            col: 0,
            used: 0,
            wraps: 0,
            back: 0,
            dirty: 0,
            escape: 0,
            paused: false,
        }
    }

    fn first(&self) -> usize {
        (self.line + LINES + 1 - self.used.min(ROWS) - self.back) % LINES
    }

    fn newline(&mut self) {
        self.line = (self.line + 1) % LINES;
        self.cells[self.line].fill(0);
        self.used = (self.used + 1).min(LINES);
        self.col = 0;
        if self.used >= ROWS {
            self.dirty = 0;
        }
    }

    fn put(&mut self, byte: u8) {
        // Delay wrapping so an exact-width line followed by CRLF occupies one row.
        if self.col == COLS {
            self.newline();
            self.wraps = (self.wraps + 1).min(LINES - 1);
        }
        self.cells[self.line][self.col] = byte;
        self.col += 1;
    }

    fn push(&mut self, bytes: &[u8]) {
        if self.paused || bytes.is_empty() {
            return;
        }
        self.live();
        self.used = self.used.max(1);
        self.dirty = self.dirty.min(self.used.min(ROWS) - 1);
        for &byte in bytes {
            // Strip ANSI sequences even when split across UART writes.
            if self.escape != 0 {
                self.escape = match (self.escape, byte) {
                    (1, b'[') => 2,
                    (2, 0x40..=0x7e) => 0,
                    (2, _) => 2,
                    _ => 0,
                };
                continue;
            }
            match byte {
                0x1b => self.escape = 1,
                b'\r' => self.col = 0,
                b'\n' => {
                    self.newline();
                    self.wraps = 0;
                }
                8 | 127 if self.col == 0 && self.wraps != 0 => {
                    // Shell sends BS, space, BS. Cross a soft wrap only.
                    self.line = (self.line + LINES - 1) % LINES;
                    self.col = COLS - 1;
                    self.wraps -= 1;
                    self.used -= 1;
                    self.dirty = 0;
                }
                8 | 127 => self.col = self.col.saturating_sub(1),
                b'\t' => {
                    for _ in 0..4 - self.col % 4 {
                        self.put(b' ');
                    }
                }
                b' '..=b'~' => self.put(byte),
                // One replacement per UTF-8 lead byte, never index past the font.
                0xc0..=0xff => self.put(b'?'),
                _ => {}
            }
        }
    }

    fn live(&mut self) {
        if self.back != 0 {
            self.back = 0;
            self.dirty = 0;
        }
    }

    fn page(&mut self, older: bool) {
        self.back = if older {
            (self.back + ROWS - 1).min(self.used.saturating_sub(ROWS))
        } else {
            self.back.saturating_sub(ROWS - 1)
        };
        self.dirty = 0;
    }
}

// The boot path has no allocator. Keep only character cells in internal RAM,
// never a second RGB565 framebuffer. Do not call the console under this lock.
struct Log {
    lock: IrqSpinLock,
    history: UnsafeCell<History>,
}

// SAFETY: with() is the only access to history. The lock serializes both
// harts and masks local interrupts, including before CPU-local setup.
unsafe impl Sync for Log {}

impl Log {
    fn with<R>(&self, f: impl FnOnce(&mut History) -> R) -> R {
        self.lock.with(|| {
            // SAFETY: no borrow escapes this critical section.
            f(unsafe { &mut *self.history.get() })
        })
    }
}

static LOG: Log = Log {
    lock: IrqSpinLock::new(),
    history: UnsafeCell::new(History::new()),
};

pub(crate) fn record(bytes: &[u8]) {
    for chunk in bytes.chunks(16) {
        LOG.with(|h| h.push(chunk));
    }
}

const BG: u16 = 0x0000;
const FG: u16 = 0xffff;
const BAR: u16 = 0x1948;
const GREEN: u16 = 0x4ff6;
// Input is normalized to ASCII, leaving the top bit for the cursor.
const CARET: u8 = 0x80;

fn draw_line(fb: &mut [u16], top: usize, first: usize, bytes: &[u8], fg: u16, bg: u16) {
    // The ST7102 is mounted upside down. Write each physical pixel once,
    // including the background, without clearing the rest of the scanline.
    for y in 0..PITCH {
        let offset = (HEIGHT - 1 - top - y) * WIDTH;
        for (i, &cell) in bytes.iter().enumerate() {
            let left = WIDTH - MARGIN - (first + i + 1) * CELL;
            let glyph = (cell & !CARET).saturating_sub(b' ') as usize;
            let bits = if y < 20 { font::GLYPHS[glyph][y] } else { 0 };
            let pixels = &mut fb[offset + left..offset + left + CELL];
            if cell & CARET != 0 && y >= 20 {
                pixels.fill(GREEN);
            } else {
                for (col, pixel) in pixels.iter_mut().rev().enumerate() {
                    *pixel = if bits & (1 << col) != 0 { fg } else { bg };
                }
            }
        }
    }
}

// Return physical byte ranges, with complete PSRAM cache lines at both ends.
fn publish(
    top: usize,
    first: usize,
    end: usize,
    sync_range: &mut impl FnMut(usize, usize) -> Result<(), Error>,
) -> Result<(), Error> {
    let line = crate::cache::PSRAM_CACHE_ALIGNMENT;
    let start = (HEIGHT - top - PITCH) * WIDTH * 2;
    let stride = WIDTH * 2;
    if (end - first) * CELL >= WIDTH / 2 {
        return sync_range(start, stride * PITCH);
    }
    for y in 0..PITCH {
        let row = start + y * stride;
        let left = (row + (WIDTH - MARGIN - end * CELL) * 2) & !(line - 1);
        let right = (row + (WIDTH - MARGIN - first * CELL) * 2).next_multiple_of(line);
        sync_range(left, right - left)?;
    }
    Ok(())
}

fn paint(
    fb: &mut [u16],
    initial: bool,
    mut sync_range: impl FnMut(usize, usize) -> Result<(), Error>,
) -> Result<(), Error> {
    let (dirty, first, used, cursor, back) = LOG.with(|h| {
        let dirty = if initial { 0 } else { h.dirty };
        h.dirty = ROWS;
        (dirty, h.first(), h.used.min(ROWS), h.col, h.back)
    });
    if dirty == ROWS {
        return Ok(());
    }
    if initial {
        fb.fill(BG);
        fb[(HEIGHT - 34) * WIDTH..].fill(BAR);
        draw_line(
            fb,
            6,
            0,
            b"ArceOS   /   ESP32-P4                UART0",
            FG,
            BAR,
        );
        fb[..PITCH * WIDTH].fill(BAR);
    }
    if dirty == 0 {
        let hint: &[u8] = if back == 0 {
            b"Ctrl-P older   Ctrl-N newer          LIVE"
        } else {
            b"Ctrl-P older   Ctrl-N newer   Ctrl-L live"
        };
        draw_line(fb, HEIGHT - PITCH, 0, hint, GREEN, BAR);
        if !initial {
            sync_range(0, PITCH * WIDTH * 2)?;
        }
    }
    for row in dirty..ROWS {
        if row >= used && dirty != 0 {
            break;
        }
        // Snapshot one row only. Never touch PSRAM or wait for DMA with
        // interrupts masked. Another console write schedules a new refresh.
        let (bytes, old) = LOG.with(|h| {
            let mut line = if row < used {
                h.cells[(first + row) % LINES]
            } else {
                [0; COLS]
            };
            if back == 0 && row + 1 == used && cursor < COLS {
                line[cursor] |= CARET;
            }
            let old = core::mem::replace(&mut h.drawn[row], line);
            (line, old)
        });
        let mut left = 0;
        let mut right = COLS;
        if !initial {
            while left < right && old[left] == bytes[left] {
                left += 1;
            }
            while left < right && old[right - 1] == bytes[right - 1] {
                right -= 1;
            }
            if left == right {
                continue;
            }
        }
        draw_line(fb, TOP + row * PITCH, left, &bytes[left..right], FG, BG);
        if !initial {
            publish(TOP + row * PITCH, left, right, &mut sync_range)?;
        }
    }
    if initial {
        sync_range(0, DISPLAY)?;
    }
    Ok(())
}

/// Exclusive screen lease held by the shell between camera commands.
pub struct Terminal {
    panel: Preview,
}

impl Terminal {
    /// Reacquire the panel without erasing the boot and command history.
    pub fn attach() -> Result<Self, Error> {
        LOG.with(|h| h.paused = true);
        let panel = Preview::prepare_panel();
        LOG.with(|h| h.paused = false);
        Ok(Self { panel: panel? })
    }

    /// Release CH1 and the PSRAM surface before initializing camera hardware.
    /// Camera telemetry still reaches UART0 while the screen is in video mode.
    pub fn suspend(terminal: &mut Option<Self>, video: bool) {
        LOG.with(|h| h.paused = video);
        *terminal = None;
    }

    /// Take the sticky underrun bit without consuming VSYNC.
    pub fn take_underrun(&self) -> bool {
        if !self.panel.scanout {
            return false;
        }
        let bridge = HW.window(regs::DSI_BRG_BASE, regs::DSI_BRG_SIZE);
        if bridge.read::<u32>(regs::DSI_BRG_INT_RAW_OFFSET) & 1 == 0 {
            return false;
        }
        bridge.write::<u32>(regs::DSI_BRG_INT_CLR_OFFSET, 1);
        true
    }

    /// Snapshot for the serial LCD diagnostic command.
    pub fn status(&self) -> super::PanelStatus {
        self.panel.panel_status()
    }

    /// Local scrollback keys. They do not edit the shell's command buffer.
    pub fn history_key(&mut self, byte: u8) -> bool {
        match byte {
            16 | 14 => LOG.with(|h| h.page(byte == 16)),
            12 => LOG.with(History::live),
            _ => return false,
        }
        true
    }

    /// Render in task context only, immediately before waiting on UART RX.
    pub fn flush(&mut self) -> Result<(), Error> {
        let base = self.panel.base + FRAME * 2;
        let initial = !self.panel.scanout;
        // SAFETY: The panel lease excludes every camera writer. CH1 reads
        // the surface, the current shell task is its sole CPU writer.
        let fb = unsafe {
            core::slice::from_raw_parts_mut(
                core::ptr::with_exposed_provenance_mut::<u16>(base),
                DISPLAY / 2,
            )
        };
        paint(fb, initial, |offset, size| sync(base + offset, size, true))?;
        if initial {
            HW.start_dsi_scanout(&PANEL);
            self.panel.scanout = true;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn console_editing_and_wrap() {
        let mut h = History::new();
        h.push(b"\x1b[3");
        h.push(b"2mboot\x1b[0m\r\narceos:/$ ecX\x08 \x08ho");
        assert_eq!(&h.cells[0][..4], b"boot");
        assert_eq!(&h.cells[1][..14], b"arceos:/$ echo");
        h.push(b"\r\n");
        h.push(&[b'x'; COLS]);
        h.push(b"\r\n");
        assert_eq!(h.used, 4);
        h.push(&[b'a'; COLS + 1]);
        h.push(b"\x08 \x08\x08 \x08Z");
        assert_eq!(h.cells[3][COLS - 1], b'Z');
        assert_eq!(h.used, 4);
    }

    #[test]
    fn scrollback_survives_video_and_ring_rollover() {
        let mut h = History::new();
        for n in 0..LINES + 10 {
            h.push(&[b'A' + (n % 26) as u8, b'\n']);
        }
        assert_eq!(h.used, LINES);
        for _ in 0..10 {
            h.page(true);
        }
        assert_eq!(h.cells[h.first()][0], b'L');
        h.page(false);
        assert_eq!(h.back, LINES - ROWS - (ROWS - 1));
        h.push(b"camera\r\n");
        assert_eq!(h.back, 0);
        let line = h.line;
        h.paused = true;
        for _ in 0..LINES {
            h.push(b"fps=24\r\n");
        }
        h.paused = false;
        h.push(b"arceos:/$ ");
        assert_eq!(line, h.line);
        assert_eq!(&h.cells[(line + LINES - 1) % LINES][..6], b"camera");
        assert_eq!(&h.cells[line][..10], b"arceos:/$ ");
    }
}

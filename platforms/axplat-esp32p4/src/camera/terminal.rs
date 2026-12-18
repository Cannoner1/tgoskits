// Font and panel orientation adapted from SlieNce810/tgoskits, 5574bb2ff,
// os/arceos/api/arceos_api/src/imp/fbterm.rs (Apache-2.0).
//! UART mirror for the ST7102. Only the foreground shell touches the LCD.

use core::cell::UnsafeCell;

use super::{DISPLAY, Error, FRAME, HW, PANEL, Preview, sync};
use crate::sync::IrqSpinLock;

const WIDTH: usize = PANEL.width as usize;
const HEIGHT: usize = PANEL.height as usize;
const COLS: usize = 58;
const ROWS: usize = 50;
const LINES: usize = 192;
const PITCH: usize = 16;
const TOP: usize = 38;
const _: () = {
    assert!(COLS * 8 + 16 == WIDTH);
    assert!(TOP + ROWS * PITCH + 16 == HEIGHT);
    assert!((WIDTH * PITCH * 2).is_multiple_of(crate::cache::PSRAM_CACHE_ALIGNMENT));
};

type Row = [u8; COLS];

struct History {
    cells: [Row; LINES],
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

const BG: u16 = 0x08e5;
const FG: u16 = 0xe73e;
const BAR: u16 = 0x1948;
const GREEN: u16 = 0x4ef0;

fn draw_line(fb: &mut [u16], top: usize, bytes: &[u8], cursor: Option<usize>, fg: u16, bg: u16) {
    // Slien's ST7102 mounting is upside down. Reverse both axes only for text.
    for y in 0..PITCH {
        let offset = (HEIGHT - 1 - top - y) * WIDTH;
        let row = &mut fb[offset..offset + WIDTH];
        row.fill(bg);
        for (x, &byte) in bytes.iter().take(COLS).enumerate() {
            let left = WIDTH - 8 - (x + 1) * 8;
            if cursor == Some(x) && y >= 14 {
                row[left..left + 8].fill(GREEN);
            } else if (b'!'..=b'~').contains(&byte) {
                let bits = FONT_8X8[(byte - b' ') as usize][y / 2];
                for col in 0..8 {
                    if bits & (1 << col) != 0 {
                        row[left + 7 - col] = fg;
                    }
                }
            }
        }
    }
}

fn paint(fb: &mut [u16], initial: bool) -> Option<(usize, usize)> {
    let (dirty, first, used, cursor, back) = LOG.with(|h| {
        let dirty = if initial { 0 } else { h.dirty };
        h.dirty = ROWS;
        (dirty, h.first(), h.used.min(ROWS), h.col, h.back)
    });
    if dirty == ROWS {
        return None;
    }
    if initial {
        fb.fill(BG);
        fb[(HEIGHT - 32) * WIDTH..].fill(BAR);
        draw_line(
            fb,
            8,
            b"ArceOS   /   ESP32-P4                         UART0",
            None,
            FG,
            BAR,
        );
    }
    if dirty == 0 {
        let hint: &[u8] = if back == 0 {
            b"Ctrl-P  older     Ctrl-N  newer                 LIVE"
        } else {
            b"Ctrl-P  older     Ctrl-N  newer     Ctrl-L  return"
        };
        draw_line(fb, HEIGHT - PITCH, hint, None, GREEN, BAR);
    }
    if dirty == 0 && used < ROWS {
        fb[PITCH * WIDTH..(HEIGHT - TOP - used * PITCH) * WIDTH].fill(BG);
    }
    for row in dirty..used {
        // Copy at most one row with IRQs masked. All PSRAM writes are outside
        // the lock. Concurrent log writes mark another refresh as necessary.
        let bytes = LOG.with(|h| h.cells[(first + row) % LINES]);
        let caret = (back == 0 && row + 1 == used && cursor < COLS).then_some(cursor);
        draw_line(fb, TOP + row * PITCH, &bytes, caret, FG, BG);
    }
    if initial {
        Some((0, DISPLAY))
    } else {
        // Return the dirty physical extent, including the footer on page changes.
        let start = if dirty == 0 {
            0
        } else {
            HEIGHT - TOP - used * PITCH
        };
        let end = HEIGHT - TOP - dirty * PITCH;
        Some((start * WIDTH * 2, (end - start) * WIDTH * 2))
    }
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
        if let Some((offset, size)) = paint(fb, initial) {
            sync(base + offset, size, true)?;
            if initial {
                HW.start_dsi_scanout(&PANEL);
                self.panel.scanout = true;
            }
        }
        Ok(())
    }
}

#[rustfmt::skip]
const FONT_8X8: [[u8; 8]; 95] = [
    [0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00], // ' '
    [0x18,0x3C,0x3C,0x18,0x18,0x00,0x18,0x00], // '!'
    [0x36,0x36,0x24,0x00,0x00,0x00,0x00,0x00], // '"'
    [0x36,0x36,0x7F,0x36,0x7F,0x36,0x36,0x00], // '#'
    [0x0C,0x3E,0x03,0x1E,0x30,0x1F,0x0C,0x00], // '$'
    [0x00,0x63,0x33,0x18,0x0C,0x66,0x63,0x00], // '%'
    [0x1C,0x36,0x1C,0x6E,0x3B,0x33,0x6E,0x00], // '&'
    [0x06,0x06,0x04,0x00,0x00,0x00,0x00,0x00], // '\''
    [0x18,0x0C,0x06,0x06,0x06,0x0C,0x18,0x00], // '('
    [0x06,0x0C,0x18,0x18,0x18,0x0C,0x06,0x00], // ')'
    [0x00,0x66,0x3C,0xFF,0x3C,0x66,0x00,0x00], // '*'
    [0x00,0x0C,0x0C,0x3F,0x0C,0x0C,0x00,0x00], // '+'
    [0x00,0x00,0x00,0x00,0x00,0x0C,0x0C,0x06], // ','
    [0x00,0x00,0x00,0x3F,0x00,0x00,0x00,0x00], // '-'
    [0x00,0x00,0x00,0x00,0x00,0x0C,0x0C,0x00], // '.'
    [0x60,0x30,0x18,0x0C,0x06,0x03,0x01,0x00], // '/'
    [0x3E,0x63,0x73,0x7B,0x6F,0x67,0x3E,0x00], // '0'
    [0x0C,0x0E,0x0C,0x0C,0x0C,0x0C,0x3F,0x00], // '1'
    [0x1E,0x33,0x30,0x1C,0x06,0x33,0x3F,0x00], // '2'
    [0x1E,0x33,0x30,0x1C,0x30,0x33,0x1E,0x00], // '3'
    [0x38,0x3C,0x36,0x33,0x7F,0x30,0x78,0x00], // '4'
    [0x3F,0x03,0x1F,0x30,0x30,0x33,0x1E,0x00], // '5'
    [0x1C,0x06,0x03,0x1F,0x33,0x33,0x1E,0x00], // '6'
    [0x3F,0x33,0x30,0x18,0x0C,0x0C,0x0C,0x00], // '7'
    [0x1E,0x33,0x33,0x1E,0x33,0x33,0x1E,0x00], // '8'
    [0x1E,0x33,0x33,0x3E,0x30,0x18,0x0E,0x00], // '9'
    [0x00,0x0C,0x0C,0x00,0x00,0x0C,0x0C,0x00], // ':'
    [0x00,0x0C,0x0C,0x00,0x00,0x0C,0x0C,0x06], // ';'
    [0x18,0x0C,0x06,0x03,0x06,0x0C,0x18,0x00], // '<'
    [0x00,0x00,0x3F,0x00,0x00,0x3F,0x00,0x00], // '='
    [0x06,0x0C,0x18,0x30,0x18,0x0C,0x06,0x00], // '>'
    [0x1E,0x33,0x30,0x18,0x0C,0x00,0x0C,0x00], // '?'
    [0x3E,0x63,0x7B,0x7B,0x7B,0x03,0x1E,0x00], // '@'
    [0x0C,0x1E,0x33,0x33,0x3F,0x33,0x33,0x00], // 'A'
    [0x3F,0x66,0x66,0x3E,0x66,0x66,0x3F,0x00], // 'B'
    [0x3C,0x66,0x03,0x03,0x03,0x66,0x3C,0x00], // 'C'
    [0x1F,0x36,0x66,0x66,0x66,0x36,0x1F,0x00], // 'D'
    [0x7F,0x46,0x16,0x1E,0x16,0x46,0x7F,0x00], // 'E'
    [0x7F,0x46,0x16,0x1E,0x16,0x06,0x0F,0x00], // 'F'
    [0x3C,0x66,0x03,0x03,0x73,0x66,0x7C,0x00], // 'G'
    [0x33,0x33,0x33,0x3F,0x33,0x33,0x33,0x00], // 'H'
    [0x1E,0x0C,0x0C,0x0C,0x0C,0x0C,0x1E,0x00], // 'I'
    [0x78,0x30,0x30,0x30,0x33,0x33,0x1E,0x00], // 'J'
    [0x67,0x66,0x36,0x1E,0x36,0x66,0x67,0x00], // 'K'
    [0x0F,0x06,0x06,0x06,0x46,0x66,0x7F,0x00], // 'L'
    [0x63,0x77,0x7F,0x7F,0x6B,0x63,0x63,0x00], // 'M'
    [0x63,0x67,0x6F,0x7B,0x73,0x63,0x63,0x00], // 'N'
    [0x1C,0x36,0x63,0x63,0x63,0x36,0x1C,0x00], // 'O'
    [0x3F,0x66,0x66,0x3E,0x06,0x06,0x0F,0x00], // 'P'
    [0x1E,0x33,0x33,0x33,0x3B,0x1E,0x38,0x00], // 'Q'
    [0x3F,0x66,0x66,0x3E,0x36,0x66,0x67,0x00], // 'R'
    [0x1E,0x33,0x07,0x0E,0x38,0x33,0x1E,0x00], // 'S'
    [0x3F,0x2D,0x0C,0x0C,0x0C,0x0C,0x1E,0x00], // 'T'
    [0x33,0x33,0x33,0x33,0x33,0x33,0x3F,0x00], // 'U'
    [0x33,0x33,0x33,0x33,0x33,0x1E,0x0C,0x00], // 'V'
    [0x63,0x63,0x63,0x6B,0x7F,0x77,0x63,0x00], // 'W'
    [0x63,0x63,0x36,0x1C,0x1C,0x36,0x63,0x00], // 'X'
    [0x33,0x33,0x33,0x1E,0x0C,0x0C,0x1E,0x00], // 'Y'
    [0x7F,0x63,0x31,0x18,0x4C,0x66,0x7F,0x00], // 'Z'
    [0x1E,0x06,0x06,0x06,0x06,0x06,0x1E,0x00], // '['
    [0x03,0x06,0x0C,0x18,0x30,0x60,0x40,0x00], // '\\'
    [0x1E,0x18,0x18,0x18,0x18,0x18,0x1E,0x00], // ']'
    [0x08,0x1C,0x36,0x63,0x00,0x00,0x00,0x00], // '^'
    [0x00,0x00,0x00,0x00,0x00,0x00,0x00,0xFF], // '_'
    [0x0C,0x0C,0x18,0x00,0x00,0x00,0x00,0x00], // '`'
    [0x00,0x00,0x1E,0x30,0x3E,0x33,0x6E,0x00], // 'a'
    [0x07,0x06,0x06,0x3E,0x66,0x66,0x3B,0x00], // 'b'
    [0x00,0x00,0x1E,0x33,0x03,0x33,0x1E,0x00], // 'c'
    [0x38,0x30,0x30,0x3E,0x33,0x33,0x6E,0x00], // 'd'
    [0x00,0x00,0x1E,0x33,0x3F,0x03,0x1E,0x00], // 'e'
    [0x1C,0x36,0x06,0x0F,0x06,0x06,0x0F,0x00], // 'f'
    [0x00,0x00,0x6E,0x33,0x33,0x3E,0x30,0x1F], // 'g'
    [0x07,0x06,0x36,0x6E,0x66,0x66,0x67,0x00], // 'h'
    [0x0C,0x00,0x0E,0x0C,0x0C,0x0C,0x1E,0x00], // 'i'
    [0x30,0x00,0x30,0x30,0x30,0x33,0x33,0x1E], // 'j'
    [0x07,0x06,0x66,0x36,0x1E,0x36,0x67,0x00], // 'k'
    [0x0E,0x0C,0x0C,0x0C,0x0C,0x0C,0x1E,0x00], // 'l'
    [0x00,0x00,0x33,0x7F,0x7F,0x6B,0x63,0x00], // 'm'
    [0x00,0x00,0x1F,0x33,0x33,0x33,0x33,0x00], // 'n'
    [0x00,0x00,0x1E,0x33,0x33,0x33,0x1E,0x00], // 'o'
    [0x00,0x00,0x3B,0x66,0x66,0x3E,0x06,0x0F], // 'p'
    [0x00,0x00,0x6E,0x33,0x33,0x3E,0x30,0x78], // 'q'
    [0x00,0x00,0x3B,0x6E,0x66,0x06,0x0F,0x00], // 'r'
    [0x00,0x00,0x3E,0x03,0x1E,0x30,0x1F,0x00], // 's'
    [0x08,0x0C,0x3E,0x0C,0x0C,0x2C,0x18,0x00], // 't'
    [0x00,0x00,0x33,0x33,0x33,0x33,0x6E,0x00], // 'u'
    [0x00,0x00,0x33,0x33,0x33,0x1E,0x0C,0x00], // 'v'
    [0x00,0x00,0x63,0x6B,0x7F,0x7F,0x36,0x00], // 'w'
    [0x00,0x00,0x63,0x36,0x1C,0x36,0x63,0x00], // 'x'
    [0x00,0x00,0x33,0x33,0x33,0x3E,0x30,0x1F], // 'y'
    [0x00,0x00,0x3F,0x19,0x0C,0x26,0x3F,0x00], // 'z'
    [0x38,0x0C,0x0C,0x07,0x0C,0x0C,0x38,0x00], // '{'
    [0x18,0x18,0x18,0x00,0x18,0x18,0x18,0x00], // '|'
    [0x07,0x0C,0x0C,0x38,0x0C,0x0C,0x07,0x00], // '}'
    [0x6E,0x3B,0x00,0x00,0x00,0x00,0x00,0x00], // '~'
];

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

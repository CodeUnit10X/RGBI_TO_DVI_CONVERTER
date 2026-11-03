//! Debug Serial console on UART1: GP20 = TX, GP21 = RX, 115200 8N1.
//! Used on early versions, prototype and R1 PCB, removed from R2
//! Keys:
//!   s    probe syncs (polarity, rates) and report frame rate
//!   a    analyse: where is the content inside the 640x240 window?
//!   A    analyse and apply the suggested hdelay/vskip correction
//!   p    phase sweep: find the most stable sampling point within a pixel
//!   d    dump row 102 as run-length CGA color indices
//!   r    non-black pixel count per row
//!   c    automatic calibration (also runs when a signal appears)
//!   o    HDMI status: frame rate, lock, phase error, late reloads, underruns
//!   x    PIO state machine debug
//!   , .  hdelay -/+ 1 clock (1/11 pixel)
//!   < >  hdelay -/+ 11 clocks (1 pixel)
//!   [ ]  vskip -/+ 1 line
//!   n    next system profile (same as the menu's System item)
//! The menu's Load/Save items keep five slots (machine, H/V position, Low
//! latency) in flash; a power-up loads the slot used last.
//!   h    help
use core::sync::atomic::Ordering;
use embassy_rp::interrupt::typelevel::Binding;
use embassy_rp::uart::{BufferedInterruptHandler, BufferedUart, Config, Instance, RxPin, TxPin};
use embassy_rp::{pac, Peri};
use embassy_time::Timer;
use embedded_io_async::{Read, Write};
use static_cell::ConstStaticCell;
use crate::{calibrate, capture, hdmi, profile};
use crate::calibrate::{nibble_diffs, wait_frame};
use capture::{pixel, to_cga, Command, Params, CLKS_PER_DOT, CMD, FRAMES, LINES, WIDTH};
use core::fmt::Write as _;

macro_rules! say {
    ($c:expr, $($a:tt)*) => {{
        let mut s: heapless::String<512> = heapless::String::new();
        let _ = ::core::fmt::Write::write_fmt(&mut s, format_args!($($a)*));
        $c.send(&s).await;
    }};
}
pub(crate) use say;
use crate::actions::Actions;

pub struct Console {
    uart: BufferedUart,
}

impl Console {
    pub fn new<T: Instance>(
        uart: Peri<'static, T>,
        (tx, rx): (Peri<'static, impl TxPin<T>>, Peri<'static, impl RxPin<T>>),
        irq:  impl Binding<T::Interrupt, BufferedInterruptHandler<T>>) -> Self {
        let mut ucfg =  Config::default();
        ucfg.baudrate = 115_200;

        static UART_TX_BUF: ConstStaticCell<[u8; 1024]> = ConstStaticCell::new([0; 1024]);
        static UART_RX_BUF: ConstStaticCell<[u8; 64]>   = ConstStaticCell::new([0; 64]);

        Self {
            uart: BufferedUart::new(uart, tx, rx, irq,
                UART_TX_BUF.take(), UART_RX_BUF.take(), ucfg,
            )
        }
    }

    pub async fn banner(&mut self, a: &mut Actions) {
        say!(self, "\r\nTandy capture test, clk_sys = {} Hz\r\n", embassy_rp::clocks::clk_sys_freq());
        self.status(a).await;
        self.help().await;
    }

    /// Serial keys that only print or probe; other keys are ignored.
    pub async fn diagnostic(&mut self, k: u8, a: &mut Actions) {
        match k {
            b's' => self.status(a).await,
            b'a' => self.analyse(false, a).await,
            b'A' => self.analyse(true, a).await,
            b'p' => self.phase_sweep(a).await,
            b'd' => self.dump().await,
            b'r' => self.rows().await,
            b'x' => self.pio_debug().await,
            b'o' => self.hdmi_status().await,
            b'h' => self.help().await,
            _ => {}
        }
    }

    async fn hdmi_status(&mut self) {
        let stage = hdmi::STAGE.load(Ordering::Relaxed);
        let f0 = hdmi::OUT_FRAMES.load(Ordering::Relaxed);
        Timer::after_millis(1000).await;
        let f1 = hdmi::OUT_FRAMES.load(Ordering::Relaxed);
        let rd = |a: usize| unsafe { core::ptr::read_volatile(a as *const u32) };
        let ctrl10 = rd(0x5000_0000 + 10 * 0x40 + 0x10); // AL1_CTRL, read has no side effects
        let ctrl11 = rd(0x5000_0000 + 11 * 0x40 + 0x10);
        let fifo = rd(0x5060_0000); // HSTX FIFO status
        say!(
        self,
        "hdmi stage={} frames/s={} ch10_ctrl={:08x} ch11_ctrl={:08x} fifo_stat={:08x}\r\n",
        stage, f1.wrapping_sub(f0), ctrl10, ctrl11, fifo);

        let fb = pac::PLL_USB.fbdiv_int().read().fbdiv_int() as u32;
        let prim = pac::PLL_USB.prim().read();
        let (pd1, pd2) = (prim.postdiv1() as u32, prim.postdiv2() as u32);
        let refdiv = pac::PLL_USB.cs().read().refdiv() as u32;
        let hstx_div = pac::CLOCKS.clk_hstx_div().read().0;
        let pll_mhz = 12 * fb / refdiv.max(1) / (pd1 * pd2).max(1);
        say!(
            self,
            "pll_usb fbdiv={} refdiv={} postdiv={}x{} -> {} MHz  clk_hstx_div={:08x}\r\n",
            fb, refdiv, pd1, pd2, pll_mhz, hstx_div
        );
        let late = hdmi::LATE.swap(0, Ordering::Relaxed);
        say!(self, "late reloads since last check: {}\r\n", late);

        say!(
            self,
            "locked={} phase_err={} words adjust={} underruns={}\r\n",
            hdmi::LOCKED.load(Ordering::Relaxed),
            hdmi::PHASE_ERR.load(Ordering::Relaxed),
            hdmi::ADJUST.load(Ordering::Relaxed),
            hdmi::UNDERRUN.swap(0, Ordering::Relaxed),
        );
    }

    async fn rows(&mut self) {
        let Some((f, _)) = wait_frame(FRAMES.frame_count(), 500).await else {
            say!(self, "no frames captured\r\n");
            return;
        };
        let count = |y: usize| (0..WIDTH).filter(|&x| pixel(f, x, y) != 0).count();
        let mut y = 0;
        while y < LINES {
            let c = count(y);
            let mut e = y;
            while e + 1 < LINES && count(e + 1) == c {
                e += 1;
            }
            say!(self, "rows {}..{}: {} non-black px\r\n", y, e, c);
            y = e + 1;
        }
    }

    async fn pio_debug(&mut self) {
        for _ in 0..5 {
            let pc0 = pac::PIO0.sm(0).addr().read().addr();
            let in0 = pac::PIO0.sm(0).instr().read().0;
            let pc1 = pac::PIO0.sm(1).addr().read().addr();
            let in1 = pac::PIO0.sm(1).instr().read().0;
            let flevel = pac::PIO0.flevel().read().0;
            let irq = pac::PIO0.irq().read().0;
            let fdebug = pac::PIO0.fdebug().read().0;
            say!(
            self,
            "timing pc={} instr={:04x} | sample pc={} instr={:04x} | flevel={:08x} irq={:02x} fdebug={:08x} frames={}\r\n",
            pc0, in0, pc1, in1, flevel, irq, fdebug, FRAMES.frame_count()
        );
            Timer::after_millis(200).await;
        }
    }

    pub(crate) async fn send(&mut self, s: &str) {
        let _ = self.uart.write_all(s.as_bytes()).await;
    }

    async fn print_params(&mut self, p: Params) {
        say!(
            self,
            "hdelay={} ({} px + {}/11)  vskip={}\r\n",
            p.hdelay,
            p.hdelay / CLKS_PER_DOT,
            p.hdelay % CLKS_PER_DOT,
            p.vskip
        );
    }

    pub async fn restart_and_report(&mut self, a: &mut Actions) {
        if a.restart().await.is_none() {
            say!(self, "no frames captured\r\n");
        }
        self.print_params(a.params).await;
    }

    async fn help(&mut self) {
        say!(self, "s=status a=analyse A=analyse+apply p=phase sweep d=dump row r=rows\r\n");
        say!(self, "c=calibrate o=hdmi status x=pio debug n=next system\r\n");
        say!(self, ", .=hdelay -/+1clk  < >=hdelay -/+1px  [ ]=vskip -/+1  h=help\r\n");
    }

    async fn status(&mut self, a: &mut Actions) {
        CMD.signal(Command::Stop);
        Timer::after_millis(20).await;
        let p = capture::probe();
        let pr = profile::active();
        say!(self, "system: {} (clk_sys {} Hz)\r\n", pr.name, pr.sys_hz);
        say!(
            self,
            "HSYNC: {}, {:.2} Hz (expect {:.2})\r\n",
            if p.hsync_inverted { "negative" } else { "positive" },
            p.hsync_hz,
            pr.hsync_hz
        );
        say!(
            self,
            "VSYNC: {}, {:.3} Hz (expect {:.3})\r\n",
            if p.vsync_inverted { "negative" } else { "positive" },
            p.vsync_hz,
            pr.vsync_hz
        );
        if p.hsync_hz > 0.0 && p.vsync_hz > 0.0 {
            say!(self, "  {:.1} lines/frame (expect {}.0)\r\n", p.hsync_hz / p.vsync_hz, pr.lines);
        } else {
            say!(self, "  no sync detected - check cable / level shifter\r\n");
        }

        CMD.signal(Command::Start(a.params));
        Timer::after_millis(50).await;
        let f0 = FRAMES.frame_count();
        Timer::after_millis(1000).await;
        say!(self, "capture: {} frames/s  ", FRAMES.frame_count().wrapping_sub(f0));
        self.print_params(a.params).await;
    }

    async fn analyse(&mut self, apply: bool, a: &mut Actions) {
        let Some((f, _)) = wait_frame(FRAMES.frame_count(), 500).await else {
            say!(self, "no frames captured\r\n");
            return;
        };

        let bc = pixel(f, 0, 0);
        let (mut l, mut r, mut t, mut b) = (WIDTH as i32, -1i32, LINES as i32, -1i32);
        for y in 0..LINES {
            for x in 0..WIDTH {
                if pixel(f, x, y) != bc {
                    l = l.min(x as i32);
                    r = r.max(x as i32);
                    t = t.min(y as i32);
                    b = b.max(y as i32);
                }
            }
        }
        if r < 0 {
            say!(self, "frame is entirely colour {:X} (border or no picture)\r\n", to_cga(bc));
            return;
        }
        let (top, bot) = profile::active().active_rows();
        say!(
            self,
            "border {:X}, content x {}..{} y {}..{}  (ideal x 0..639, y {}..{})\r\n",
            to_cga(bc), l, r, t, b, top, bot
        );

        let (w, h) = (WIDTH as i32 - 1, LINES as i32 - 1);
        let dpx = if l == 0 && r == w {
            0
        } else if l == 0 {
            -(w - r) // window starts late
        } else if r == w {
            l // window starts early
        } else {
            (l - (w - r)) / 2 // centre
        };
        let dv = if t == 0 {
            b - bot
        } else if b == h {
            t - top
        } else {
            (t - (h - b)) / 2
        };
        say!(self, "suggest hdelay {:+} px, vskip {:+} lines\r\n", dpx, dv);
        say!(self, "(valid when the pattern fills all 640x200 with non-border colour at its edges)\r\n");

        if apply && (dpx != 0 || dv != 0) {
            let hd = a.params.hdelay as i32 + dpx * CLKS_PER_DOT as i32;
            let vs = a.params.vskip as i32 + dv;
            a.params.hdelay = hd.max(16) as u32;
            a.params.vskip = vs.max(1) as u32;
            self.restart_and_report(a).await;
        }
    }

    /// Sweep +/-5 clocks (one full pixel) around the current hdelay. Sampling
    /// near a pixel edge gives frame-to-frame differences; mid-pixel gives ~0.
    async fn phase_sweep(&mut self, a: &mut Actions) {
        let centre = a.params.hdelay;
        let mut diffs = [0u32; CLKS_PER_DOT as usize];

        say!(self, "phase  hdelay     diffs (3 frame pairs)\r\n");
        for i in 0..CLKS_PER_DOT as usize {
            a.params.hdelay = centre - 5 + i as u32;
            let Some(n0) = a.restart().await else {
                say!(self, "no frames captured\r\n");
                a.params.hdelay = centre;
                let _ = a.restart().await;
                return;
            };
            let Some((f, mut n)) = wait_frame(n0, 500).await else { break };
            a.snap.copy_from_slice(&f[..]);

            let mut total = 0u32;
            for _ in 0..3 {
                let Some((f, m)) = wait_frame(n, 500).await else { break };
                total += nibble_diffs(a.snap, f);
                a.snap.copy_from_slice(&f[..]);
                n = m;
            }
            diffs[i] = total;

            let mut bar: heapless::String<16> = heapless::String::new();
            let mut s = total;
            while s != 0 && s < 1_000_000 && bar.push('#').is_ok() {
                s /= 4;
            }
            say!(self, "{:+3}    {:6}  {:8}  {}\r\n", i as i32 - 5, a.params.hdelay, total, bar);
        }

        let mn = *diffs.iter().min().unwrap();
        let thr = mn + mn / 8 + 16;
        let (mut best_s, mut best_len, mut i) = (0usize, 0usize, 0usize);
        while i < diffs.len() {
            if diffs[i] > thr {
                i += 1;
                continue;
            }
            let s = i;
            while i < diffs.len() && diffs[i] <= thr {
                i += 1;
            }
            if i - s > best_len {
                best_len = i - s;
                best_s = s;
            }
        }

        a.params.hdelay = centre - 5 + (best_s + best_len / 2) as u32;
        say!(self, "stable window {} clocks wide; ", best_len);
        self.restart_and_report(a).await;
        if best_len < 4 {
            say!(self, "warning: narrow stable window - check signal integrity, or use a pattern with fine detail\r\n");
        }
    }

    pub async fn report_calibration(&mut self, r: &calibrate::Report, p: Params) {
        say!(self,
        "calibration: {}\r\n  hdelay {} -> {}  window {} clocks  transitions {}\r\n  dot alignment: {}\r\n",
        r.result, r.before, r.after, r.window, r.transitions, r.parity);
        self.print_params(p).await;
    }

    pub async fn read_byte(&mut self) -> Option<u8> {
        let mut b = [0u8; 1];
        match self.uart.read(&mut b).await {
            Ok(n) if n > 0 => Some(b[0]),
            _ => None,
        }
    }

    async fn dump(&mut self) {
        let Some((f, _)) = wait_frame(FRAMES.frame_count(), 500).await else {
            say!(self, "no frames captured\r\n");
            return;
        };
        const Y: usize = 102;
        let mut s: heapless::String<512> = heapless::String::new();
        let _ = write!(s, "row {} (colour*count):", Y);
        let (mut x, mut runs) = (0usize, 0);
        while x < WIDTH {
            let c = pixel(f, x, Y);
            let mut n = 1;
            while x + n < WIDTH && pixel(f, x + n, Y) == c {
                n += 1;
            }
            runs += 1;
            if runs > 48 {
                let _ = write!(s, " ...");
                break;
            }
            let _ = write!(s, " {:X}*{}", to_cga(c), n);
            x += n;
        }
        let _ = write!(s, "\r\n");
        self.send(&s).await;
    }
}

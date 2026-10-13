//! Vintage RGBI -> HDMI (Tandy 1000, CGA/PCjr, C128 80-column):
//! capture, HDMI output, on-screen menu and calibration console.
//!
//! Serial console on UART1: GP20 = TX, GP21 = RX, 115200 8N1.
//! Keys:
//!   s    probe syncs (polarity, rates) and report frame rate
//!   a    analyse: where is the content inside the 640x240 window?
//!   A    analyse and apply the suggested hdelay/vskip correction
//!   p    phase sweep: find the most stable sampling point within a pixel
//!   d    dump row 102 as run-length CGA colour indices
//!   r    non-black pixel count per row
//!   c    automatic calibration (also runs when a signal appears)
//!   o    HDMI status: frame rate, lock, phase error, late reloads, underruns
//!   x    PIO state machine debug
//!   , .  hdelay -/+ 1 clock (1/11 pixel)
//!   < >  hdelay -/+ 11 clocks (1 pixel)
//!   [ ]  vskip -/+ 1 line
//!   b    button diagnostics: edges per switch input over 2 s
//!   n    next system profile (same as the menu's System item)
//!   h    help

#![no_std]
#![no_main]

mod capture;
mod hdmi;
mod calibrate;
mod overlay;
mod menu;
mod profile;

use core::fmt::Write as _;
use core::sync::atomic::Ordering;
use capture::*;
use embassy_executor::Spawner;
use embassy_futures::select::{select, select3, Either, Either3};
use embassy_rp::bind_interrupts;
use embassy_rp::block::ImageDef;
use embassy_rp::clocks::{ClockConfig, PllConfig};
use embassy_rp::dma::{self, Channel as DmaChannel};
use embassy_rp::peripherals::{DMA_CH0, PIO0, UART1};
use embassy_rp::pio::{InterruptHandler as PioIrq, Pio};
use embassy_rp::gpio::{Input, Pull};
use embassy_rp::uart::{self, BufferedInterruptHandler, BufferedUart};
use embassy_rp::multicore::{spawn_core1, Stack};
use embassy_rp::watchdog::Watchdog;
use embassy_rp::pac;
use embedded_io_async::{Read, Write};
use embassy_time::{Duration, Instant, Timer};
use panic_halt as _;
use static_cell::ConstStaticCell;

#[link_section = ".start_block"]
#[used]
pub static IMAGE_DEF: ImageDef = ImageDef::secure_exe();

bind_interrupts!(struct Irqs {
    PIO0_IRQ_0 => PioIrq<PIO0>;
    UART1_IRQ => BufferedInterruptHandler<UART1>;
    DMA_IRQ_0 => dma::InterruptHandler<DMA_CH0>;
});

static UART_TX_BUF: ConstStaticCell<[u8; 1024]> = ConstStaticCell::new([0; 1024]);
static UART_RX_BUF: ConstStaticCell<[u8; 64]>   = ConstStaticCell::new([0; 64]);


static SNAP: ConstStaticCell<Frame> = ConstStaticCell::new([0; WORDS_PER_FRAME]);

static CORE1_STACK: ConstStaticCell<Stack<8192>> = ConstStaticCell::new(Stack::new());

/// clk_sys = 11 x the active profile's dot clock, from the 12 MHz crystal:
/// 157.5 MHz (Tandy/CGA/PCjr) or 176 MHz (C128). The profile is chosen
/// before this runs, from the value the last reboot left in watchdog scratch.
fn clock_config() -> ClockConfig {
    let pr = profile::active();
    let mut c = ClockConfig::crystal(12_000_000);
    if let Some(xosc) = c.xosc.as_mut() {
        xosc.sys_pll = Some(PllConfig {
            refdiv: 1,
            fbdiv: pr.fbdiv as _,
            post_div1: pr.post_div1 as _,
            post_div2: pr.post_div2 as _,
        });
        xosc.usb_pll = Some(PllConfig { refdiv: 1, fbdiv: 126, post_div1: 6, post_div2: 2 }); // 126 MHz for HSTX
    }
    c.usb_clk = None; // USB and ADC are unused; PLL_USB now drives HSTX
    c.adc_clk = None;
    c
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    // Which machine profile? Decides clk_sys, so it must come first.
    profile::set_active(profile::boot_profile());
    hdmi::apply_profile();
    let p = embassy_rp::init(embassy_rp::config::Config::new(clock_config()));

    let buttons = [
        Input::new(p.PIN_8, Pull::Up),  // up
        Input::new(p.PIN_9, Pull::Up), // right
        Input::new(p.PIN_10, Pull::Up), // left
        Input::new(p.PIN_27, Pull::Up), // down
        Input::new(p.PIN_26, Pull::Up), // press
    ];
    spawner.spawn(menu::buttons_task(buttons).unwrap());

    let Pio { mut common, irq_flags, sm0, sm1, .. } = Pio::new(p.PIO0, Irqs);
    let pins = [
        common.make_pio_pin(p.PIN_0), // R
        common.make_pio_pin(p.PIN_1), // G
        common.make_pio_pin(p.PIN_2), // B
        common.make_pio_pin(p.PIN_3), // I
        common.make_pio_pin(p.PIN_4), // HSYNC
        common.make_pio_pin(p.PIN_5), // VSYNC
    ];
    let cap_dma = DmaChannel::new(p.DMA_CH0, Irqs);
    let cap = Capture::new(common, irq_flags, sm0, sm1, cap_dma, pins);

    let mut ucfg = uart::Config::default();
    ucfg.baudrate = 115_200;

    // in main():
    let uart = BufferedUart::new(
        p.UART1, p.PIN_20, p.PIN_21, Irqs,
        UART_TX_BUF.take(), UART_RX_BUF.take(), ucfg,
    );

    let (dma10, dma11) = (p.DMA_CH10, p.DMA_CH11);
    spawn_core1(p.CORE1, CORE1_STACK.take(), move || {
        let _reserved = (dma10, dma11);
        hdmi::run()
    });

    spawner.spawn(capture_task(cap).unwrap());
    spawner.spawn(
        console_task(Console {
            uart,
            params: profile::active().params(),
            snap: SNAP.take(),
            watchdog: Watchdog::new(p.WATCHDOG),
        })
            .unwrap(),
    );
}

// ---------------------------------------------------------------------------
// Console
// ---------------------------------------------------------------------------

struct Console {
    uart: BufferedUart,   // add a lifetime if 0.10's type has one; the compiler will say
    params: Params,
    snap: &'static mut Frame,
    watchdog: Watchdog, // only used to reboot into another profile
}

macro_rules! say {
    ($c:expr, $($a:tt)*) => {{
        let mut s: heapless::String<512> = heapless::String::new();
        let _ = write!(s, $($a)*);
        $c.send(&s).await;
    }};
}

async fn wait_frame(after: u32, timeout_ms: u64) -> Option<(&'static Frame, u32)> {
    let deadline = Instant::now() + Duration::from_millis(timeout_ms);
    loop {
        if let Some((f, n)) = FRAMES.acquire(CONSUMER_CONSOLE) {
            if n > after {
                return Some((f, n));
            }
        }
        if Instant::now() >= deadline {
            return None;
        }
        Timer::after_millis(1).await;
    }
}

fn nibble_diffs(a: &Frame, b: &Frame) -> u32 {
    let mut d = 0;
    for (x, y) in a.iter().zip(b.iter()) {
        let mut v = x ^ y;
        while v != 0 {
            d += (v & 0xF != 0) as u32;
            v >>= 4;
        }
    }
    d
}

impl Console {

    async fn calibrate(&mut self) -> calibrate::Report {
        say!(self, "calibrating...\r\n");
        let r = calibrate::calibrate(&mut self.params, &mut *self.snap).await;
        say!(
        self,
        "calibration: {}\r\n  hdelay {} -> {}  window {} clocks  transitions {}\r\n  dot alignment: {}\r\n",
        r.result, r.before, r.after, r.window, r.transitions, r.parity
    );
        self.print_params().await;
        r
    }

    async fn hdmi_status(&mut self) {
        use core::sync::atomic::Ordering;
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
        stage, f1.wrapping_sub(f0), ctrl10, ctrl11, fifo
    );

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
        let fl = hdmi::FIRST_LATE.swap(0, Ordering::Relaxed);
        say!(self, "first late: {:08x}\r\n", fl);
        say!(self, "hdmi dbg: {}\r\n", hdmi::DBG.load(Ordering::Relaxed));
        for i in 0..24 {
            say!(self, "{:08x} ", hdmi::snap(i));
        }
        say!(self, "\r\n");
        say!(self, "output recoveries: {}\r\n", hdmi::RECOVERIES.load(Ordering::Relaxed));
        say!(
            self,
            "locked={} phase_err={} words adjust={} underruns={}\r\n",
            hdmi::LOCKED.load(Ordering::Relaxed),
            hdmi::PHASE_ERR.load(Ordering::Relaxed),
            hdmi::ADJUST.load(Ordering::Relaxed),
            hdmi::UNDERRUN.swap(0, Ordering::Relaxed),
        );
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

    async fn send(&mut self, s: &str) {
        let _ = self.uart.write_all(s.as_bytes()).await;
    }

    async fn print_params(&mut self) {
        let p = self.params;
        say!(
            self,
            "hdelay={} ({} px + {}/11)  vskip={}\r\n",
            p.hdelay,
            p.hdelay / CLKS_PER_DOT,
            p.hdelay % CLKS_PER_DOT,
            p.vskip
        );
    }

    /// Restart with current params; returns a frame number after which all
    /// frames are guaranteed to use them.
    async fn restart(&mut self) -> Option<u32> {
        CMD.signal(Command::Start(self.params));
        Timer::after_millis(2).await;
        let n = FRAMES.frame_count();
        wait_frame(n, 500).await.map(|(_, n)| n) // discard one to be safe
    }

    async fn restart_and_report(&mut self) {
        if self.restart().await.is_none() {
            say!(self, "no frames captured\r\n");
        }
        self.print_params().await;
    }

    /// Switch machine profile: live when the clock and palette match, else
    /// by rebooting into it (never returns in that case).
    async fn switch_system(&mut self, menu: &mut menu::Menu, idx: usize) {
        let name = profile::PROFILES[idx].name;
        if profile::needs_reboot(profile::active_index(), idx) {
            say!(self, "system {}: different clock, rebooting\r\n", name);
            menu.render(&self.params); // shows "Rebooting..."
            Timer::after_millis(400).await;
            profile::reboot_into(&mut self.watchdog, idx);
        }
        profile::set_active(idx);
        hdmi::apply_profile();
        self.params = profile::PROFILES[idx].params();
        menu.set_system(idx, self.params);
        say!(self, "system {}\r\n", name);
        self.restart_and_report().await;
    }

    /// Counts level changes on the five switch inputs over 2 s. Run it with
    /// nothing touching the switch, then again while pressing one direction.
    async fn buttons(&mut self) {
        let e0: [u32; 5] =
            core::array::from_fn(|i| menu::BTN_EDGES[i].load(Ordering::Relaxed));
        Timer::after_millis(2000).await;
        let raw = menu::BTN_RAW.load(Ordering::Relaxed);
        say!(self, "button edges in 2 s (GP8 GP9 GP10 GP27 GP26):");
        for i in 0..5 {
            let d = menu::BTN_EDGES[i].load(Ordering::Relaxed).wrapping_sub(e0[i]);
            say!(self, " {}", d);
        }
        say!(self, "\r\nlevel now, 1 = low/pressed (bit0 = GP8): {:05b}\r\n", raw);
    }

    async fn help(&mut self) {
        say!(self, "s=status a=analyse A=analyse+apply p=phase sweep d=dump row r=rows\r\n");
        say!(self, "c=calibrate o=hdmi status x=pio debug b=buttons n=next system\r\n");
        say!(self, ", .=hdelay -/+1clk  < >=hdelay -/+1px  [ ]=vskip -/+1  h=help\r\n");
    }

    async fn status(&mut self) {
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

        CMD.signal(Command::Start(self.params));
        Timer::after_millis(50).await;
        let f0 = FRAMES.frame_count();
        Timer::after_millis(1000).await;
        say!(self, "capture: {} frames/s  ", FRAMES.frame_count().wrapping_sub(f0));
        self.print_params().await;
    }

    async fn analyse(&mut self, apply: bool) {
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
            let hd = self.params.hdelay as i32 + dpx * CLKS_PER_DOT as i32;
            let vs = self.params.vskip as i32 + dv;
            self.params.hdelay = hd.max(16) as u32;
            self.params.vskip = vs.max(1) as u32;
            self.restart_and_report().await;
        }
    }

    /// Sweep +/-5 clocks (one full pixel) around the current hdelay. Sampling
    /// near a pixel edge gives frame-to-frame differences; mid-pixel gives ~0.
    async fn phase_sweep(&mut self) {
        let centre = self.params.hdelay;
        let mut diffs = [0u32; CLKS_PER_DOT as usize];

        say!(self, "phase  hdelay     diffs (3 frame pairs)\r\n");
        for i in 0..CLKS_PER_DOT as usize {
            self.params.hdelay = centre - 5 + i as u32;
            let Some(n0) = self.restart().await else {
                say!(self, "no frames captured\r\n");
                self.params.hdelay = centre;
                let _ = self.restart().await;
                return;
            };
            let Some((f, mut n)) = wait_frame(n0, 500).await else { break };
            self.snap.copy_from_slice(&f[..]);

            let mut total = 0u32;
            for _ in 0..3 {
                let Some((f, m)) = wait_frame(n, 500).await else { break };
                total += nibble_diffs(self.snap, f);
                self.snap.copy_from_slice(&f[..]);
                n = m;
            }
            diffs[i] = total;

            let mut bar: heapless::String<16> = heapless::String::new();
            let mut s = total;
            while s != 0 && s < 1_000_000 && bar.push('#').is_ok() {
                s /= 4;
            }
            say!(self, "{:+3}    {:6}  {:8}  {}\r\n", i as i32 - 5, self.params.hdelay, total, bar);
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

        self.params.hdelay = centre - 5 + (best_s + best_len / 2) as u32;
        say!(self, "stable window {} clocks wide; ", best_len);
        self.restart_and_report().await;
        if best_len < 4 {
            say!(self, "warning: narrow stable window - check signal integrity, or use a pattern with fine detail\r\n");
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

#[embassy_executor::task]
async fn console_task(mut c: Console) -> ! {
    Timer::after_millis(100).await;
    say!(c, "\r\nTandy capture test, clk_sys = {} Hz\r\n", embassy_rp::clocks::clk_sys_freq());
    c.status().await;
    c.help().await;

    let mut had_signal = false;
    let mut menu = menu::Menu::new(profile::active_index(), c.params);
    loop {
        let mut b = [0u8; 1];
        let r = select3(
            c.uart.read(&mut b),
            menu::KEYS.receive(),
            Timer::after_millis(250),
        )
            .await;
        let (key, button) = match r {
            Either3::First(Ok(n)) if n > 0 => (Some(b[0]), None),
            Either3::Second(k) => (None, Some(k)),
            _ => (None, None),
        };

        // Direction switch: menu navigation.
        if let Some(k) = button {
            match menu.key(k, &mut c.params) {
                menu::Action::Restart => {
                    CMD.signal(Command::Start(c.params));
                }
                menu::Action::Calibrate => {
                    menu.render(&c.params); // show "Calibrating..."
                    let r = c.calibrate().await;
                    menu.calibrated(&r);
                }
                menu::Action::SetSystem(i) => {
                    c.switch_system(&mut menu, i).await;
                }
                menu::Action::None => {}
            }
            menu.render(&c.params);
        } else if menu.open {
            menu.render(&c.params); // refresh the status line
        }

        // Auto-calibrate when a signal appears.
        let signal = hdmi::NO_SIGNAL.load(Ordering::Relaxed) == 0;
        if signal && !had_signal {
            Timer::after_millis(1000).await;
            let r = c.calibrate().await;
            menu.calibrated(&r);
            if menu.open {
                menu.render(&c.params);
            }
        }
        had_signal = signal;

        let Some(k) = key else { continue };
        match k {
            b's' => c.status().await,
            b'a' => c.analyse(false).await,
            b'A' => c.analyse(true).await,
            b'p' => c.phase_sweep().await,
            b'd' => c.dump().await,
            b'r' => c.rows().await,
            b'x' => c.pio_debug().await,
            b'o' => c.hdmi_status().await,
            b'c' => {
                let r = c.calibrate().await;
                menu.calibrated(&r);
            }
            b',' => {
                c.params.hdelay = c.params.hdelay.saturating_sub(1).max(16);
                c.restart_and_report().await;
            }
            b'.' => {
                c.params.hdelay += 1;
                c.restart_and_report().await;
            }
            b'<' => {
                c.params.hdelay = c.params.hdelay.saturating_sub(CLKS_PER_DOT).max(16);
                c.restart_and_report().await;
            }
            b'>' => {
                c.params.hdelay += CLKS_PER_DOT;
                c.restart_and_report().await;
            }
            b'[' => {
                c.params.vskip = c.params.vskip.saturating_sub(1).max(1);
                c.restart_and_report().await;
            }
            b']' => {
                c.params.vskip += 1;
                c.restart_and_report().await;
            }
            b'b' => c.buttons().await,
            b'n' => {
                let next = (profile::active_index() + 1) % profile::PROFILES.len();
                c.switch_system(&mut menu, next).await;
            }
            b'h' => c.help().await,
            _ => {}
        }
        // Serial changes to hdelay/vskip show up in the menu's positions.
        if menu.open {
            menu.render(&c.params);
        }
    }
}
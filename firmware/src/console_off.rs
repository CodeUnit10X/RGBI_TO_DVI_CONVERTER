//! Stand-in for console.rs when the `console` feature is off: same names,
//! no UART. Anything ui.rs needs from a console is listed here.
use crate::actions::Actions;
use crate::calibrate::Report;
use crate::capture::Params;

macro_rules! say {
    ($c:expr, $($a:tt)*) => {{
        let _ = (&$c, format_args!($($a)*)); // no code, but no unused-variable warnings
    }};
}
pub(crate) use say;

pub struct Console;

impl Console {
    /// No UART, so a key never arrives.
    pub async fn read_byte(&mut self) -> Option<u8> {
        core::future::pending().await
    }
    pub async fn banner(&mut self, _a: &mut Actions) {}
    pub async fn diagnostic(&mut self, _k: u8, _a: &mut Actions) {}
    pub async fn restart_and_report(&mut self, a: &mut Actions) {
        let _ = a.restart().await; // still has to restart capture
    }
    pub async fn report_calibration(&mut self, _r: &Report, _p: Params) {}
}
//! Touchpad surface edge swipes, bound from the niri config.
//!
//! Unlike [`super::edge_scroll`] (screen edges, driven by libinput scroll
//! events), this reads the touchpad's evdev node directly. libinput never
//! exposes absolute touch coordinates to clients, so the evdev layer is the
//! only place where "which part of the touchpad is the finger on" exists.
//!
//! Config example (`~/.config/niri/config.kdl`):
//!
//! ```kdl
//! touchpad-edge "left" width=100 {
//!     binds {
//!         TouchpadEdgeUp { spawn "/usr/bin/noctalia" "msg" "brightness-up" "5%"; }
//!         TouchpadEdgeDown { spawn "/usr/bin/noctalia" "msg" "brightness-down" "5%"; }
//!     }
//! }
//! touchpad-edge "right" width=100 {
//!     binds {
//!         TouchpadEdgeUp { spawn "/usr/bin/noctalia" "msg" "volume-up" "5%"; }
//!         TouchpadEdgeDown { spawn "/usr/bin/noctalia" "msg" "volume-down" "5%"; }
//!     }
//! }
//! touchpad-edge "top" width=100 {
//!     binds {
//!         TouchpadEdgeLeft { focus-column-left; }
//!         TouchpadEdgeRight { focus-column-right; }
//!     }
//! }
//! touchpad-edge "bottom" width=100 {
//!     binds {
//!         TouchpadEdgeLeft { focus-workspace-up; }
//!         TouchpadEdgeRight { focus-workspace-down; }
//!     }
//! }
//! ```
//!
//! `width` is in evdev units (this touchpad has 31 units/mm). The reader
//! thread only detects gestures and sends `(ScreenEdge, Trigger)` through a
//! calloop channel; the main loop looks up the matching bind and calls
//! `State::handle_bind`, so every niri action and `spawn` works natively.
//! While a gesture is active the device's pointer motion is dropped so the
//! cursor does not run away.

use std::collections::HashMap;
use std::fs::File;
use std::io::Read;
use std::os::unix::io::AsRawFd;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use niri_config::{ScreenEdge, Trigger};
use smithay::reexports::calloop::channel::{channel, Channel, Sender};

// linux/input-event-codes.h
const EV_SYN: u16 = 0x00;
const EV_ABS: u16 = 0x03;
const ABS_MT_SLOT: u16 = 0x2f;
const ABS_MT_POSITION_X: u16 = 0x35;
const ABS_MT_POSITION_Y: u16 = 0x36;
const ABS_MT_TRACKING_ID: u16 = 0x39;

/// `struct input_event` on 64-bit Linux: timeval + type + code + value.
const EVENT_SIZE: usize = 24;

#[repr(C)]
#[derive(Default, Clone, Copy)]
struct Absinfo {
    value: i32,
    minimum: i32,
    maximum: i32,
    fuzz: i32,
    flat: i32,
    resolution: i32,
}

fn eviocgabs(abs: u16) -> u64 {
    const IOC_READ: u64 = 2;
    (IOC_READ << 30)
        | ((std::mem::size_of::<Absinfo>() as u64) << 16)
        | ((b'E' as u64) << 8)
        | (0x40 + abs as u64)
}

fn get_absinfo(file: &File, abs: u16) -> Option<Absinfo> {
    let mut info = Absinfo::default();
    // SAFETY: the fd is valid and `info` is a correctly sized out-buffer.
    let ret = unsafe { libc::ioctl(file.as_raw_fd(), eviocgabs(abs), &mut info as *mut Absinfo) };
    (ret == 0).then_some(info)
}

fn find_touchpad() -> Option<String> {
    let text = std::fs::read_to_string("/proc/bus/input/devices").ok()?;
    for block in text.split("\n\n") {
        if !block.to_ascii_lowercase().contains("touchpad") {
            continue;
        }
        for line in block.lines() {
            if let Some(rest) = line.strip_prefix("H: Handlers=") {
                for tok in rest.split_whitespace() {
                    if tok.starts_with("event") {
                        return Some(tok.to_string());
                    }
                }
            }
        }
    }
    None
}

#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug)]
enum Side {
    Left,
    Right,
    Top,
    Bottom,
}

#[derive(Clone, Copy, PartialEq, Debug)]
enum Dir {
    Up,
    Down,
    Left,
    Right,
}

fn side_from_edge(edge: ScreenEdge) -> Side {
    match edge {
        ScreenEdge::Top => Side::Top,
        ScreenEdge::Bottom => Side::Bottom,
        ScreenEdge::Left => Side::Left,
        ScreenEdge::Right => Side::Right,
    }
}

fn to_config(side: Side, dir: Dir) -> (ScreenEdge, Trigger) {
    let edge = match side {
        Side::Left => ScreenEdge::Left,
        Side::Right => ScreenEdge::Right,
        Side::Top => ScreenEdge::Top,
        Side::Bottom => ScreenEdge::Bottom,
    };
    let trigger = match dir {
        Dir::Up => Trigger::TouchpadEdgeUp,
        Dir::Down => Trigger::TouchpadEdgeDown,
        Dir::Left => Trigger::TouchpadEdgeLeft,
        Dir::Right => Trigger::TouchpadEdgeRight,
    };
    (edge, trigger)
}

fn widths_from_rules(rules: &[(ScreenEdge, i32)]) -> HashMap<Side, i32> {
    let mut out = HashMap::new();
    for (edge, width) in rules {
        out.entry(side_from_edge(*edge)).or_insert(*width);
    }
    out
}

/// Step sizes are in evdev units (this touchpad: 31 units/mm).
const UNITS_PER_STEP: f64 = 60.;
const DRIFT_TOL: f64 = 120.;
const COOLDOWN: Duration = Duration::from_millis(50);

/// 只在首次打开设备失败时警告一次，避免每 2 秒刷屏。
static WARNED_OPEN: AtomicBool = AtomicBool::new(false);

struct Machine {
    x_min: i32,
    x_max: i32,
    y_min: i32,
    y_max: i32,
    widths: HashMap<Side, i32>,
    slots: HashMap<u32, (i32, i32)>,
    cur: u32,
    fresh: bool,
    side: Option<Side>,
    slot: u32,
    start_x: i32,
    start_y: i32,
    last_x: i32,
    last_y: i32,
    acc: f64,
    last_fire: Option<Instant>,
    cooldown: Duration,
}

impl Machine {
    fn new(ax: Absinfo, ay: Absinfo) -> Self {
        let widths = [Side::Left, Side::Right, Side::Top, Side::Bottom]
            .into_iter()
            .map(|s| (s, 100))
            .collect();
        Self {
            x_min: ax.minimum,
            x_max: ax.maximum,
            y_min: ay.minimum,
            y_max: ay.maximum,
            widths,
            slots: HashMap::new(),
            cur: 0,
            fresh: false,
            side: None,
            slot: 0,
            start_x: 0,
            start_y: 0,
            last_x: 0,
            last_y: 0,
            acc: 0.,
            last_fire: None,
            cooldown: COOLDOWN,
        }
    }

    fn set_widths(&mut self, widths: HashMap<Side, i32>) {
        self.widths = widths;
    }

    fn in_gesture(&self) -> bool {
        self.side.is_some() && !self.slots.is_empty()
    }

    fn feed(&mut self, typ: u16, code: u16, value: i32) -> Vec<(Side, Dir)> {
        match typ {
            EV_ABS => {
                match code {
                    ABS_MT_SLOT => self.cur = value.max(0) as u32,
                    ABS_MT_TRACKING_ID => {
                        if value == -1 {
                            self.slots.remove(&self.cur);
                        } else {
                            if self.slots.is_empty() {
                                self.fresh = true;
                            }
                            self.slots.entry(self.cur).or_insert((0, 0));
                        }
                    }
                    ABS_MT_POSITION_X => {
                        self.slots.entry(self.cur).or_insert((0, 0)).0 = value;
                    }
                    ABS_MT_POSITION_Y => {
                        self.slots.entry(self.cur).or_insert((0, 0)).1 = value;
                    }
                    _ => {}
                }
                Vec::new()
            }
            EV_SYN => self.on_syn(),
            _ => Vec::new(),
        }
    }

    fn on_syn(&mut self) -> Vec<(Side, Dir)> {
        if self.slots.is_empty() {
            self.side = None;
            self.acc = 0.;
            return Vec::new();
        }

        if self.fresh {
            self.fresh = false;
            if self.slots.len() != 1 {
                return Vec::new();
            }
            let (&slot, &(x, y)) = self.slots.iter().next().unwrap();
            let Some(side) = self.widths.iter().find_map(|(s, w)| {
                let hit = match s {
                    Side::Left => x < self.x_min + *w,
                    Side::Right => x > self.x_max - *w,
                    Side::Top => y < self.y_min + *w,
                    Side::Bottom => y > self.y_max - *w,
                };
                hit.then_some(*s)
            }) else {
                return Vec::new();
            };
            self.side = Some(side);
            self.slot = slot;
            self.start_x = x;
            self.start_y = y;
            self.last_x = x;
            self.last_y = y;
            self.acc = 0.;
            return Vec::new();
        }

        let Some(side) = self.side else {
            return Vec::new();
        };
        if self.slots.len() != 1 {
            self.side = None;
            self.acc = 0.;
            return Vec::new();
        }
        let Some(&(x, y)) = self.slots.get(&self.slot) else {
            self.side = None;
            self.acc = 0.;
            return Vec::new();
        };

        let delta = match side {
            Side::Left | Side::Right => {
                if f64::from((x - self.start_x).abs()) > DRIFT_TOL {
                    self.side = None;
                    self.acc = 0.;
                    return Vec::new();
                }
                self.last_y - y
            }
            Side::Top | Side::Bottom => {
                if f64::from((y - self.start_y).abs()) > DRIFT_TOL {
                    self.side = None;
                    self.acc = 0.;
                    return Vec::new();
                }
                x - self.last_x
            }
        };
        self.last_x = x;
        self.last_y = y;
        self.acc += f64::from(delta);

        let mut out = Vec::new();
        let mut fired = 0;
        while self.acc.abs() >= UNITS_PER_STEP && fired < 3 {
            let positive = self.acc > 0.;
            let dir = match (side, positive) {
                (Side::Left | Side::Right, true) => Dir::Up,
                (Side::Left | Side::Right, false) => Dir::Down,
                (Side::Top | Side::Bottom, true) => Dir::Right,
                (Side::Top | Side::Bottom, false) => Dir::Left,
            };
            self.acc -= if positive {
                UNITS_PER_STEP
            } else {
                -UNITS_PER_STEP
            };
            fired += 1;
            let now = Instant::now();
            if self.last_fire.is_none_or(|t| now.duration_since(t) >= self.cooldown) {
                self.last_fire = Some(now);
                out.push((side, dir));
            }
        }
        out
    }
}

/// Touchpad edge gesture reader. Starts a detached thread that keeps the
/// evdev node open and re-scans for the device if it disappears.
pub struct TouchpadEdge {
    active: Arc<AtomicBool>,
    device: Arc<Mutex<Option<String>>>,
    rules: Arc<Mutex<Vec<(ScreenEdge, i32)>>>,
    channel: Option<Channel<(ScreenEdge, Trigger)>>,
}

impl TouchpadEdge {
    pub fn new() -> Self {
        let (sender, channel) = channel();
        let active = Arc::new(AtomicBool::new(false));
        let device = Arc::new(Mutex::new(None));
        let rules = Arc::new(Mutex::new(Vec::new()));

        let (a, d, r) = (active.clone(), device.clone(), rules.clone());
        let _ = std::thread::Builder::new()
            .name("touchpad-edge".into())
            .spawn(move || run(a, d, r, sender));

        Self {
            active,
            device,
            rules,
            channel: Some(channel),
        }
    }

    /// Take the calloop source to install in the main loop; each event is a
    /// configured (edge, trigger) pair whose bind should be run.
    pub fn take_source(&mut self) -> Channel<(ScreenEdge, Trigger)> {
        self.channel
            .take()
            .expect("touchpad-edge source already taken")
    }

    /// Refresh the configured edge widths from the current config.
    pub fn set_rules(&self, rules: Vec<(ScreenEdge, i32)>) {
        *self.rules.lock().unwrap() = rules;
    }

    /// True while a gesture on this device is in progress; pointer motion from
    /// it should be dropped so the cursor stays put.
    pub fn should_suppress(&self, device_id: &str) -> bool {
        if !self.active.load(Ordering::Relaxed) {
            return false;
        }
        self.device.lock().unwrap().as_deref() == Some(device_id)
    }
}

impl Default for TouchpadEdge {
    fn default() -> Self {
        Self::new()
    }
}

fn run(
    active: Arc<AtomicBool>,
    device: Arc<Mutex<Option<String>>>,
    rules: Arc<Mutex<Vec<(ScreenEdge, i32)>>>,
    sender: Sender<(ScreenEdge, Trigger)>,
) {
    loop {
        let Some(name) = find_touchpad() else {
            active.store(false, Ordering::Relaxed);
            std::thread::sleep(Duration::from_secs(2));
            continue;
        };
        let path = format!("/dev/input/{name}");
        let mut file = match File::open(&path) {
            Ok(f) => f,
            Err(e) => {
                if !WARNED_OPEN.swap(true, Ordering::Relaxed) {
                    tracing::warn!("touchpad-edge: cannot open {path}: {e}");
                }
                active.store(false, Ordering::Relaxed);
                std::thread::sleep(Duration::from_secs(2));
                continue;
            }
        };
        let Some(ax) = get_absinfo(&file, ABS_MT_POSITION_X) else {
            active.store(false, Ordering::Relaxed);
            std::thread::sleep(Duration::from_secs(2));
            continue;
        };
        let Some(ay) = get_absinfo(&file, ABS_MT_POSITION_Y) else {
            active.store(false, Ordering::Relaxed);
            std::thread::sleep(Duration::from_secs(2));
            continue;
        };

        let mut machine = Machine::new(ax, ay);
        *device.lock().unwrap() = Some(name.clone());
        tracing::info!(
            "touchpad-edge: {name} x[{}..{}] y[{}..{}]",
            ax.minimum,
            ax.maximum,
            ay.minimum,
            ay.maximum
        );

        let mut buf = [0u8; EVENT_SIZE * 128];
        loop {
            let widths = widths_from_rules(&rules.lock().unwrap());
            machine.set_widths(widths);

            match file.read(&mut buf) {
                Ok(0) => break,
                Ok(n) => {
                    for chunk in buf[..n].chunks_exact(EVENT_SIZE) {
                        let typ = u16::from_ne_bytes([chunk[16], chunk[17]]);
                        let code = u16::from_ne_bytes([chunk[18], chunk[19]]);
                        let value = i32::from_ne_bytes([chunk[20], chunk[21], chunk[22], chunk[23]]);
                        for (side, dir) in machine.feed(typ, code, value) {
                            if sender.send(to_config(side, dir)).is_err() {
                                return;
                            }
                        }
                    }
                    active.store(machine.in_gesture(), Ordering::Relaxed);
                }
                Err(e) if e.kind() == std::io::ErrorKind::Interrupted => continue,
                Err(_) => break,
            }
        }

        active.store(false, Ordering::Relaxed);
        std::thread::sleep(Duration::from_secs(2));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn abs(min: i32, max: i32) -> Absinfo {
        Absinfo {
            minimum: min,
            maximum: max,
            ..Absinfo::default()
        }
    }

    fn machine() -> Machine {
        let mut m = Machine::new(abs(0, 3684), abs(0, 2338));
        m.cooldown = Duration::ZERO;
        m
    }

    fn down(m: &mut Machine, x: i32, y: i32) -> Vec<(Side, Dir)> {
        let mut out = m.feed(EV_ABS, ABS_MT_SLOT, 0);
        out.extend(m.feed(EV_ABS, ABS_MT_TRACKING_ID, 1));
        out.extend(m.feed(EV_ABS, ABS_MT_POSITION_X, x));
        out.extend(m.feed(EV_ABS, ABS_MT_POSITION_Y, y));
        out.extend(m.feed(EV_SYN, 0, 0));
        out
    }

    fn swipe(m: &mut Machine, x: i32, y: i32) -> Vec<(Side, Dir)> {
        let mut out = m.feed(EV_ABS, ABS_MT_POSITION_X, x);
        out.extend(m.feed(EV_ABS, ABS_MT_POSITION_Y, y));
        out.extend(m.feed(EV_SYN, 0, 0));
        out
    }

    #[test]
    fn left_edge_up_swipes_up() {
        let mut m = machine();
        assert!(down(&mut m, 50, 1000).is_empty());
        assert_eq!(swipe(&mut m, 50, 940), vec![(Side::Left, Dir::Up)]);
    }

    #[test]
    fn right_edge_down_swipes_down() {
        let mut m = machine();
        assert!(down(&mut m, 3600, 1000).is_empty());
        assert_eq!(swipe(&mut m, 3600, 1060), vec![(Side::Right, Dir::Down)]);
    }

    #[test]
    fn top_edge_right_swipes_right() {
        let mut m = machine();
        assert!(down(&mut m, 1800, 50).is_empty());
        assert_eq!(swipe(&mut m, 1860, 50), vec![(Side::Top, Dir::Right)]);
    }

    #[test]
    fn bottom_edge_left_swipes_left() {
        let mut m = machine();
        assert!(down(&mut m, 1800, 2300).is_empty());
        assert_eq!(swipe(&mut m, 1740, 2300), vec![(Side::Bottom, Dir::Left)]);
    }

    #[test]
    fn middle_start_ignored() {
        let mut m = machine();
        assert!(down(&mut m, 1800, 1000).is_empty());
        assert!(swipe(&mut m, 1800, 900).is_empty());
    }

    #[test]
    fn edge_boundaries() {
        let mut hit = machine();
        assert!(down(&mut hit, 99, 1000).is_empty());
        assert_eq!(swipe(&mut hit, 99, 940), vec![(Side::Left, Dir::Up)]);

        let mut miss = machine();
        assert!(down(&mut miss, 100, 1000).is_empty());
        assert!(swipe(&mut miss, 100, 940).is_empty());
    }

    #[test]
    fn drift_cancels() {
        let mut m = machine();
        assert!(down(&mut m, 50, 1000).is_empty());
        assert!(swipe(&mut m, 250, 940).is_empty());
        assert!(swipe(&mut m, 250, 800).is_empty());
    }

    #[test]
    fn small_steps_accumulate() {
        let mut m = machine();
        assert!(down(&mut m, 50, 1000).is_empty());
        let mut out = Vec::new();
        for i in 1..=4 {
            out.extend(swipe(&mut m, 50, 1000 - 15 * i));
        }
        assert_eq!(out, vec![(Side::Left, Dir::Up)]);
    }
}

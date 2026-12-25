//! One resizable window showing a software canvas.
//!
//! Windows calls the window procedure from inside many of our own calls (resizing, capture, the
//! modal loop while the user drags the frame), so it may run while the app is already busy.
//! It therefore only ever gets a shared `&State`; events wait in a queue whenever the app is borrowed.

use super::ffi::*;
use crate::platform::{Event, Key, WindowApp};
use crate::ui::canvas::Canvas;
use std::any::Any;
use std::cell::{Cell, RefCell};
use std::collections::VecDeque;
use std::panic::{AssertUnwindSafe, catch_unwind, resume_unwind};
use std::ptr::{null, null_mut};
use std::time::{Duration, Instant};

/// Smallest client area, in 96-dpi pixels.
const MIN_SIZE: (u32, u32) = (900, 560);
/// Shortest time between frames. 60 and 75 Hz screens get every refresh, faster ones every second or third.
const MIN_FRAME: Duration = Duration::from_micros(12_500);
const MODAL_TIMER: usize = 1;
const OFF_WINDOW: Event = Event::MouseMove { x: -1.0, y: -1.0 };

struct State<'a> {
    app: RefCell<&'a mut dyn WindowApp>,
    canvas: RefCell<Canvas>,
    events: RefCell<VecDeque<Event>>,
    /// Where the left button is held down, so that a stolen capture can still release it.
    pressed: Cell<Option<(f32, f32)>>,
    /// The pointer is over the window and WM_MOUSELEAVE has been requested.
    hovered: Cell<bool>,
    destroyed: Cell<bool>,
    /// A panic caught at the FFI border, to continue on our side of it.
    panic: Cell<Option<Box<dyn Any + Send>>>,
}

/// Shows a window until the app wants to quit. `w` and `h` are the client area in 96-dpi pixels.
pub fn run_window(title: &str, w: u32, h: u32, app: &mut dyn WindowApp) -> Result<(), String> {
    // Fails harmlessly if something chose the awareness already.
    SetProcessDpiAwarenessContext(DPI_PER_MONITOR_V2);
    let state = State {
        app: RefCell::new(app),
        canvas: RefCell::new(Canvas::new(w.max(1) as usize, h.max(1) as usize)),
        events: RefCell::default(),
        pressed: Cell::default(),
        hovered: Cell::default(),
        destroyed: Cell::default(),
        panic: Cell::default(),
    };
    // Declared after `state`, so it is destroyed first, also while unwinding.
    let window = Window::create(title)?;
    window.attach(&state);
    window.place(w, h);
    ShowWindow(window.hwnd, SW_SHOWNORMAL);
    SetForegroundWindow(window.hwnd);

    let mut last = Instant::now();
    loop {
        let running = pump_messages();
        if let Some(panic) = state.panic.take() {
            drop(window);
            resume_unwind(panic);
        }
        if !running || state.destroyed.get() || state.app.borrow().wants_quit() {
            return Ok(());
        }
        state.draw(window.hwnd);
        if IsIconic(window.hwnd) != 0 {
            // SAFETY: waits for this thread's messages only, no handles are passed.
            unsafe { MsgWaitForMultipleObjectsEx(0, null(), 50, QS_ALLINPUT, MWMO_INPUTAVAILABLE) };
        } else {
            wait_for_refresh(&mut last);
        }
    }
}

/// False once the thread has been asked to quit.
fn pump_messages() -> bool {
    // SAFETY: MSG is plain data; Peek fills it in before the other two read it.
    unsafe {
        let mut msg: Msg = std::mem::zeroed();
        while PeekMessageW(&mut msg, null_mut(), 0, 0, PM_REMOVE) != 0 {
            if msg.message == WM_QUIT {
                return false;
            }
            TranslateMessage(&msg);
            DispatchMessageW(&msg);
        }
    }
    true
}

fn wait_for_refresh(last: &mut Instant) {
    loop {
        let start = Instant::now();
        let flushed = DwmFlush() >= 0;
        if last.elapsed() >= MIN_FRAME {
            break;
        }
        // With the screen off or locked it returns at once; don't spin.
        if !flushed || start.elapsed() < Duration::from_millis(1) {
            std::thread::sleep(MIN_FRAME.saturating_sub(last.elapsed()));
        }
    }
    *last = Instant::now();
}

struct Window {
    hwnd: Handle,
    icons: [Handle; 2],
}

impl Window {
    fn create(title: &str) -> Result<Window, String> {
        let class_name = wide("RedlineWindow");
        // SAFETY: every pointer is valid for the duration of its call, Windows copies the strings, and
        // `wnd_proc` has the required signature.
        let hwnd = unsafe {
            let instance = GetModuleHandleW(null());
            let class = WndClassExW {
                size: size_of::<WndClassExW>() as u32,
                // Redraw everything on resize rather than showing stale strips.
                style: CS_VREDRAW_HREDRAW,
                wnd_proc,
                cls_extra: 0,
                wnd_extra: 0,
                instance,
                icon: null_mut(),
                cursor: LoadCursorW(null_mut(), IDC_ARROW),
                background: null_mut(),
                menu_name: null(),
                class_name: class_name.as_ptr(),
                icon_small: null_mut(),
            };
            if RegisterClassExW(&class) == 0 {
                let e = std::io::Error::last_os_error();
                if e.raw_os_error() != Some(ERROR_CLASS_ALREADY_EXISTS) {
                    return Err(format!("cannot register the window class: {e}"));
                }
            }
            let (name, title, auto) = (class_name.as_ptr(), wide(title), CW_USEDEFAULT);
            let (style, none) = (WS_OVERLAPPEDWINDOW, null_mut());
            CreateWindowExW(0, name, title.as_ptr(), style, auto, auto, auto, auto, none, none, instance, null())
        };
        if hwnd.is_null() {
            return Err(format!("cannot create the window: {}", std::io::Error::last_os_error()));
        }
        // An input-method editor would swallow the letter keys.
        ImmAssociateContext(hwnd, null_mut());
        let dark = 1i32;
        // SAFETY: the attribute is a 4-byte BOOL. Older systems reject it and keep a light title bar.
        unsafe { DwmSetWindowAttribute(hwnd, DWMWA_USE_IMMERSIVE_DARK_MODE, (&raw const dark).cast(), 4) };

        let scale = scale(hwnd);
        // 0 = small (title bar), 1 = big (taskbar, Alt+Tab).
        let icons = [16.0, 32.0].map(|size| make_icon((size * scale) as i32));
        for (kind, icon) in icons.iter().enumerate() {
            // SAFETY: the icons live as long as the window.
            unsafe { SendMessageW(hwnd, WM_SETICON, kind, *icon as isize) };
        }
        Ok(Window { hwnd, icons })
    }

    /// From here on messages reach the app.
    fn attach(&self, state: &State) {
        // SAFETY: only shared references to the state are ever made from this pointer, and Drop clears
        // it before the state goes away.
        unsafe { SetWindowLongPtrW(self.hwnd, GWLP_USERDATA, &raw const *state as isize) };
    }

    /// Sizes the client area to `w` x `h` logical pixels as far as the screen allows, centred.
    fn place(&self, w: u32, h: u32) {
        let (w, h) = outer_size(self.hwnd, w, h);
        let work = work_area(self.hwnd);
        let (sw, sh) = work.size();
        let (x, y) = (work.left + (sw - w) / 2, work.top + (sh - h) / 2);
        SetWindowPos(self.hwnd, null_mut(), x, y, w, h, SWP_NOZORDER_NOACTIVATE);
    }
}

impl Drop for Window {
    fn drop(&mut self) {
        // SAFETY: created on this thread and owned by us; without user data the remaining messages
        // go straight to DefWindowProc.
        unsafe {
            SetWindowLongPtrW(self.hwnd, GWLP_USERDATA, 0);
            DestroyWindow(self.hwnd);
            for icon in self.icons {
                DestroyIcon(icon);
            }
        }
    }
}

fn scale(hwnd: Handle) -> f32 {
    GetDpiForWindow(hwnd).max(96) as f32 / 96.0
}

fn work_area(hwnd: Handle) -> Rect {
    let mut info = MonitorInfo { size: size_of::<MonitorInfo>() as u32, ..Default::default() };
    // SAFETY: valid out-pointer with its size filled in.
    unsafe { GetMonitorInfoW(MonitorFromWindow(hwnd, MONITOR_DEFAULTTONEAREST), &mut info) };
    info.work
}

/// Whole-window size for a client area in logical pixels, no larger than the screen.
fn outer_size(hwnd: Handle, w: u32, h: u32) -> (i32, i32) {
    let s = scale(hwnd);
    let mut r = Rect { left: 0, top: 0, right: (w as f32 * s) as i32, bottom: (h as f32 * s) as i32 };
    // SAFETY: valid in-out pointer.
    unsafe { AdjustWindowRectExForDpi(&mut r, WS_OVERLAPPEDWINDOW, 0, 0, GetDpiForWindow(hwnd)) };
    let ((w, h), (sw, sh)) = (r.size(), work_area(hwnd).size());
    (w.min(sw), h.min(sh))
}

fn client_size(hwnd: Handle) -> (usize, usize) {
    let mut r = Rect::default();
    // SAFETY: valid out-pointer.
    unsafe { GetClientRect(hwnd, &mut r) };
    (r.right.max(0) as usize, r.bottom.max(0) as usize)
}

unsafe extern "system" fn wnd_proc(hwnd: Handle, msg: u32, wparam: usize, lparam: isize) -> isize {
    // SAFETY: the user data is null or the `State` in `run_window`, which outlives the window's
    // attachment to it; it is only ever shared, with interior mutability.
    let state = unsafe { (GetWindowLongPtrW(hwnd, GWLP_USERDATA) as *const State).as_ref() };
    if let Some(state) = state {
        let handled = catch_unwind(AssertUnwindSafe(|| state.message(hwnd, msg, wparam, lparam)));
        match handled {
            Ok(Some(result)) => return result,
            Ok(None) => {}
            Err(panic) => state.panic.set(Some(panic)),
        }
    }
    // SAFETY: the arguments are passed on exactly as received.
    unsafe { DefWindowProcW(hwnd, msg, wparam, lparam) }
}

impl State<'_> {
    /// `None` leaves the message to Windows.
    fn message(&self, hwnd: Handle, msg: u32, wparam: usize, lparam: isize) -> Option<isize> {
        match msg {
            WM_KEYDOWN => {
                if let Some(key) = key(wparam) {
                    // Bit 30: the key was already down.
                    self.send(Event::KeyDown { key, repeat: lparam >> 30 & 1 != 0 });
                }
            }
            // F10 alone would open the (missing) menu and stall the loop. The other keys here have Alt
            // held: Alt+F4, Alt+Space and friends belong to Windows.
            WM_SYSKEYDOWN if wparam == VK_F10 => {
                self.send(Event::KeyDown { key: Key::F(10), repeat: lparam >> 30 & 1 != 0 });
            }
            WM_KEYUP => {
                if let Some(key) = key(wparam) {
                    self.send(Event::KeyUp { key });
                }
            }
            // A key pressed before Alt is released through here; it must not stick.
            WM_SYSKEYUP => {
                if let Some(key) = key(wparam) {
                    self.send(Event::KeyUp { key });
                }
                return (wparam == VK_F10).then_some(0);
            }
            // A tapped Alt, or Alt+letter, looks for a menu bar: ignore all but Alt+Space.
            WM_SYSCOMMAND => {
                let menu_key = wparam & 0xFFF0 == SC_KEYMENU && lparam != b' ' as isize;
                return menu_key.then_some(0);
            }

            WM_MOUSEMOVE => {
                let (x, y) = low_high(lparam);
                if !self.hovered.replace(true) {
                    let size = size_of::<TrackMouse>() as u32;
                    // SAFETY: valid struct with its size filled in.
                    unsafe { TrackMouseEvent(&mut TrackMouse { size, flags: TME_LEAVE, hwnd, hover_time: 0 }) };
                }
                if self.pressed.get().is_some() {
                    self.pressed.set(Some((x, y)));
                }
                self.send(Event::MouseMove { x, y });
            }
            WM_MOUSELEAVE => {
                self.hovered.set(false);
                // A drag goes on outside the window.
                if self.pressed.get().is_none() {
                    self.send(OFF_WINDOW);
                }
            }
            WM_LBUTTONDOWN => {
                let (x, y) = low_high(lparam);
                self.pressed.set(Some((x, y)));
                SetCapture(hwnd);
                self.send(Event::MouseDown { x, y });
            }
            WM_LBUTTONUP => {
                let (x, y) = low_high(lparam);
                if self.pressed.take().is_some() {
                    ReleaseCapture();
                    self.send(Event::MouseUp { x, y });
                }
            }
            WM_CAPTURECHANGED => {
                if let Some((x, y)) = self.pressed.take() {
                    self.send(Event::MouseUp { x, y });
                }
            }
            WM_MOUSEWHEEL => {
                let (x, y) = to_client(hwnd, lparam);
                self.send(Event::Wheel { x, y, lines: (wparam >> 16) as i16 as f32 / 120.0 });
            }
            // Pressing the title bar blocks for half a second to see whether it is a drag, unless the
            // mouse moves. Pretend it did, so that the picture never freezes.
            WM_NCLBUTTONDOWN => {
                if wparam == HTCAPTION {
                    let (x, y) = to_client(hwnd, lparam);
                    let packed = (y as i16 as u16 as u32) << 16 | x as i16 as u16 as u32;
                    PostMessageW(hwnd, WM_MOUSEMOVE, 0, packed as i32 as isize);
                }
                return None;
            }

            WM_KILLFOCUS => self.send(Event::Blur),
            WM_CLOSE => self.send(Event::Close),
            WM_NCDESTROY => {
                self.destroyed.set(true);
                return None;
            }

            // Windows runs its own message loop while the frame is dragged or the system menu is open,
            // so a timer has to keep the picture moving.
            WM_ENTERSIZEMOVE | WM_ENTERMENULOOP => {
                // SAFETY: a plain timer without a callback function.
                unsafe { SetTimer(hwnd, MODAL_TIMER, 10, null()) };
            }
            WM_EXITSIZEMOVE | WM_EXITMENULOOP => {
                KillTimer(hwnd, MODAL_TIMER);
            }
            WM_TIMER if wparam == MODAL_TIMER => self.draw(hwnd),
            WM_SIZE => {
                if wparam != SIZE_MINIMIZED {
                    self.draw(hwnd);
                }
            }
            WM_PAINT => {
                ValidateRect(hwnd, None);
                self.present(hwnd);
            }
            WM_ERASEBKGND => return Some(1),
            WM_GETMINMAXINFO => {
                let (x, y) = outer_size(hwnd, MIN_SIZE.0, MIN_SIZE.1);
                // SAFETY: for this message lparam points at a MINMAXINFO we may change.
                unsafe { (*(lparam as *mut MinMaxInfo)).min_track = Point { x, y } };
            }
            WM_DPICHANGED => {
                // SAFETY: for this message lparam points at the suggested window rectangle.
                let r = unsafe { *(lparam as *const Rect) };
                let (w, h) = r.size();
                SetWindowPos(hwnd, null_mut(), r.left, r.top, w, h, SWP_NOZORDER_NOACTIVATE);
            }
            _ => return None,
        }
        Some(0)
    }

    fn send(&self, event: Event) {
        self.events.borrow_mut().push_back(event);
        if let Ok(mut app) = self.app.try_borrow_mut() {
            self.deliver(&mut **app);
        }
    }

    fn deliver(&self, app: &mut dyn WindowApp) {
        // Not a `while let`: the queue must not stay borrowed while the app runs.
        loop {
            let Some(event) = self.events.borrow_mut().pop_front() else { return };
            app.event(event);
        }
    }

    fn draw(&self, hwnd: Handle) {
        {
            let (Ok(mut app), Ok(mut canvas)) = (self.app.try_borrow_mut(), self.canvas.try_borrow_mut()) else {
                return;
            };
            self.deliver(&mut **app);
            let (w, h) = client_size(hwnd);
            if w > 0 && h > 0 && (w, h) != (canvas.width(), canvas.height()) {
                canvas.resize(w, h);
            }
            app.frame(&mut canvas, scale(hwnd));
        }
        self.present(hwnd);
    }

    /// Copies the canvas to the window.
    fn present(&self, hwnd: Handle) {
        let Ok(canvas) = self.canvas.try_borrow() else { return };
        let (w, h) = (canvas.width(), canvas.height());
        let pixels = canvas.pixels();
        assert!(pixels.len() >= w * h, "canvas smaller than its size");
        if IsIconic(hwnd) != 0 {
            return;
        }
        let info = BitmapHeader {
            size: size_of::<BitmapHeader>() as u32,
            width: w as i32,
            height: -(h as i32),
            planes: 1,
            bits: 32,
            compression: 0,
            image_size: 0,
            ppm: [0; 2],
            colours: [0; 2],
        };
        let dc = GetDC(hwnd);
        let (cw, ch) = (w as u32, h as u32);
        // SAFETY: `pixels` holds the w x h 32-bit pixels the header describes, checked above.
        unsafe { SetDIBitsToDevice(dc, 0, 0, cw, ch, 0, 0, 0, ch, pixels.as_ptr().cast(), &info, 0) };
        ReleaseDC(hwnd, dc);
    }
}

/// Two signed 16-bit coordinates; negative ones occur during a drag.
fn low_high(lparam: isize) -> (f32, f32) {
    (lparam as i16 as f32, (lparam >> 16) as i16 as f32)
}

fn to_client(hwnd: Handle, lparam: isize) -> (f32, f32) {
    let mut p = Point { x: lparam as i16 as i32, y: (lparam >> 16) as i16 as i32 };
    // SAFETY: valid in-out pointer.
    unsafe { ScreenToClient(hwnd, &mut p) };
    (p.x as f32, p.y as f32)
}

/// Virtual-key code -> key.
fn key(vk: usize) -> Option<Key> {
    Some(match vk as u8 {
        _ if vk > 0xFF => return None,
        c @ (b'0'..=b'9' | b'A'..=b'Z') => Key::Char(c as char),
        n @ 0x60..=0x69 => Key::Char((b'0' + n - 0x60) as char),
        0x6B | 0xBB => Key::Char('+'),
        0x6D | 0xBD => Key::Char('-'),
        f @ 0x70..=0x87 => Key::F(f - 0x6F),
        0x09 => Key::Tab,
        0x0D => Key::Enter,
        0x10 => Key::Shift,
        0x11 => Key::Ctrl,
        0x1B => Key::Escape,
        0x20 => Key::Space,
        0x21 => Key::PageUp,
        0x22 => Key::PageDown,
        0x23 => Key::End,
        0x24 => Key::Home,
        0x25 => Key::Left,
        0x26 => Key::Up,
        0x27 => Key::Right,
        0x28 => Key::Down,
        _ => return None,
    })
}

// ---------------------------------------------------------------- icon

fn make_icon(size: i32) -> Handle {
    let bits = icon_bits(size);
    // SAFETY: `bits` is a complete icon image of the stated length. A null result means the default icon.
    unsafe { CreateIconFromResourceEx(bits.as_ptr(), bits.len() as u32, 1, 0x0003_0000, size, size, 0) }
}

/// An icon resource: bitmap header, BGRA rows from the bottom up, then an all-zero 1-bit mask.
fn icon_bits(size: i32) -> Vec<u8> {
    let mut out = Vec::new();
    let planes_and_bits = 1 | 32 << 16;
    for field in [40, size, size * 2, planes_and_bits, 0, 0, 0, 0, 0, 0] {
        out.extend(field.to_le_bytes());
    }
    for y in (0..size).rev() {
        for x in 0..size {
            // 4 x 4 samples per pixel, averaged with premultiplied alpha.
            let mut sum = [0.0f32; 4];
            for i in 0..16 {
                let at = |p: i32, sub: i32| ((p as f32 + (sub as f32 + 0.5) / 4.0) / size as f32) * 2.0 - 1.0;
                if let Some(rgb) = tachometer(at(x, i % 4), at(y, i / 4)) {
                    for (s, c) in sum.iter_mut().zip([rgb & 255, rgb >> 8 & 255, rgb >> 16, 255]) {
                        *s += c as f32;
                    }
                }
            }
            let covered = (sum[3] / 255.0).max(1.0);
            out.extend([sum[0] / covered, sum[1] / covered, sum[2] / covered, sum[3] / 16.0].map(|v| v as u8));
        }
    }
    let mask_row = (size as usize).div_ceil(32) * 4;
    out.resize(out.len() + mask_row * size as usize, 0);
    out
}

/// The icon's drawing: a rev counter with its needle in the red. Coordinates -1..1, y down.
fn tachometer(x: f32, y: f32) -> Option<u32> {
    let r = x.hypot(y);
    // Clockwise from the lower left, where the scale starts: 0..270 degrees.
    let turn = (y.atan2(x).to_degrees() + 225.0).rem_euclid(360.0);
    let (nx, ny) = (0.866, -0.5);
    let along = x * nx + y * ny;
    let across = (x * ny - y * nx).abs();
    Some(match () {
        _ if r > 0.98 => return None,
        _ if r < 0.17 => 0xF2F4F7,
        _ if (0.0..0.80).contains(&along) && across < 0.10 - 0.06 * along => 0xFF4B33,
        _ if (0.66..0.86).contains(&r) && turn < 195.0 => 0xC9D0DA,
        _ if (0.66..0.86).contains(&r) && turn < 270.0 => 0xE5261F,
        _ => 0x15181E,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn keys() {
        assert_eq!(key(b'W' as usize), Some(Key::Char('W')));
        assert_eq!(key(0x69), Some(Key::Char('9')));
        assert_eq!((key(0x6B), key(0xBB)), (Some(Key::Char('+')), Some(Key::Char('+'))));
        assert_eq!((key(0x70), key(0x7B)), (Some(Key::F(1)), Some(Key::F(12))));
        assert_eq!(key(0x26), Some(Key::Up));
        // Alt, and a code that only looks like a key once truncated.
        assert_eq!((key(0x12), key(0x141)), (None, None));
    }

    #[test]
    fn coordinates_are_signed() {
        assert_eq!(low_high(0x0005_FFFE), (-2.0, 5.0));
        assert_eq!(low_high(0xFFFF_0003), (3.0, -1.0));
    }

    #[test]
    fn icon_has_the_size_windows_expects() {
        for size in [16usize, 24, 33] {
            assert_eq!(icon_bits(size as i32).len(), 40 + size * size * 4 + size.div_ceil(32) * 4 * size);
        }
        let mut handle = make_icon(32);
        assert!(!handle.is_null());
        // SAFETY: just created, used nowhere else.
        unsafe { DestroyIcon(std::mem::replace(&mut handle, null_mut())) };
    }
}

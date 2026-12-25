//! The slice of the Win32 API this program uses, written out by hand from the documented ABI.
//! Functions that are sound for any argument (they validate handles and take no pointers) are `safe`.
#![allow(non_snake_case)]

use std::ffi::c_void;
use std::mem::{offset_of, size_of};

pub type Handle = *mut c_void;
pub type WndProc = unsafe extern "system" fn(Handle, u32, usize, isize) -> isize;

/// UTF-16 with a terminating zero.
pub fn wide(s: &str) -> Vec<u16> {
    s.encode_utf16().chain([0]).collect()
}

// ---------------------------------------------------------------- windows and drawing

#[repr(C)]
pub struct WndClassExW {
    pub size: u32,
    pub style: u32,
    pub wnd_proc: WndProc,
    pub cls_extra: i32,
    pub wnd_extra: i32,
    pub instance: Handle,
    pub icon: Handle,
    pub cursor: Handle,
    pub background: Handle,
    pub menu_name: *const u16,
    pub class_name: *const u16,
    pub icon_small: Handle,
}
const _: () = assert!(size_of::<WndClassExW>() == 80 && offset_of!(WndClassExW, class_name) == 64);

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct Point {
    pub x: i32,
    pub y: i32,
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct Rect {
    pub left: i32,
    pub top: i32,
    pub right: i32,
    pub bottom: i32,
}

impl Rect {
    pub fn size(&self) -> (i32, i32) {
        (self.right - self.left, self.bottom - self.top)
    }
}

#[repr(C)]
pub struct Msg {
    pub hwnd: Handle,
    pub message: u32,
    pub wparam: usize,
    pub lparam: isize,
    pub time: u32,
    pub pt: Point,
    pub private: u32,
}
const _: () = assert!(size_of::<Msg>() == 48 && offset_of!(Msg, pt) == 36);

#[repr(C)]
pub struct MinMaxInfo {
    pub reserved: Point,
    pub max_size: Point,
    pub max_position: Point,
    pub min_track: Point,
    pub max_track: Point,
}
const _: () = assert!(size_of::<MinMaxInfo>() == 40);

#[repr(C)]
#[derive(Default)]
pub struct MonitorInfo {
    pub size: u32,
    pub monitor: Rect,
    pub work: Rect,
    pub flags: u32,
}
const _: () = assert!(size_of::<MonitorInfo>() == 40);

#[repr(C)]
pub struct TrackMouse {
    pub size: u32,
    pub flags: u32,
    pub hwnd: Handle,
    pub hover_time: u32,
}
const _: () = assert!(size_of::<TrackMouse>() == 24);

/// BITMAPINFOHEADER; for 32-bit BI_RGB it stands in for the whole BITMAPINFO.
#[repr(C)]
pub struct BitmapHeader {
    pub size: u32,
    pub width: i32,
    /// Negative = top row first.
    pub height: i32,
    pub planes: u16,
    pub bits: u16,
    pub compression: u32,
    pub image_size: u32,
    pub ppm: [i32; 2],
    pub colours: [u32; 2],
}
const _: () = assert!(size_of::<BitmapHeader>() == 40 && offset_of!(BitmapHeader, bits) == 14);

pub const WM_SIZE: u32 = 0x0005;
pub const WM_KILLFOCUS: u32 = 0x0008;
pub const WM_PAINT: u32 = 0x000F;
pub const WM_CLOSE: u32 = 0x0010;
pub const WM_QUIT: u32 = 0x0012;
pub const WM_ERASEBKGND: u32 = 0x0014;
pub const WM_GETMINMAXINFO: u32 = 0x0024;
pub const WM_SETICON: u32 = 0x0080;
pub const WM_NCDESTROY: u32 = 0x0082;
pub const WM_NCLBUTTONDOWN: u32 = 0x00A1;
pub const WM_KEYDOWN: u32 = 0x0100;
pub const WM_KEYUP: u32 = 0x0101;
pub const WM_SYSKEYDOWN: u32 = 0x0104;
pub const WM_SYSKEYUP: u32 = 0x0105;
pub const WM_SYSCOMMAND: u32 = 0x0112;
pub const WM_TIMER: u32 = 0x0113;
pub const WM_MOUSEMOVE: u32 = 0x0200;
pub const WM_LBUTTONDOWN: u32 = 0x0201;
pub const WM_LBUTTONUP: u32 = 0x0202;
pub const WM_MOUSEWHEEL: u32 = 0x020A;
pub const WM_ENTERMENULOOP: u32 = 0x0211;
pub const WM_EXITMENULOOP: u32 = 0x0212;
pub const WM_CAPTURECHANGED: u32 = 0x0215;
pub const WM_ENTERSIZEMOVE: u32 = 0x0231;
pub const WM_EXITSIZEMOVE: u32 = 0x0232;
pub const WM_MOUSELEAVE: u32 = 0x02A3;
pub const WM_DPICHANGED: u32 = 0x02E0;

pub const SIZE_MINIMIZED: usize = 1;
pub const HTCAPTION: usize = 2;
pub const SC_KEYMENU: usize = 0xF100;
pub const VK_F10: usize = 0x79;
pub const CS_VREDRAW_HREDRAW: u32 = 0x0003;
pub const WS_OVERLAPPEDWINDOW: u32 = 0x00CF_0000;
pub const CW_USEDEFAULT: i32 = i32::MIN;
pub const GWLP_USERDATA: i32 = -21;
pub const IDC_ARROW: *const u16 = 32512 as *const u16;
pub const SW_SHOWNORMAL: i32 = 1;
pub const SWP_NOZORDER_NOACTIVATE: u32 = 0x0014;
pub const PM_REMOVE: u32 = 1;
pub const QS_ALLINPUT: u32 = 0x04FF;
pub const MWMO_INPUTAVAILABLE: u32 = 4;
pub const TME_LEAVE: u32 = 2;
pub const MONITOR_DEFAULTTONEAREST: u32 = 2;
pub const DPI_PER_MONITOR_V2: Handle = -4isize as Handle;
pub const DWMWA_USE_IMMERSIVE_DARK_MODE: u32 = 20;
pub const ERROR_CLASS_ALREADY_EXISTS: i32 = 1410;

#[link(name = "user32", kind = "raw-dylib")]
unsafe extern "system" {
    pub fn RegisterClassExW(class: *const WndClassExW) -> u16;
    pub fn CreateWindowExW(
        ex_style: u32,
        class: *const u16,
        title: *const u16,
        style: u32,
        x: i32,
        y: i32,
        w: i32,
        h: i32,
        parent: Handle,
        menu: Handle,
        instance: Handle,
        param: *const c_void,
    ) -> Handle;
    pub fn DestroyWindow(hwnd: Handle) -> i32;
    pub fn DefWindowProcW(hwnd: Handle, msg: u32, wparam: usize, lparam: isize) -> isize;
    pub fn SetWindowLongPtrW(hwnd: Handle, index: i32, value: isize) -> isize;
    pub fn SendMessageW(hwnd: Handle, msg: u32, wparam: usize, lparam: isize) -> isize;
    pub fn PeekMessageW(msg: *mut Msg, hwnd: Handle, first: u32, last: u32, remove: u32) -> i32;
    pub fn TranslateMessage(msg: *const Msg) -> i32;
    pub fn DispatchMessageW(msg: *const Msg) -> isize;
    pub fn MsgWaitForMultipleObjectsEx(n: u32, handles: *const Handle, ms: u32, mask: u32, flags: u32) -> u32;
    pub fn GetClientRect(hwnd: Handle, rect: *mut Rect) -> i32;
    pub fn ScreenToClient(hwnd: Handle, point: *mut Point) -> i32;
    pub fn AdjustWindowRectExForDpi(rect: *mut Rect, style: u32, menu: i32, ex_style: u32, dpi: u32) -> i32;
    pub fn GetMonitorInfoW(monitor: Handle, info: *mut MonitorInfo) -> i32;
    pub fn TrackMouseEvent(track: *mut TrackMouse) -> i32;
    pub fn LoadCursorW(instance: Handle, name: *const u16) -> Handle;
    pub fn CreateIconFromResourceEx(
        bits: *const u8,
        len: u32,
        icon: i32,
        version: u32,
        w: i32,
        h: i32,
        flags: u32,
    ) -> Handle;
    pub fn DestroyIcon(icon: Handle) -> i32;
    pub fn SetTimer(hwnd: Handle, id: usize, ms: u32, callback: *const c_void) -> usize;
    pub safe fn GetWindowLongPtrW(hwnd: Handle, index: i32) -> isize;
    pub safe fn KillTimer(hwnd: Handle, id: usize) -> i32;
    pub safe fn ShowWindow(hwnd: Handle, cmd: i32) -> i32;
    pub safe fn SetForegroundWindow(hwnd: Handle) -> i32;
    pub safe fn SetWindowPos(hwnd: Handle, after: Handle, x: i32, y: i32, w: i32, h: i32, flags: u32) -> i32;
    pub safe fn PostMessageW(hwnd: Handle, msg: u32, wparam: usize, lparam: isize) -> i32;
    pub safe fn ValidateRect(hwnd: Handle, rect: Option<&Rect>) -> i32;
    pub safe fn IsIconic(hwnd: Handle) -> i32;
    pub safe fn SetCapture(hwnd: Handle) -> Handle;
    pub safe fn ReleaseCapture() -> i32;
    pub safe fn GetDC(hwnd: Handle) -> Handle;
    pub safe fn ReleaseDC(hwnd: Handle, dc: Handle) -> i32;
    pub safe fn MonitorFromWindow(hwnd: Handle, flags: u32) -> Handle;
    pub safe fn GetDpiForWindow(hwnd: Handle) -> u32;
    pub safe fn SetProcessDpiAwarenessContext(context: Handle) -> i32;
}

#[link(name = "gdi32", kind = "raw-dylib")]
unsafe extern "system" {
    pub fn SetDIBitsToDevice(
        dc: Handle,
        x: i32,
        y: i32,
        w: u32,
        h: u32,
        src_x: i32,
        src_y: i32,
        first_row: u32,
        rows: u32,
        bits: *const c_void,
        info: *const BitmapHeader,
        usage: u32,
    ) -> i32;
}

#[link(name = "dwmapi", kind = "raw-dylib")]
unsafe extern "system" {
    pub fn DwmSetWindowAttribute(hwnd: Handle, attribute: u32, value: *const c_void, size: u32) -> i32;
    pub safe fn DwmFlush() -> i32;
}

#[link(name = "imm32", kind = "raw-dylib")]
unsafe extern "system" {
    pub safe fn ImmAssociateContext(hwnd: Handle, context: Handle) -> Handle;
}

// ---------------------------------------------------------------- process, console, events

pub const STD_INPUT_HANDLE: u32 = -10i32 as u32;
pub const STD_OUTPUT_HANDLE: u32 = -11i32 as u32;
pub const STD_ERROR_HANDLE: u32 = -12i32 as u32;
pub const WAIT_OBJECT_0: u32 = 0;

#[link(name = "kernel32", kind = "raw-dylib")]
unsafe extern "system" {
    pub fn GetModuleHandleW(name: *const u16) -> Handle;
    pub fn GetConsoleProcessList(pids: *mut u32, count: u32) -> u32;
    pub fn GetConsoleMode(console: Handle, mode: *mut u32) -> i32;
    pub fn SetStdHandle(id: u32, handle: Handle) -> i32;
    pub safe fn GetStdHandle(id: u32) -> Handle;
    pub safe fn FreeConsole() -> i32;
    pub fn CreateEventW(security: *const c_void, manual: i32, initial: i32, name: *const u16) -> Handle;
    pub safe fn WaitForSingleObject(handle: Handle, ms: u32) -> u32;
    pub fn CloseHandle(handle: Handle) -> i32;
}

// ---------------------------------------------------------------- COM and WASAPI

#[repr(C)]
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Guid(pub u32, pub u16, pub u16, pub [u8; 8]);
const _: () = assert!(size_of::<Guid>() == 16);

pub const CLSID_MM_DEVICE_ENUMERATOR: Guid =
    Guid(0xBCDE0395, 0xE52F, 0x467C, [0x8E, 0x3D, 0xC4, 0x57, 0x92, 0x91, 0x69, 0x2E]);
pub const IID_MM_DEVICE_ENUMERATOR: Guid =
    Guid(0xA95664D2, 0x9614, 0x4F35, [0xA7, 0x46, 0xDE, 0x8D, 0xB6, 0x36, 0x17, 0xE6]);
pub const IID_MM_NOTIFICATION_CLIENT: Guid =
    Guid(0x7991EEC9, 0x7E89, 0x4D85, [0x83, 0x90, 0x6C, 0x70, 0x3C, 0xEC, 0x60, 0xC0]);
pub const IID_AUDIO_CLIENT: Guid =
    Guid(0x1CB9AD4C, 0xDBFA, 0x4C32, [0xB1, 0x78, 0xC2, 0xF5, 0x68, 0xA7, 0x03, 0xB2]);
pub const IID_AUDIO_RENDER_CLIENT: Guid =
    Guid(0xF294ACFC, 0x3146, 0x4483, [0xA7, 0xBF, 0xAD, 0xDC, 0xA7, 0xC2, 0x60, 0xE2]);
pub const IID_UNKNOWN: Guid = Guid(0, 0, 0, [0xC0, 0, 0, 0, 0, 0, 0, 0x46]);

type This = *mut c_void;
/// A vtable slot this program never calls.
type Slot = usize;

/// Any COM interface pointer starts with these three.
#[repr(C)]
pub struct UnknownVtbl {
    pub query: unsafe extern "system" fn(This, *const Guid, *mut *mut c_void) -> i32,
    pub add_ref: unsafe extern "system" fn(This) -> u32,
    pub release: unsafe extern "system" fn(This) -> u32,
}

#[repr(C)]
pub struct EnumeratorVtbl {
    base: UnknownVtbl,
    enum_endpoints: Slot,
    pub default_endpoint: unsafe extern "system" fn(This, i32, i32, *mut *mut c_void) -> i32,
    get_device: Slot,
    pub register: unsafe extern "system" fn(This, *const c_void) -> i32,
    pub unregister: unsafe extern "system" fn(This, *const c_void) -> i32,
}
const _: () = assert!(offset_of!(EnumeratorVtbl, unregister) == 7 * 8);

#[repr(C)]
pub struct DeviceVtbl {
    base: UnknownVtbl,
    pub activate: unsafe extern "system" fn(This, *const Guid, u32, *const c_void, *mut *mut c_void) -> i32,
}

#[repr(C)]
pub struct AudioClientVtbl {
    base: UnknownVtbl,
    pub initialize:
        unsafe extern "system" fn(This, i32, u32, i64, i64, *const WaveFormat, *const Guid) -> i32,
    pub buffer_size: unsafe extern "system" fn(This, *mut u32) -> i32,
    pub latency: unsafe extern "system" fn(This, *mut i64) -> i32,
    pub padding: unsafe extern "system" fn(This, *mut u32) -> i32,
    is_format_supported: Slot,
    mix_format: Slot,
    device_period: Slot,
    pub start: unsafe extern "system" fn(This) -> i32,
    pub stop: unsafe extern "system" fn(This) -> i32,
    reset: Slot,
    pub set_event: unsafe extern "system" fn(This, Handle) -> i32,
    pub service: unsafe extern "system" fn(This, *const Guid, *mut *mut c_void) -> i32,
}
const _: () = assert!(offset_of!(AudioClientVtbl, start) == 10 * 8 && offset_of!(AudioClientVtbl, service) == 14 * 8);

#[repr(C)]
pub struct RenderClientVtbl {
    base: UnknownVtbl,
    pub get: unsafe extern "system" fn(This, u32, *mut *mut u8) -> i32,
    pub release: unsafe extern "system" fn(This, u32, u32) -> i32,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct PropertyKey(pub Guid, pub u32);
const _: () = assert!(size_of::<PropertyKey>() == 20);

/// IMMNotificationClient: the one interface this program implements rather than calls.
#[repr(C)]
pub struct NotificationVtbl {
    pub base: UnknownVtbl,
    pub state_changed: unsafe extern "system" fn(This, *const u16, u32) -> i32,
    pub added: unsafe extern "system" fn(This, *const u16) -> i32,
    pub removed: unsafe extern "system" fn(This, *const u16) -> i32,
    pub default_changed: unsafe extern "system" fn(This, i32, i32, *const u16) -> i32,
    pub property_changed: unsafe extern "system" fn(This, *const u16, PropertyKey) -> i32,
}

/// An owned COM reference whose interface has the vtable `V`.
pub struct Com<V>(*mut *const V);

impl<V> Com<V> {
    /// # Safety
    /// `p` must be null or an owned reference to an interface laid out as `V`, which starts with `UnknownVtbl`.
    pub unsafe fn from_raw(p: *mut c_void) -> Option<Com<V>> {
        (!p.is_null()).then_some(Com(p.cast()))
    }
    pub fn this(&self) -> This {
        self.0.cast()
    }
    pub fn vtbl(&self) -> &V {
        // SAFETY: a live interface pointer points at its vtable pointer, which outlives the object.
        unsafe { &**self.0 }
    }
}

impl<V> Drop for Com<V> {
    fn drop(&mut self) {
        // SAFETY: `from_raw` guarantees the IUnknown prefix and that this reference is ours to give up.
        unsafe { ((**self.0.cast::<*const UnknownVtbl>()).release)(self.this()) };
    }
}

pub const COINIT_MULTITHREADED: u32 = 0;
pub const CLSCTX_ALL: u32 = 0x17;
pub const E_NOINTERFACE: i32 = 0x8000_4002_u32 as i32;
/// HRESULT_FROM_WIN32(ERROR_NOT_FOUND): there is no default endpoint.
pub const E_NOT_FOUND: i32 = 0x8007_0490_u32 as i32;
pub const E_RENDER: i32 = 0;
pub const E_CONSOLE: i32 = 0;
pub const AUDCLNT_SHAREMODE_SHARED: i32 = 0;
pub const AUDCLNT_STREAMFLAGS_EVENTCALLBACK: u32 = 0x0004_0000;
pub const AUDCLNT_STREAMFLAGS_SRC_DEFAULT_QUALITY: u32 = 0x0800_0000;
pub const AUDCLNT_STREAMFLAGS_AUTOCONVERTPCM: u32 = 0x8000_0000;

#[link(name = "ole32", kind = "raw-dylib")]
unsafe extern "system" {
    pub fn CoInitializeEx(reserved: *const c_void, mode: u32) -> i32;
    pub fn CoUninitialize();
    pub fn CoCreateInstance(
        class: *const Guid,
        outer: *const c_void,
        context: u32,
        iid: *const Guid,
        out: *mut *mut c_void,
    ) -> i32;
}

#[link(name = "avrt", kind = "raw-dylib")]
unsafe extern "system" {
    pub fn AvSetMmThreadCharacteristicsW(task: *const u16, index: *mut u32) -> Handle;
    pub fn AvRevertMmThreadCharacteristics(handle: Handle) -> i32;
}

// ---------------------------------------------------------------- waveOut

pub const WAVE_FORMAT_PCM: u16 = 1;
pub const WAVE_FORMAT_IEEE_FLOAT: u16 = 3;

/// WAVEFORMATEX, which the SDK packs to one byte.
#[repr(C, packed)]
pub struct WaveFormat {
    pub tag: u16,
    pub channels: u16,
    pub rate: u32,
    pub bytes_per_second: u32,
    pub block_align: u16,
    pub bits: u16,
    pub extra: u16,
}
const _: () = assert!(size_of::<WaveFormat>() == 18);

#[repr(C)]
pub struct WaveHeader {
    pub data: *mut u8,
    pub len: u32,
    pub recorded: u32,
    pub user: usize,
    pub flags: u32,
    pub loops: u32,
    pub next: *mut c_void,
    pub reserved: usize,
}
const _: () = assert!(size_of::<WaveHeader>() == 48 && offset_of!(WaveHeader, flags) == 24);

pub const WAVE_MAPPER: u32 = u32::MAX;
pub const CALLBACK_EVENT: u32 = 0x0005_0000;
pub const WHDR_INQUEUE: u32 = 0x10;

#[link(name = "winmm", kind = "raw-dylib")]
unsafe extern "system" {
    pub safe fn waveOutGetNumDevs() -> u32;
    pub fn waveOutOpen(
        out: *mut Handle,
        device: u32,
        format: *const WaveFormat,
        callback: usize,
        instance: usize,
        flags: u32,
    ) -> u32;
    pub fn waveOutPrepareHeader(wave: Handle, header: *mut WaveHeader, size: u32) -> u32;
    pub fn waveOutUnprepareHeader(wave: Handle, header: *mut WaveHeader, size: u32) -> u32;
    pub fn waveOutWrite(wave: Handle, header: *mut WaveHeader, size: u32) -> u32;
    pub fn waveOutReset(wave: Handle) -> u32;
    pub fn waveOutClose(wave: Handle) -> u32;
}

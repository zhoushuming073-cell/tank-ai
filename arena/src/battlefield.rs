use std::ptr::{null, null_mut};

use anyhow::{ensure, Result};
use tank_ai_arena::spectator::Frame;
use windows_sys::Win32::Foundation::{COLORREF, HWND, LPARAM, LRESULT, POINT, RECT, WPARAM};
use windows_sys::Win32::Graphics::Gdi::*;
use windows_sys::Win32::System::LibraryLoader::GetModuleHandleW;
use windows_sys::Win32::UI::WindowsAndMessaging::*;

const CLASS: &str = "TankArenaBattlefield";
const BLUE: COLORREF = rgb(73, 199, 255);
const AMBER: COLORREF = rgb(255, 168, 67);
const COLORS: [COLORREF; 10] = [
    BLUE, AMBER, rgb(120, 226, 141), rgb(233, 120, 247), rgb(243, 218, 106),
    rgb(255, 111, 127), rgb(110, 233, 225), rgb(173, 177, 255),
    rgb(195, 242, 127), rgb(250, 164, 186),
];

pub fn create(parent: HWND, [x, y, width, height]: [i32; 4]) -> Result<HWND> {
    let class: Vec<_> = CLASS.encode_utf16().chain([0]).collect();
    unsafe {
        let instance = GetModuleHandleW(null());
        let definition = WNDCLASSW {
            lpfnWndProc: Some(window_proc),
            hInstance: instance,
            hCursor: LoadCursorW(null_mut(), IDC_ARROW),
            lpszClassName: class.as_ptr(),
            ..Default::default()
        };
        ensure!(RegisterClassW(&definition) != 0, "register battlefield window");
        let window = CreateWindowExW(
            0, class.as_ptr(), null(), WS_CHILD | WS_VISIBLE, x, y, width, height,
            parent, null_mut(), instance, null(),
        );
        ensure!(!window.is_null(), "create battlefield window");
        Ok(window)
    }
}

pub fn show(window: HWND, frame: Option<Frame>) {
    unsafe {
        let next = frame.map(|frame| Box::into_raw(Box::new(frame)) as isize).unwrap_or(0);
        let old = SetWindowLongPtrW(window, GWLP_USERDATA, next) as *mut Frame;
        if !old.is_null() {
            drop(Box::from_raw(old));
        }
        InvalidateRect(window, null(), 0);
    }
}

unsafe extern "system" fn window_proc(window: HWND, message: u32, w: WPARAM, l: LPARAM) -> LRESULT {
    unsafe {
        match message {
            WM_ERASEBKGND => return 1,
            WM_PAINT => {
                let mut paint = PAINTSTRUCT::default();
                let dc = BeginPaint(window, &mut paint);
                render(window, dc);
                EndPaint(window, &paint);
                return 0;
            }
            WM_PRINTCLIENT => {
                render(window, w as HDC);
                return 0;
            }
            WM_NCDESTROY => show(window, None),
            _ => {}
        }
        DefWindowProcW(window, message, w, l)
    }
}

unsafe fn render(window: HWND, target: HDC) {
    unsafe {
        let mut bounds = RECT::default();
        GetClientRect(window, &mut bounds);
        if target.is_null() || bounds.right <= 0 || bounds.bottom <= 0 {
            return;
        }
        let memory = CreateCompatibleDC(target);
        if memory.is_null() {
            return;
        }
        let bitmap = CreateCompatibleBitmap(target, bounds.right, bounds.bottom);
        if !bitmap.is_null() {
            let previous = SelectObject(memory, bitmap);
            let frame = (GetWindowLongPtrW(window, GWLP_USERDATA) as *const Frame).as_ref();
            draw(memory, bounds, frame);
            BitBlt(target, 0, 0, bounds.right, bounds.bottom, memory, 0, 0, SRCCOPY);
            SelectObject(memory, previous);
            DeleteObject(bitmap);
        }
        DeleteDC(memory);
    }
}

unsafe fn draw(dc: HDC, bounds: RECT, frame: Option<&Frame>) {
    unsafe {
        let brush = GetStockObject(DC_BRUSH);
        SelectObject(dc, brush);
        SelectObject(dc, GetStockObject(NULL_PEN));
        SetDCBrushColor(dc, rgb(13, 23, 32));
        FillRect(dc, &bounds, brush as HBRUSH);

        let Some(frame) = frame else {
            SetBkMode(dc, TRANSPARENT as i32);
            SetTextColor(dc, rgb(169, 185, 198));
            SelectObject(dc, GetStockObject(DEFAULT_GUI_FONT));
            let text: Vec<_> = "选择双方选手后，点击「开始比赛」".encode_utf16().collect();
            let mut area = bounds;
            DrawTextW(dc, text.as_ptr(), text.len() as i32, &mut area,
                DT_CENTER | DT_VCENTER | DT_SINGLELINE);
            return;
        };

        let zoom = ((bounds.right as f64 - 48.0) / frame.width)
            .min((bounds.bottom as f64 - 48.0) / frame.height);
        let left = (bounds.right as f64 - frame.width * zoom) / 2.0;
        let top = (bounds.bottom as f64 - frame.height * zoom) / 2.0;
        let point = |x: f64, y: f64| POINT {
            x: (left + x * zoom).round() as i32,
            y: (top + y * zoom).round() as i32,
        };
        let rect = |x0, y0, x1, y1, color| {
            let a = point(x0, y0);
            let b = point(x1, y1);
            SetDCBrushColor(dc, color);
            Rectangle(dc, a.x, a.y, b.x.max(a.x + 1), b.y.max(a.y + 1));
        };
        let circle = |x, y, radius: f64, color| {
            let p = point(x, y);
            let r = (radius * zoom).round().max(1.0) as i32;
            SetDCBrushColor(dc, color);
            Ellipse(dc, p.x - r, p.y - r, p.x + r + 1, p.y + r + 1);
        };
        let side_color = |seat: usize| COLORS[if frame.swapped { 1 - seat } else { seat }];

        rect(0.0, 0.0, frame.width, frame.height, rgb(24, 38, 48));
        for row in 0..(frame.height / frame.cell).round() as usize {
            for col in 0..(frame.width / frame.cell).round() as usize {
                let x = col as f64 * frame.cell;
                let y = row as f64 * frame.cell;
                if (row + col) % 2 == 0 {
                    rect(x, y, x + frame.cell, y + frame.cell, rgb(27, 43, 54));
                }
            }
        }
        let wall_t = frame.wall_half_t;
        for &[x0, y0, x1, y1] in &frame.walls {
            rect(x0.min(x1) - wall_t, y0.min(y1) - wall_t,
                x0.max(x1) + wall_t, y0.max(y1) + wall_t, rgb(88, 110, 125));
        }

        for (seat, tank) in frame.tanks.iter().enumerate() {
            let (sin, cos) = tank.rotation.to_radians().sin_cos();
            let at = |x: f64, y: f64| point(
                tank.x + tank.size * (x * cos - y * sin),
                tank.y + tank.size * (x * sin + y * cos),
            );
            let part = |x0, y0, x1, y1, color| {
                let corners = [at(x0, y0), at(x1, y0), at(x1, y1), at(x0, y1)];
                SetDCBrushColor(dc, color);
                Polygon(dc, corners.as_ptr(), corners.len() as i32);
            };
            let color = if tank.alive { side_color(seat) } else { rgb(90, 100, 104) };
            part(-38.0, -40.5, -23.0, 40.5, rgb(10, 17, 24));
            part(23.0, -40.5, 38.0, 40.5, rgb(10, 17, 24));
            part(-30.5, -40.5, 30.5, 40.5, color);
            part(-8.5, -55.0, 8.5, 0.0, color);
            circle(tank.x, tank.y, tank.size * 22.0, rgb(22, 42, 53));
            if tank.alive {
                circle(tank.x, tank.y, tank.size * 12.0, color);
            }
            if frame.free_for_all {
                let label: Vec<_> = (seat + 1).to_string().encode_utf16().collect();
                let p = point(tank.x, tank.y + tank.size * 55.0);
                SetBkMode(dc, TRANSPARENT as i32);
                SetTextColor(dc, color);
                SelectObject(dc, GetStockObject(DEFAULT_GUI_FONT));
                TextOutW(dc, p.x - (label.len() as i32 * 3), p.y, label.as_ptr(), label.len() as i32);
            }
        }

        for bullet in &frame.bullets {
            circle(bullet.x, bullet.y, frame.cell * 0.07, side_color(bullet.owner));
            if bullet.bounced {
                circle(bullet.x, bullet.y, frame.cell * 0.032, rgb(255, 244, 207));
            }
        }
    }
}

const fn rgb(r: u8, g: u8, b: u8) -> COLORREF {
    (r as u32) | ((g as u32) << 8) | ((b as u32) << 16)
}

use std::ptr::{null, null_mut};
use std::time::{Duration, Instant};

use anyhow::{ensure, Result};
use tank_ai_arena::spectator::Frame;
use windows_sys::Win32::Foundation::{COLORREF, HWND, LPARAM, LRESULT, RECT, SIZE, WPARAM};
use windows_sys::Win32::Graphics::{Gdi::*, GdiPlus::*};
use windows_sys::Win32::System::LibraryLoader::GetModuleHandleW;
use windows_sys::Win32::UI::WindowsAndMessaging::*;

const CLASS: &str = "TankArenaBattlefield";
const PAPER: u32 = 0xEAEAEA;
const WALL: u32 = 0x2B2B2B;
const BLACK: u32 = 0x000000;
const WHITE: u32 = 0xFFFFFF;
const CELL: f32 = 80.0;
const SCORE_HEIGHT: i32 = 40;
const EFFECT_DURATION: Duration = Duration::from_millis(500);
const COLORS: [u32; 10] = [
    0x4F87C7, 0xDC7C38, 0x599360, 0x9269B5, 0xD5AE4F,
    0xCA5F63, 0x489C98, 0x766BAE, 0x96A749, 0xC87A9E,
];

pub const BACKGROUND: COLORREF = colorref(PAPER);

pub struct GdiPlus(usize);

impl GdiPlus {
    pub fn start() -> Result<Self> {
        let mut token = 0;
        let input = GdiplusStartupInput { GdiplusVersion: 1, ..Default::default() };
        let status = unsafe { GdiplusStartup(&mut token, &input, null_mut()) };
        ensure!(status == 0, "initialize vector renderer ({status})");
        std::result::Result::Ok(Self(token))
    }
}

impl Drop for GdiPlus {
    fn drop(&mut self) {
        unsafe { GdiplusShutdown(self.0) };
    }
}

struct Player {
    name: Vec<u16>,
    score: u32,
}

struct Burst {
    x: f64,
    y: f64,
    player: usize,
    seed: u32,
    started: Instant,
}

#[derive(Default)]
struct Scene {
    frame: Option<Frame>,
    players: Vec<Player>,
    bursts: Vec<Burst>,
}

pub fn create(parent: HWND) -> Result<HWND> {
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
            0, class.as_ptr(), null(), WS_CHILD | WS_VISIBLE, 0, 0, 0, 0,
            parent, null_mut(), instance, null(),
        );
        ensure!(!window.is_null(), "create battlefield window");
        std::result::Result::Ok(window)
    }
}

pub fn roster(window: HWND, names: impl IntoIterator<Item = String>) {
    unsafe {
        if let Some(scene) = state(window) {
            scene.frame = None;
            scene.bursts.clear();
            scene.players = names.into_iter().map(|name| Player {
                name: name.encode_utf16().collect(),
                score: 0,
            }).collect();
            InvalidateRect(window, null(), 0);
        }
    }
}

pub fn scores(window: HWND, points: &[u32]) {
    unsafe {
        if let Some(scene) = state(window) {
            for (player, &score) in scene.players.iter_mut().zip(points) {
                player.score = score;
            }
            InvalidateRect(window, null(), 0);
        }
    }
}

pub fn show(window: HWND, frame: Frame) {
    unsafe {
        if let Some(scene) = state(window) {
            if let Some(previous) = scene.frame.as_ref().filter(|prev| prev.game == frame.game) {
                let now = Instant::now();
                for (seat, (before, after)) in previous.tanks.iter().zip(&frame.tanks).enumerate() {
                    if before.alive && !after.alive {
                        scene.bursts.push(Burst {
                            x: after.x,
                            y: after.y,
                            player: player_index(&frame, seat),
                            seed: frame.tick.wrapping_mul(17).wrapping_add(seat as u32),
                            started: now,
                        });
                    }
                }
            } else {
                scene.bursts.clear();
            }
            scene.frame = Some(frame);
            InvalidateRect(window, null(), 0);
        }
    }
}

pub fn animate(window: HWND) {
    unsafe {
        if let Some(scene) = state(window).filter(|scene| !scene.bursts.is_empty()) {
            scene.bursts.retain(|burst| burst.started.elapsed() < EFFECT_DURATION);
            InvalidateRect(window, null(), 0);
        }
    }
}

unsafe fn state<'a>(window: HWND) -> Option<&'a mut Scene> {
    unsafe { (GetWindowLongPtrW(window, GWLP_USERDATA) as *mut Scene).as_mut() }
}

unsafe extern "system" fn window_proc(window: HWND, message: u32, w: WPARAM, l: LPARAM) -> LRESULT {
    unsafe {
        match message {
            WM_CREATE => {
                SetWindowLongPtrW(window, GWLP_USERDATA, Box::into_raw(Box::new(Scene::default())) as isize);
                return 0;
            }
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
            WM_NCDESTROY => {
                let scene = SetWindowLongPtrW(window, GWLP_USERDATA, 0) as *mut Scene;
                if !scene.is_null() {
                    drop(Box::from_raw(scene));
                }
            }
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
            if let Some(scene) = state(window) {
                draw(memory, bounds, scene);
            }
            BitBlt(target, 0, 0, bounds.right, bounds.bottom, memory, 0, 0, SRCCOPY);
            SelectObject(memory, previous);
            DeleteObject(bitmap);
        }
        DeleteDC(memory);
    }
}

unsafe fn draw(dc: HDC, bounds: RECT, scene: &Scene) {
    unsafe {
        let background = GetStockObject(DC_BRUSH) as HBRUSH;
        SetDCBrushColor(dc, BACKGROUND);
        FillRect(dc, &bounds, background);

        let Some(paint) = Paint::new(dc) else { return; };
        let mut labels = Vec::new();
        if let Some(frame) = &scene.frame {
            let map_height = (bounds.bottom - SCORE_HEIGHT - 34).max(1) as f32;
            let map_width = (bounds.right - 32).max(1) as f32;
            let scale = (map_width / frame.width as f32)
                .min(map_height / frame.height as f32)
                .min(CELL / frame.cell as f32);
            let size = scale * frame.cell as f32 / CELL;
            let left = (bounds.right as f32 - frame.width as f32 * scale) / 2.0;
            let top = 20.0 + (map_height - frame.height as f32 * scale) / 2.0;
            let at = |x: f64, y: f64| [left + x as f32 * scale, top + y as f32 * scale];

            paint.pen(WALL, 5.0);
            GdipSetPenStartCap(paint.pen, LineCapSquare);
            GdipSetPenEndCap(paint.pen, LineCapSquare);
            for &[x0, y0, x1, y1] in &frame.walls {
                let [x0, y0] = at(x0, y0);
                let [x1, y1] = at(x1, y1);
                GdipDrawLine(paint.graphics, paint.pen, x0, y0, x1, y1);
            }

            for (seat, tank) in frame.tanks.iter().enumerate().filter(|(_, tank)| tank.alive) {
                let player = player_index(frame, seat);
                let [x, y] = at(tank.x, tank.y);
                paint.tank(x, y, tank.rotation as f32, size, COLORS[player]);
                let label_y = y - (23.0 * size).ceil() - 10.0;
                let name = scene.players.get(player).map(|p| p.name.clone())
                    .unwrap_or_else(|| (player + 1).to_string().encode_utf16().collect());
                labels.push((x, label_y, name));
            }

            for bullet in &frame.bullets {
                let [x, y] = at(bullet.x, bullet.y);
                paint.circle(x, y, 3.5, argb(BLACK), false);
            }

            for burst in &scene.bursts {
                let age = burst.started.elapsed().as_secs_f32() / EFFECT_DURATION.as_secs_f32();
                if age >= 1.0 { continue; }
                let [x, y] = at(burst.x, burst.y);
                let alpha = ((1.0 - age) * 255.0).round() as u32;
                for i in 0..18 {
                    let angle = (i as f32 / 18.0 + burst.seed as f32 * 0.037) * std::f32::consts::TAU;
                    let speed = 20.0 + (i * 13 % 29) as f32;
                    let distance = 4.0 + speed * (1.0 - (1.0 - age).powi(2));
                    let (sin, cos) = angle.sin_cos();
                    let x = x + distance * cos;
                    let y = y + distance * sin;
                    let r = 1.1 + (i % 3) as f32 * 0.45;
                    let color = (alpha << 24) | if i % 4 == 0 { WALL } else { COLORS[burst.player] };
                    if i % 2 == 0 {
                        paint.circle(x, y, r, color, false);
                    } else {
                        paint.rect(x - r, y - r, r * 2.0, r * 2.0, color, false);
                    }
                }
            }
        }

        let count = scene.players.len().max(1);
        let slot = ((bounds.right - 24) / count as i32).min(168).max(30);
        let first = (bounds.right - slot * count as i32) / 2;
        for (index, _) in scene.players.iter().enumerate() {
            let x = (first + slot * index as i32 + 3) as f32;
            let y = (bounds.bottom - 24) as f32;
            paint.pen(BLACK, 0.75);
            paint.rect(x - 1.0, y, 3.0, 9.0, argb(WALL), false);
            paint.rect(x + 7.0, y, 3.0, 9.0, argb(WALL), false);
            paint.rect(x + 1.0, y, 7.0, 9.0, argb(COLORS[index]), true);
            paint.rect(x + 3.25, y - 2.0, 2.5, 4.0, argb(COLORS[index]), true);
        }
        // Finish GDI+ drawing before writing native, fallback-aware font glyphs.
        drop(paint);

        let face: Vec<_> = "Segoe UI".encode_utf16().chain([0]).collect();
        let make_font = |height: i32, weight: i32| CreateFontW(
            -height, 0, 0, 0, weight, 0, 0, 0,
            DEFAULT_CHARSET as u32, 0, 0, ANTIALIASED_QUALITY as u32, 0, face.as_ptr(),
        );
        let font = make_font(13, 700);
        let bound_font = if font.is_null() { GetStockObject(DEFAULT_GUI_FONT) } else { font };
        let previous_font = SelectObject(dc, bound_font);
        SetBkMode(dc, TRANSPARENT as i32);
        for (x, y, name) in labels {
            label(dc, bounds.right, x, y, &name);
        }
        SetTextColor(dc, colorref(BLACK));
        if scene.frame.is_none() {
            let text: Vec<_> = "在设置中选择选手，再开始比赛".encode_utf16().collect();
            let mut area = bounds;
            DrawTextW(dc, text.as_ptr(), text.len() as i32, &mut area,
                DT_CENTER | DT_VCENTER | DT_SINGLELINE | DT_NOPREFIX);
        }

        let score_font = make_font(12, 500);
        if !score_font.is_null() { SelectObject(dc, score_font); }
        for (index, player) in scene.players.iter().enumerate() {
            let x = first + slot * index as i32;
            let score: Vec<_> = player.score.to_string().encode_utf16().collect();
            let score_left = x + slot - 4 - text_width(dc, &score);
            let mut name_area = RECT {
                left: x + 16, top: bounds.bottom - 34, right: score_left - 5, bottom: bounds.bottom - 6,
            };
            let name = fit_name(dc, &player.name, name_area.right - name_area.left);
            DrawTextW(dc, name.as_ptr(), name.len() as i32, &mut name_area,
                DT_LEFT | DT_VCENTER | DT_SINGLELINE | DT_NOPREFIX);
            let mut score_area = RECT { left: score_left, right: x + slot - 4, ..name_area };
            DrawTextW(dc, score.as_ptr(), score.len() as i32, &mut score_area,
                DT_RIGHT | DT_VCENTER | DT_SINGLELINE | DT_NOPREFIX);
        }
        SelectObject(dc, previous_font);
        if !score_font.is_null() { DeleteObject(score_font); }
        if !font.is_null() { DeleteObject(font); }
    }
}

unsafe fn label(dc: HDC, width: i32, x: f32, y: f32, name: &[u16]) {
    unsafe {
        let text_width = text_width(dc, name);
        let x = ((x as i32) - text_width / 2).clamp(4, (width - text_width - 4).max(4));
        let y = (y as i32).max(2);
        SetTextColor(dc, colorref(WHITE));
        for dy in -2i32..=2 {
            for dx in -2i32..=2 {
                if dx * dx + dy * dy <= 5 {
                    TextOutW(dc, x + dx, y + dy, name.as_ptr(), name.len() as i32);
                }
            }
        }
        SetTextColor(dc, colorref(BLACK));
        TextOutW(dc, x, y, name.as_ptr(), name.len() as i32);
    }
}

fn text_width(dc: HDC, text: &[u16]) -> i32 {
    let mut size = SIZE::default();
    unsafe { GetTextExtentPoint32W(dc, text.as_ptr(), text.len() as i32, &mut size); }
    size.cx
}

fn fit_name(dc: HDC, name: &[u16], width: i32) -> Vec<u16> {
    if text_width(dc, name) <= width {
        return name.to_vec();
    }
    let name: Vec<_> = String::from_utf16_lossy(name).chars().collect();
    for kept in (1..name.len()).rev() {
        let tail = (kept / 2).max(1);
        let compact: String = name[..kept - tail].iter().copied().chain(['…'])
            .chain(name[name.len() - tail..].iter().copied()).collect();
        let compact: Vec<_> = compact.encode_utf16().collect();
        if text_width(dc, &compact) <= width {
            return compact;
        }
    }
    vec![0x2026]
}

struct Paint {
    graphics: *mut GpGraphics,
    brush: *mut GpSolidFill,
    pen: *mut GpPen,
}

impl Paint {
    unsafe fn new(dc: HDC) -> Option<Self> {
        unsafe {
            let mut paint = Self { graphics: null_mut(), brush: null_mut(), pen: null_mut() };
            if GdipCreateFromHDC(dc, &mut paint.graphics) != 0
                || GdipCreateSolidFill(argb(BLACK), &mut paint.brush) != 0
                || GdipCreatePen1(argb(BLACK), 1.5, UnitPixel, &mut paint.pen) != 0
            {
                return None;
            }
            GdipSetSmoothingMode(paint.graphics, SmoothingModeAntiAlias);
            Some(paint)
        }
    }

    fn pen(&self, color: u32, width: f32) {
        unsafe {
            GdipSetPenColor(self.pen, argb(color));
            GdipSetPenWidth(self.pen, width);
        }
    }

    fn circle(&self, x: f32, y: f32, r: f32, color: u32, outline: bool) {
        unsafe {
            GdipSetSolidFillColor(self.brush, color);
            GdipFillEllipse(self.graphics, self.brush.cast(), x - r, y - r, 2.0 * r, 2.0 * r);
            if outline { GdipDrawEllipse(self.graphics, self.pen, x - r, y - r, 2.0 * r, 2.0 * r); }
        }
    }

    fn rect(&self, x: f32, y: f32, w: f32, h: f32, color: u32, outline: bool) {
        unsafe {
            GdipSetSolidFillColor(self.brush, color);
            GdipFillRectangle(self.graphics, self.brush.cast(), x, y, w, h);
            if outline { GdipDrawRectangle(self.graphics, self.pen, x, y, w, h); }
        }
    }

    fn tank(&self, x: f32, y: f32, rotation: f32, size: f32, color: u32) {
        unsafe {
            let mut saved = 0;
            GdipSaveGraphics(self.graphics, &mut saved);
            GdipTranslateWorldTransform(self.graphics, x, y, MatrixOrderPrepend);
            GdipRotateWorldTransform(self.graphics, rotation, MatrixOrderPrepend);
            GdipScaleWorldTransform(self.graphics, size, size, MatrixOrderPrepend);
            self.pen(BLACK, 1.5 / size.max(0.5));

            self.rect(-14.5, -12.5, 5.0, 25.0, argb(WALL), false);
            self.rect(9.5, -12.5, 5.0, 25.0, argb(WALL), false);
            let mut path = null_mut();
            if GdipCreatePath(FillModeAlternate, &mut path) == 0 {
                GdipAddPathArc(path, -11.0, -13.5, 7.0, 7.0, 180.0, 90.0);
                GdipAddPathArc(path, 4.0, -13.5, 7.0, 7.0, 270.0, 90.0);
                GdipAddPathArc(path, 4.0, 6.5, 7.0, 7.0, 0.0, 90.0);
                GdipAddPathArc(path, -11.0, 6.5, 7.0, 7.0, 90.0, 90.0);
                GdipClosePathFigure(path);
                GdipSetSolidFillColor(self.brush, argb(color));
                GdipFillPath(self.graphics, self.brush.cast(), path);
                GdipDrawPath(self.graphics, self.pen, path);
                GdipDeletePath(path);
            }
            self.rect(-2.0, -19.0, 4.0, 16.5, argb(color), true);
            self.circle(0.0, 0.0, 6.0, argb(color), true);
            GdipRestoreGraphics(self.graphics, saved);
        }
    }
}

impl Drop for Paint {
    fn drop(&mut self) {
        unsafe {
            if !self.pen.is_null() { GdipDeletePen(self.pen); }
            if !self.brush.is_null() { GdipDeleteBrush(self.brush.cast()); }
            if !self.graphics.is_null() { GdipDeleteGraphics(self.graphics); }
        }
    }
}

fn player_index(frame: &Frame, seat: usize) -> usize {
    if frame.swapped { 1 - seat } else { seat }
}

const fn argb(rgb: u32) -> u32 {
    0xFF000000 | rgb
}

const fn colorref(rgb: u32) -> COLORREF {
    ((rgb >> 16) & 0xFF) | (rgb & 0xFF00) | ((rgb & 0xFF) << 16)
}

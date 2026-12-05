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
const EFFECT_DURATION: Duration = Duration::from_millis(700);
const RECOIL_DURATION: Duration = Duration::from_millis(100);
const OUTLINE: u32 = 0x222222;
pub(crate) const COLORS: [u32; 10] = [
    0x397FDB, 0xDE7C29, 0x44A05A, 0x925AC7, 0xDBAA32, 0xD9575B, 0x279E9A, 0x7368CA, 0x88A939,
    0xD5679A,
];

pub const BACKGROUND: COLORREF = colorref(PAPER);

pub struct GdiPlus(usize);

impl GdiPlus {
    pub fn start() -> Result<Self> {
        let mut token = 0;
        let input = GdiplusStartupInput {
            GdiplusVersion: 1,
            ..Default::default()
        };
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

#[derive(Clone, Copy, Default)]
struct TankMotion {
    distance: f32,
    fired_at: Option<Instant>,
}

impl TankMotion {
    fn muzzle_age(self, now: Instant) -> f32 {
        self.fired_at.map_or(1.0, |fired| {
            (now.duration_since(fired).as_secs_f32() / RECOIL_DURATION.as_secs_f32()).min(1.0)
        })
    }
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
    motion: Vec<TankMotion>,
}

impl Scene {
    fn roster(&mut self, names: impl IntoIterator<Item = String>) {
        self.frame = None;
        self.bursts.clear();
        self.motion.clear();
        self.players = names
            .into_iter()
            .map(|name| Player {
                name: name.encode_utf16().collect(),
                score: 0,
            })
            .collect();
    }

    fn show(&mut self, frame: Frame, now: Instant) {
        self.bursts
            .retain(|burst| now.duration_since(burst.started) < EFFECT_DURATION);
        if let Some(previous) = self.frame.as_ref().filter(|prev| prev.game == frame.game) {
            self.motion.resize(frame.tanks.len(), TankMotion::default());
            for (seat, (before, after)) in previous.tanks.iter().zip(&frame.tanks).enumerate() {
                if before.alive && !after.alive {
                    self.bursts.push(Burst {
                        x: after.x,
                        y: after.y,
                        player: player_index(&frame, seat),
                        seed: frame.tick.wrapping_mul(17).wrapping_add(seat as u32),
                        started: now,
                    });
                } else if before.alive && after.alive {
                    let angle = (after.rotation - 90.0).to_radians();
                    let dx = after.x - before.x;
                    let dy = after.y - before.y;
                    self.motion[seat].distance += (dx * angle.cos() + dy * angle.sin()) as f32;
                }
            }
            for shot in &frame.bullets {
                if !previous.bullets.iter().any(|old| old.id == shot.id) {
                    if let Some(motion) = self.motion.get_mut(shot.owner) {
                        motion.fired_at = Some(now);
                    }
                }
            }
        } else {
            self.bursts.clear();
            self.motion = vec![TankMotion::default(); frame.tanks.len()];
        }
        self.frame = Some(frame);
    }
}

/// An offscreen copy of the battlefield, driven by the replay's engine clock.
pub struct Capture {
    dc: HDC,
    bitmap: HBITMAP,
    previous: HGDIOBJ,
    pixels: *mut u8,
    bounds: RECT,
    scene: Scene,
    start: Instant,
}

impl Capture {
    pub fn new(width: i32, height: i32, names: impl IntoIterator<Item = String>) -> Result<Self> {
        unsafe {
            let dc = CreateCompatibleDC(null_mut());
            ensure!(!dc.is_null(), "无法创建视频画布");
            let mut capture = Self {
                dc,
                bitmap: null_mut(),
                previous: null_mut(),
                pixels: null_mut(),
                bounds: RECT {
                    left: 0,
                    top: 0,
                    right: width,
                    bottom: height,
                },
                scene: Scene::default(),
                start: Instant::now(),
            };
            let mut info = BITMAPINFO::default();
            info.bmiHeader = BITMAPINFOHEADER {
                biSize: std::mem::size_of::<BITMAPINFOHEADER>() as u32,
                biWidth: width,
                biHeight: height,
                biPlanes: 1,
                biBitCount: 32,
                biCompression: BI_RGB,
                ..Default::default()
            };
            let mut pixels = null_mut();
            capture.bitmap =
                CreateDIBSection(dc, &info, DIB_RGB_COLORS, &mut pixels, null_mut(), 0);
            ensure!(
                !capture.bitmap.is_null() && !pixels.is_null(),
                "无法分配视频画布"
            );
            capture.pixels = pixels.cast();
            capture.previous = SelectObject(dc, capture.bitmap);
            ensure!(!capture.previous.is_null(), "无法选择视频画布");
            capture.scene.roster(names);
            Result::Ok(capture)
        }
    }

    pub fn frame(&mut self, frame: Frame) -> &[u8] {
        let now = self.at_tick(frame.tick);
        self.scene.show(frame, now);
        self.pixels(now)
    }

    pub fn finish(&mut self, winner: Option<usize>, tick: u32) -> &[u8] {
        if let Some(player) = winner.and_then(|seat| self.scene.players.get_mut(seat)) {
            player.score = 1;
        }
        self.pixels(self.at_tick(tick))
    }

    fn at_tick(&self, tick: u32) -> Instant {
        self.start + Duration::from_secs_f64(tick as f64 / tank_ai_arena::protocol::TICK_HZ as f64)
    }

    fn pixels(&mut self, now: Instant) -> &[u8] {
        unsafe {
            draw(self.dc, self.bounds, &self.scene, now);
            GdiFlush();
            let length = self.bounds.right as usize * self.bounds.bottom as usize * 4;
            std::slice::from_raw_parts(self.pixels, length)
        }
    }
}

impl Drop for Capture {
    fn drop(&mut self) {
        unsafe {
            if !self.previous.is_null() {
                SelectObject(self.dc, self.previous);
            }
            if !self.bitmap.is_null() {
                DeleteObject(self.bitmap);
            }
            DeleteDC(self.dc);
        }
    }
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
        ensure!(
            RegisterClassW(&definition) != 0,
            "register battlefield window"
        );
        let window = CreateWindowExW(
            0,
            class.as_ptr(),
            null(),
            WS_CHILD | WS_VISIBLE,
            0,
            0,
            0,
            0,
            parent,
            null_mut(),
            instance,
            null(),
        );
        ensure!(!window.is_null(), "create battlefield window");
        std::result::Result::Ok(window)
    }
}

pub fn roster(window: HWND, names: impl IntoIterator<Item = String>) {
    unsafe {
        if let Some(scene) = state(window) {
            scene.roster(names);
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
            scene.show(frame, Instant::now());
            InvalidateRect(window, null(), 0);
        }
    }
}

pub fn animate(window: HWND) {
    unsafe {
        if let Some(scene) = state(window) {
            let needs_paint =
                !scene.bursts.is_empty() || scene.motion.iter().any(|tank| tank.fired_at.is_some());
            if needs_paint {
                scene
                    .bursts
                    .retain(|burst| burst.started.elapsed() < EFFECT_DURATION);
                for tank in &mut scene.motion {
                    if tank
                        .fired_at
                        .is_some_and(|fired| fired.elapsed() >= RECOIL_DURATION)
                    {
                        tank.fired_at = None;
                    }
                }
                InvalidateRect(window, null(), 0);
            }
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
                SetWindowLongPtrW(
                    window,
                    GWLP_USERDATA,
                    Box::into_raw(Box::new(Scene::default())) as isize,
                );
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
                draw(memory, bounds, scene, Instant::now());
            }
            BitBlt(
                target,
                0,
                0,
                bounds.right,
                bounds.bottom,
                memory,
                0,
                0,
                SRCCOPY,
            );
            SelectObject(memory, previous);
            DeleteObject(bitmap);
        }
        DeleteDC(memory);
    }
}

fn map_view(bounds: RECT, width: f32, height: f32, cell: f32, refined: bool) -> (f32, f32, f32) {
    let map_height = (bounds.bottom - SCORE_HEIGHT - 34).max(1) as f32;
    let map_width = (bounds.right - 32).max(1) as f32;
    let fit = (map_width / width).min(map_height / height);
    let scale = if refined { fit } else { fit.min(CELL / cell) };
    let left = (bounds.right as f32 - width * scale) / 2.0;
    let top = if refined { 17.0 } else { 20.0 } + (map_height - height * scale) / 2.0;
    (scale, left, top)
}

unsafe fn draw(dc: HDC, bounds: RECT, scene: &Scene, now: Instant) {
    unsafe {
        let background = GetStockObject(DC_BRUSH) as HBRUSH;
        SetDCBrushColor(dc, BACKGROUND);
        FillRect(dc, &bounds, background);

        let Some(paint) = Paint::new(dc) else {
            return;
        };
        let mut labels = Vec::new();
        if let Some(frame) = &scene.frame {
            let refined = frame.physics.fixed_board();
            let (scale, left, top) = map_view(
                bounds,
                frame.width as f32,
                frame.height as f32,
                frame.cell as f32,
                refined,
            );
            let size = scale * frame.cell as f32 / CELL;
            let at = |x: f64, y: f64| [left + x as f32 * scale, top + y as f32 * scale];

            paint.pen(
                WALL,
                if refined {
                    2.0 * frame.wall_half_t as f32 * scale
                } else {
                    5.0
                },
            );
            GdipSetPenStartCap(paint.pen, LineCapSquare);
            GdipSetPenEndCap(paint.pen, LineCapSquare);
            for &[x0, y0, x1, y1] in &frame.walls {
                let [x0, y0] = at(x0, y0);
                let [x1, y1] = at(x1, y1);
                GdipDrawLine(paint.graphics, paint.pen, x0, y0, x1, y1);
            }

            for (seat, tank) in frame
                .tanks
                .iter()
                .enumerate()
                .filter(|(_, tank)| tank.alive)
            {
                let player = player_index(frame, seat);
                let [x, y] = at(tank.x, tank.y);
                let motion = scene.motion[seat];
                paint.tank(
                    [x, y],
                    tank.rotation as f32,
                    size,
                    COLORS[player],
                    motion.distance,
                    motion.muzzle_age(now),
                );
                let label_y = y - (24.0 * size).ceil() - 10.0;
                let name = scene
                    .players
                    .get(player)
                    .map(|p| p.name.clone())
                    .unwrap_or_else(|| (player + 1).to_string().encode_utf16().collect());
                labels.push((x, label_y, name));
            }

            for bullet in &frame.bullets {
                let [x, y] = at(bullet.x, bullet.y);
                paint.circle(
                    x,
                    y,
                    if refined { 3.5 * scale } else { 3.5 },
                    argb(BLACK),
                    false,
                );
            }

            for burst in &scene.bursts {
                let [x, y] = at(burst.x, burst.y);
                paint.burst(
                    [x, y],
                    size,
                    burst.seed,
                    COLORS[burst.player],
                    now.duration_since(burst.started).as_secs_f32(),
                );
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
        let make_font = |height: i32, weight: i32| {
            CreateFontW(
                -height,
                0,
                0,
                0,
                weight,
                0,
                0,
                0,
                DEFAULT_CHARSET as u32,
                0,
                0,
                ANTIALIASED_QUALITY as u32,
                0,
                face.as_ptr(),
            )
        };
        let font = make_font(13, 700);
        let bound_font = if font.is_null() {
            GetStockObject(DEFAULT_GUI_FONT)
        } else {
            font
        };
        let previous_font = SelectObject(dc, bound_font);
        SetBkMode(dc, TRANSPARENT as i32);
        for (x, y, name) in labels {
            label(dc, bounds.right, x, y, &name);
        }
        SetTextColor(dc, colorref(BLACK));
        if scene.frame.is_none() {
            let text: Vec<_> = "在设置中选择选手，再开始比赛".encode_utf16().collect();
            let mut area = bounds;
            DrawTextW(
                dc,
                text.as_ptr(),
                text.len() as i32,
                &mut area,
                DT_CENTER | DT_VCENTER | DT_SINGLELINE | DT_NOPREFIX,
            );
        }

        let score_font = make_font(12, 500);
        if !score_font.is_null() {
            SelectObject(dc, score_font);
        }
        for (index, player) in scene.players.iter().enumerate() {
            let x = first + slot * index as i32;
            let score: Vec<_> = player.score.to_string().encode_utf16().collect();
            let score_left = x + slot - 4 - text_width(dc, &score);
            let mut name_area = RECT {
                left: x + 16,
                top: bounds.bottom - 34,
                right: score_left - 5,
                bottom: bounds.bottom - 6,
            };
            let name = fit_name(dc, &player.name, name_area.right - name_area.left);
            DrawTextW(
                dc,
                name.as_ptr(),
                name.len() as i32,
                &mut name_area,
                DT_LEFT | DT_VCENTER | DT_SINGLELINE | DT_NOPREFIX,
            );
            let mut score_area = RECT {
                left: score_left,
                right: x + slot - 4,
                ..name_area
            };
            DrawTextW(
                dc,
                score.as_ptr(),
                score.len() as i32,
                &mut score_area,
                DT_RIGHT | DT_VCENTER | DT_SINGLELINE | DT_NOPREFIX,
            );
        }
        SelectObject(dc, previous_font);
        if !score_font.is_null() {
            DeleteObject(score_font);
        }
        if !font.is_null() {
            DeleteObject(font);
        }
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
    unsafe {
        GetTextExtentPoint32W(dc, text.as_ptr(), text.len() as i32, &mut size);
    }
    size.cx
}

fn fit_name(dc: HDC, name: &[u16], width: i32) -> Vec<u16> {
    if text_width(dc, name) <= width {
        return name.to_vec();
    }
    let name: Vec<_> = String::from_utf16_lossy(name).chars().collect();
    for kept in (1..name.len()).rev() {
        let tail = (kept / 2).max(1);
        let compact: String = name[..kept - tail]
            .iter()
            .copied()
            .chain(['…'])
            .chain(name[name.len() - tail..].iter().copied())
            .collect();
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
            let mut paint = Self {
                graphics: null_mut(),
                brush: null_mut(),
                pen: null_mut(),
            };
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
            GdipFillEllipse(
                self.graphics,
                self.brush.cast(),
                x - r,
                y - r,
                2.0 * r,
                2.0 * r,
            );
            if outline {
                GdipDrawEllipse(self.graphics, self.pen, x - r, y - r, 2.0 * r, 2.0 * r);
            }
        }
    }

    fn rect(&self, x: f32, y: f32, w: f32, h: f32, color: u32, outline: bool) {
        unsafe {
            GdipSetSolidFillColor(self.brush, color);
            GdipFillRectangle(self.graphics, self.brush.cast(), x, y, w, h);
            if outline {
                GdipDrawRectangle(self.graphics, self.pen, x, y, w, h);
            }
        }
    }

    fn pose(&self, [x, y]: [f32; 2], rotation: f32, size: f32, draw: impl FnOnce()) {
        unsafe {
            let mut saved = 0;
            GdipSaveGraphics(self.graphics, &mut saved);
            GdipTranslateWorldTransform(self.graphics, x, y, MatrixOrderPrepend);
            GdipRotateWorldTransform(self.graphics, rotation, MatrixOrderPrepend);
            GdipScaleWorldTransform(self.graphics, size, size, MatrixOrderPrepend);
            draw();
            GdipRestoreGraphics(self.graphics, saved);
        }
    }

    fn round_rect(&self, [x, y, w, h]: [f32; 4], radius: f32, fill: u32, outline: bool) {
        unsafe {
            let mut path = null_mut();
            if GdipCreatePath(FillModeAlternate, &mut path) != 0 {
                return;
            }
            let d = radius * 2.0;
            GdipAddPathArc(path, x, y, d, d, 180.0, 90.0);
            GdipAddPathArc(path, x + w - d, y, d, d, 270.0, 90.0);
            GdipAddPathArc(path, x + w - d, y + h - d, d, d, 0.0, 90.0);
            GdipAddPathArc(path, x, y + h - d, d, d, 90.0, 90.0);
            GdipClosePathFigure(path);
            GdipSetSolidFillColor(self.brush, fill);
            GdipFillPath(self.graphics, self.brush.cast(), path);
            if outline {
                GdipDrawPath(self.graphics, self.pen, path);
            }
            GdipDeletePath(path);
        }
    }

    fn tank(
        &self,
        [x, y]: [f32; 2],
        rotation: f32,
        size: f32,
        color: u32,
        distance: f32,
        muzzle_age: f32,
    ) {
        self.pose([x + 2.0 * size, y + 2.0 * size], rotation, size, || {
            self.round_rect([-13.0, -16.0, 26.0, 32.0], 3.0, 0x1F000000, false);
        });
        self.pose([x, y], rotation, size, || {
            self.pen(OUTLINE, 1.5);
            for left in [-13.0, 7.0] {
                self.rect(left, -15.5, 6.0, 31.0, argb(0x3A3A3A), true);
                let mut y = -13.7 + (-distance).rem_euclid(5.7);
                while y <= 13.7 {
                    self.rect(left + 1.1, y, 3.8, 0.75, argb(0x909090), false);
                    y += 5.7;
                }
            }
            self.round_rect([-9.75, -16.0, 19.5, 32.0], 3.0, argb(color), true);
            self.rect(
                -5.2,
                9.5,
                10.4,
                3.0,
                argb(shade_rgb(color, 0x222222, 0.24)),
                true,
            );
            let recoil = 3.0 * (1.0 - muzzle_age).powi(3);
            self.rect(
                -2.1,
                -23.0 + recoil,
                4.2,
                23.0,
                argb(shade_rgb(color, OUTLINE, 0.46)),
                true,
            );
            self.circle(0.0, -0.5, 6.0, argb(shade_rgb(color, WHITE, 0.1)), true);
            if muzzle_age < 1.0 {
                self.circle(
                    0.0,
                    -25.0 - muzzle_age * 4.0,
                    1.4 + muzzle_age,
                    with_alpha(0xAFAFAF, 0.66 * (1.0 - muzzle_age)),
                    false,
                );
            }
        });
    }

    fn burst(&self, [x, y]: [f32; 2], scale: f32, seed: u32, color: u32, seconds: f32) {
        if seconds >= EFFECT_DURATION.as_secs_f32() {
            return;
        }

        if (0.05..0.7).contains(&seconds) {
            let progress = (seconds - 0.05) / 0.65;
            for i in 0..7 {
                let direction =
                    (i as f32 + noise(seed, 50 + i) * 0.55) * std::f32::consts::TAU / 7.0;
                let (dy, dx) = direction.sin_cos();
                let distance = (2.0 + (9.0 + noise(seed, 60 + i) * 14.0) * progress) * scale;
                let radius = (2.5 + noise(seed, 70 + i) * 2.7 + progress * 3.4) * scale;
                let gray = 0x99 + (noise(seed, 80 + i) * 51.0) as u32;
                let alpha = 0.49 * (1.0 - progress).powf(1.35) * (progress * 8.0).min(1.0);
                self.circle(
                    x + dx * distance,
                    y + dy * distance,
                    radius,
                    with_alpha(gray * 0x010101, alpha),
                    false,
                );
            }
        }

        if seconds < 0.6 {
            let steps = seconds * tank_ai_arena::protocol::TICK_HZ as f32;
            let travel = (1.0 - 0.92f32.powf(steps)) / 0.08;
            let alpha = (1.0 - ((seconds - 0.29) / 0.31).clamp(0.0, 1.0)).powi(2);
            for i in 0..14 {
                let angle = (i as f32 + 0.68 * noise(seed, i)) * std::f32::consts::TAU / 14.0;
                let (dy, dx) = angle.sin_cos();
                let distance = (2.5 + travel * (3.7 + 3.4 * noise(seed, 15 + i))) * scale;
                let origin = [x + dx * distance, y + dy * distance];
                let size = (1.1 + noise(seed, 30 + i) * 1.35) * scale;
                let spin = angle + seconds * (noise(seed, 94 + i) * 20.0 - 10.0);
                let (sin, cos) = spin.sin_cos();
                let shape = if i % 2 == 0 {
                    &[[0.95, -0.7], [0.68, 0.9], [-1.0, 0.44]][..]
                } else {
                    &[[-0.8, -0.65], [0.9, -0.5], [1.08, 0.55], [-0.6, 0.62]][..]
                };
                let points: Vec<_> = shape
                    .iter()
                    .map(|&[sx, sy]| {
                        [
                            origin[0] + (sx * cos - sy * sin) * size,
                            origin[1] + (sx * sin + sy * cos) * size,
                        ]
                    })
                    .collect();
                let fill = if i % 3 == 0 { 0x3A3A3A } else { color };
                self.polygon(&points, with_alpha(fill, alpha));
            }
        }

        if seconds < 0.08 {
            let time = seconds / 0.08;
            let alpha = 1.0 - time;
            self.circle(
                x,
                y,
                (4.0 + 7.0 * time) * scale,
                with_alpha(0xFFFBE5, 0.78 * alpha),
                false,
            );
            unsafe {
                GdipSetPenColor(self.pen, with_alpha(0xF5D879, 0.80 * alpha));
                GdipSetPenWidth(self.pen, 1.9 * scale);
            }
            self.circle(x, y, (6.0 + 16.0 * time) * scale, 0, true);
        }
    }

    fn polygon(&self, points: &[[f32; 2]], color: u32) {
        let points: Vec<_> = points.iter().map(|&[x, y]| PointF { X: x, Y: y }).collect();
        unsafe {
            GdipSetSolidFillColor(self.brush, color);
            GdipFillPolygon2(
                self.graphics,
                self.brush.cast(),
                points.as_ptr(),
                points.len() as i32,
            );
        }
    }
}

impl Drop for Paint {
    fn drop(&mut self) {
        unsafe {
            if !self.pen.is_null() {
                GdipDeletePen(self.pen);
            }
            if !self.brush.is_null() {
                GdipDeleteBrush(self.brush.cast());
            }
            if !self.graphics.is_null() {
                GdipDeleteGraphics(self.graphics);
            }
        }
    }
}

fn player_index(frame: &Frame, seat: usize) -> usize {
    if frame.swapped {
        1 - seat
    } else {
        seat
    }
}

const fn argb(rgb: u32) -> u32 {
    0xFF000000 | rgb
}

fn with_alpha(rgb: u32, alpha: f32) -> u32 {
    rgb | ((alpha.clamp(0.0, 1.0) * 255.0).round() as u32) << 24
}

fn shade_rgb(from: u32, to: u32, ratio: f32) -> u32 {
    [0, 8, 16]
        .into_iter()
        .map(|shift| {
            let (a, b) = (
                ((from >> shift) & 255u32) as f32,
                ((to >> shift) & 255u32) as f32,
            );
            (((1.0 - ratio) * a + ratio * b).round() as u32) << shift
        })
        .fold(0, |rgb, channel| rgb | channel)
}

fn noise(seed: u32, index: u32) -> f32 {
    let mut bits = seed.wrapping_add(index.wrapping_mul(0x9E3779B9));
    bits = (bits ^ (bits >> 16)).wrapping_mul(0x7FEB352D);
    bits = (bits ^ (bits >> 15)).wrapping_mul(0x846CA68B);
    ((bits ^ (bits >> 16)) >> 8) as f32 / 16_777_216.0
}

const fn colorref(rgb: u32) -> COLORREF {
    ((rgb >> 16) & 0xFF) | (rgb & 0xFF00) | ((rgb & 0xFF) << 16)
}

#[cfg(test)]
mod tests {
    use super::*;
    use tank_ai::Physics;
    use tank_ai_arena::spectator::{Bullet, Tank};

    #[test]
    fn refined_view_centers_a_fixed_ratio_at_any_window_size() {
        for (w, h) in [(420, 820), (1180, 540), (1450, 1100)] {
            let rect = RECT {
                left: 0,
                top: 0,
                right: w,
                bottom: h,
            };
            let (scale, left, top) = map_view(rect, 960.0, 720.0, 80.0, true);
            assert!((left + 480.0 * scale - w as f32 / 2.0).abs() < 0.001);
            assert!((top + 360.0 * scale - (h - SCORE_HEIGHT) as f32 / 2.0).abs() < 0.001);
        }
    }

    #[test]
    fn visual_events_follow_movement_shots_and_elimination() {
        let clock = Instant::now();
        let frame = |tick, x, alive, fired| Frame {
            game: 1,
            swapped: false,
            free_for_all: true,
            physics: Physics::Compatible,
            tick,
            width: 960.0,
            height: 720.0,
            cell: 80.0,
            wall_half_t: 2.5,
            walls: Vec::new(),
            tanks: vec![Tank {
                x,
                y: 15.0,
                rotation: 90.0,
                size: 0.43,
                alive,
            }],
            bullets: if fired {
                vec![Bullet {
                    id: 1,
                    x: 50.0,
                    y: 15.0,
                    owner: 0,
                    bounced: false,
                }]
            } else {
                Vec::new()
            },
        };
        let mut scene = Scene::default();
        scene.show(frame(0, 20.0, true, false), clock);
        scene.show(
            frame(1, 25.0, true, true),
            clock + Duration::from_millis(40),
        );
        assert!((scene.motion[0].distance - 5.0).abs() < f32::EPSILON);
        assert_eq!(
            scene.motion[0].muzzle_age(clock + Duration::from_millis(40)),
            0.0
        );
        scene.show(
            frame(2, 26.0, false, true),
            clock + Duration::from_millis(80),
        );
        assert_eq!(scene.bursts.len(), 1);
        assert_eq!(scene.bursts[0].x, 26.0);
        assert!(scene.motion[0].muzzle_age(clock + Duration::from_millis(80)) > 0.0);
        scene.show(
            frame(22, 26.0, false, true),
            clock + Duration::from_millis(880),
        );
        assert!(scene.bursts.is_empty());
        assert_eq!(
            scene.motion[0].muzzle_age(clock + Duration::from_millis(880)),
            1.0
        );
    }
}

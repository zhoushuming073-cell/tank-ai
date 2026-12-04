use std::ffi::OsString;
use std::os::windows::ffi::OsStringExt;
use std::path::PathBuf;
use std::ptr::{null, null_mut};
use std::sync::mpsc::{self, Receiver, Sender};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use anyhow::{ensure, Context, Result};
use windows_sys::Win32::Foundation::{HWND, LPARAM, LRESULT, RECT, WPARAM};
use windows_sys::Win32::Graphics::Gdi::{FillRect, GetStockObject, SetBkColor, SetDCBrushColor, DC_BRUSH, DEFAULT_GUI_FONT, HBRUSH, HDC};
use windows_sys::Win32::System::LibraryLoader::GetModuleHandleW;
use windows_sys::Win32::UI::Controls::Dialogs::*;
use windows_sys::Win32::UI::WindowsAndMessaging::*;

use crate::battlefield;
use tank_ai_arena::melee;
use tank_ai_arena::package::{Catalog, Import, Plugin, Store};
use tank_ai_arena::protocol::{TICK_HZ, VERSION};
use tank_ai_arena::series::{self, SeriesResult, Settings, DEFAULT_BUDGET_MS};

use tank_ai_arena::spectator::Frame;

const IMPORT: usize = 101;
const START: usize = 102;
const DEFAULT_A: usize = 103;
const OPEN: usize = 104;
const SEAT_A: usize = 105;
const SEAT_B: usize = 106;
const WATCH_STATUS: usize = 107;
const MODE: usize = 108;
const ROSTER: usize = 109;
const SETUP: usize = 110;
const TIMER: usize = 1;

enum Event {
    Imported(Result<(Import, Plugin)>),
    Progress(u32, u32, [u32; 2]),
    Finished(Result<SeriesResult>),
    MeleeFinished(Result<melee::Report>),
}

struct Ui {
    window: HWND,
    setup: HWND,
    panel_open: bool,
    panel_labels: [HWND; 3],
    data: PathBuf,
    store: Store,
    catalog: Catalog,
    seats: [HWND; 2],
    seat_labels: [HWND; 2],
    mode: HWND,
    roster: HWND,
    count_label: HWND,
    seed: HWND,
    count: HWND,
    budget: HWND,
    status: HWND,
    details: HWND,
    field: HWND,
    watch_status: HWND,
    latest_frame: Arc<Mutex<Option<Frame>>>,
    results: HWND,
    import: HWND,
    start: HWND,
    default_a: HWND,
    open: HWND,
    busy: bool,
    report: Option<PathBuf>,
    messages: Receiver<Event>,
    sender: Sender<Event>,
}

pub fn run() -> Result<()> {
    let _graphics = battlefield::GdiPlus::start()?;
    unsafe {
        let instance = GetModuleHandleW(null());
        let class = wide("TankAIArena");
        let definition = WNDCLASSW {
            lpfnWndProc: Some(window_proc),
            hInstance: instance,
            hCursor: LoadCursorW(null_mut(), IDC_ARROW),
            lpszClassName: class.as_ptr(),
            ..Default::default()
        };
        ensure!(
            RegisterClassW(&definition) != 0,
            "register window: {}",
            std::io::Error::last_os_error()
        );
        let mut work = RECT::default();
        SystemParametersInfoW(SPI_GETWORKAREA, 0, (&mut work as *mut RECT).cast(), 0);
        let width = (work.right - work.left).clamp(820, 1180);
        let height = (work.bottom - work.top).clamp(520, 880);
        let window = CreateWindowExW(
            0,
            class.as_ptr(),
            wide("Tank AI Arena").as_ptr(),
            WS_OVERLAPPEDWINDOW | WS_CLIPCHILDREN,
            CW_USEDEFAULT,
            CW_USEDEFAULT,
            width,
            height,
            null_mut(),
            null_mut(),
            instance,
            null(),
        );
        ensure!(
            !window.is_null(),
            "open window: {}",
            std::io::Error::last_os_error()
        );
        ShowWindow(window, SW_SHOWDEFAULT);
        let mut message = MSG::default();
        loop {
            match GetMessageW(&mut message, null_mut(), 0, 0) {
                -1 => return Err(std::io::Error::last_os_error()).context("read window message"),
                0 => return Ok(()),
                _ => {
                    if IsDialogMessageW(window, &message) == 0 {
                        TranslateMessage(&message);
                        DispatchMessageW(&message);
                    }
                }
            }
        }
    }
}

pub fn show_error(message: &str) {
    unsafe {
        MessageBoxW(
            null_mut(),
            wide(message).as_ptr(),
            wide("Tank AI Arena").as_ptr(),
            MB_OK | MB_ICONERROR,
        );
    }
}

unsafe extern "system" fn window_proc(window: HWND, message: u32, w: WPARAM, l: LPARAM) -> LRESULT {
    unsafe {
        match message {
            WM_CREATE => match Ui::new(window) {
                Ok(ui) => {
                    SetWindowLongPtrW(window, GWLP_USERDATA, Box::into_raw(Box::new(ui)) as isize);
                    SetTimer(window, TIMER, 16, None);
                    return 0;
                }
                Err(error) => {
                    show_error(&format!("{error:#}"));
                    return -1;
                }
            },
            WM_ERASEBKGND => {
                let dc = w as HDC;
                let mut bounds = RECT::default();
                GetClientRect(window, &mut bounds);
                SetDCBrushColor(dc, battlefield::BACKGROUND);
                FillRect(dc, &bounds, GetStockObject(DC_BRUSH) as HBRUSH);
                return 1;
            }
            WM_CTLCOLORSTATIC => {
                SetBkColor(w as HDC, battlefield::BACKGROUND);
                SetDCBrushColor(w as HDC, battlefield::BACKGROUND);
                return GetStockObject(DC_BRUSH) as LRESULT;
            }
            WM_GETMINMAXINFO => {
                let info = &mut *(l as *mut MINMAXINFO);
                info.ptMinTrackSize.x = 800;
                info.ptMinTrackSize.y = 510;
                return 0;
            }
            WM_SIZE => {
                if let Some(ui) = (GetWindowLongPtrW(window, GWLP_USERDATA) as *const Ui).as_ref() {
                    ui.layout();
                }
            }
            WM_COMMAND => {
                let id = w & 0xffff;
                let notification = ((w >> 16) & 0xffff) as u32;
                let relevant = match id {
                    SEAT_A | SEAT_B => notification == CBN_SELCHANGE,
                    ROSTER => notification == LBN_SELCHANGE,
                    IMPORT | START | DEFAULT_A | OPEN | MODE | SETUP => notification == BN_CLICKED,
                    _ => false,
                };
                if relevant && l != 0 {
                    let ui = GetWindowLongPtrW(window, GWLP_USERDATA) as *mut Ui;
                    if !ui.is_null() {
                        if id == IMPORT && !(*ui).busy {
                            // The modal dialog pumps messages, so borrow the window state only after it returns.
                            let result = choose_zip(window);
                            if let Some(ui) =
                                (GetWindowLongPtrW(window, GWLP_USERDATA) as *mut Ui).as_mut()
                            {
                                match result {
                                    Ok(Some(path)) => ui.import_zip(path),
                                    Ok(None) => {}
                                    Err(error) => ui.set_status(&format!("{error:#}")),
                                }
                            }
                        } else {
                            (*ui).command(id);
                        }
                        return 0;
                    }
                }
            }
            WM_TIMER if w == TIMER => {
                if let Some(ui) = (GetWindowLongPtrW(window, GWLP_USERDATA) as *mut Ui).as_mut() {
                    ui.poll();
                }
                return 0;
            }
            WM_DESTROY => {
                KillTimer(window, TIMER);
                PostQuitMessage(0);
                return 0;
            }
            WM_NCDESTROY => {
                let ui = SetWindowLongPtrW(window, GWLP_USERDATA, 0) as *mut Ui;
                if !ui.is_null() {
                    drop(Box::from_raw(ui));
                }
            }
            _ => {}
        }
        DefWindowProcW(window, message, w, l)
    }
}

impl Ui {
    fn new(window: HWND) -> Result<Self> {
        let data = PathBuf::from(std::env::var_os("LOCALAPPDATA").context("missing LOCALAPPDATA")?)
            .join("TankAIArena");
        let store = Store::new(&data)?;
        let (sender, messages) = mpsc::channel();
        let label = |name, bounds| control(window, "STATIC", name, 0, 0, bounds);
        let button = |name, id, bounds| control(window, "BUTTON", name, WS_TABSTOP | BS_FLAT as u32, id, bounds);
        let combo = |id, x| {
            control(
                window,
                "COMBOBOX",
                "",
                CBS_DROPDOWNLIST as u32 | WS_VSCROLL | WS_TABSTOP,
                id,
                [x, if id == SEAT_A { 105 } else { 162 }, 298, 300],
            )
        };
        let edit = |value, bounds| {
            control(
                window,
                "EDIT",
                value,
                WS_TABSTOP | WS_BORDER | ES_AUTOHSCROLL as u32 | ES_NUMBER as u32,
                0,
                bounds,
            )
        };
        let output = |bounds| {
            control(
                window,
                "EDIT",
                "",
                WS_BORDER
                    | WS_VSCROLL
                    | WS_TABSTOP
                    | ES_MULTILINE as u32
                    | ES_AUTOVSCROLL as u32
                    | ES_READONLY as u32,
                0,
                bounds,
            )
        };

        let mut ui = Self {
            window,
            setup: button("选手设置", SETUP, [0; 4]),
            panel_open: true,
            panel_labels: [
                label("起始种子", [0; 4]),
                label("每步时限 ms", [0; 4]),
                label("对局结果", [0; 4]),
            ],
            data,
            store,
            catalog: Catalog::default(),
            seats: [combo(SEAT_A, 0), combo(SEAT_B, 0)],
            seat_labels: [label("选手 A（蓝）", [0; 4]), label("选手 B（橙）", [0; 4])],
            mode: control(window, "BUTTON", "同图混战 · 选择 2–10 台", BS_AUTOCHECKBOX as u32 | WS_TABSTOP, MODE, [0; 4]),
            roster: control(window, "LISTBOX", "", WS_TABSTOP | WS_VSCROLL | LBS_NOTIFY as u32 | LBS_MULTIPLESEL as u32, ROSTER, [0; 4]),
            count_label: label("种子数量", [0; 4]),
            seed: edit("12345", [0; 4]),
            count: edit("1", [0; 4]),
            budget: edit(&DEFAULT_BUDGET_MS.to_string(), [0; 4]),
            status: label("", [0; 4]),
            details: output([0; 4]),
            field: battlefield::create(window)?,
            watch_status: control(window, "STATIC", "等待开赛", 0, WATCH_STATUS, [0; 4]),
            latest_frame: Arc::default(),
            results: output([756, 383, 298, 191]),
            import: button("导入选手 ZIP…", IMPORT, [756, 20, 136, 30]),
            default_a: button("将 A 设为默认版本", DEFAULT_A, [902, 20, 152, 30]),
            start: button("开始比赛", START, [756, 260, 298, 33]),
            open: button("赛果文件夹", OPEN, [0; 4]),
            busy: false,
            report: None,
            messages,
            sender,
        };
        ensure!(
            [
                ui.start,
                ui.import,
                ui.seats[0],
                ui.seats[1],
                ui.count,
                ui.seed,
                ui.budget,
                ui.status,
                ui.details,
                ui.watch_status,
                ui.mode,
                ui.roster,
                ui.setup,
                ui.results,
                ui.default_a,
                ui.open,
            ]
            .iter()
            .all(|h| !h.is_null()),
            "create desktop controls"
        );
        unsafe { SendMessageW(ui.mode, BM_SETCHECK, 1, 0) };
        ui.refresh([None, None], None)?;
        Ok(ui)
    }

    fn command(&mut self, id: usize) {
        let result = match id {
            SETUP => {
                self.panel_open = !self.panel_open;
                self.present();
                Ok(())
            }
            SEAT_A | SEAT_B | ROSTER | MODE => {
                self.present();
                Ok(())
            }
            START if !self.busy => self.start_match(),
            DEFAULT_A if !self.busy => (|| {
                let plugin = if self.melee_mode() {
                    self.selected_roster().into_iter().next().context("请选择要设为默认的版本")?
                } else {
                    self.selected(0).context("请选择选手 A")?.clone()
                };
                self.store.set_default(&plugin)?;
                self.refresh(
                    [Some(plugin.clone()), self.selected(1).cloned()],
                    Some(&plugin),
                )?;
                self.set_status(&format!("已设为默认版本 · {}", plugin.label()));
                Ok(())
            })(),
            OPEN => {
                if let Some(directory) = &self.report {
                    std::process::Command::new("explorer.exe")
                        .arg(
                            directory
                                .to_string_lossy()
                                .strip_prefix(r"\\?\")
                                .unwrap_or(&directory.to_string_lossy()),
                        )
                        .spawn()
                        .map(|_| ())
                        .context("打开赛果文件夹")
                } else {
                    Ok(())
                }
            }
            _ => Ok(()),
        };
        if let Err(error) = result {
            self.set_status(&format!("{error:#}"));
        }
    }

    fn import_zip(&mut self, path: PathBuf) {
        let (store, sender) = (self.store.clone(), self.sender.clone());
        self.panel_open = true;
        self.set_busy(true);
        self.set_status("正在校验并导入选手包…");
        thread::spawn(move || {
            let _ = sender.send(Event::Imported(store.import(&path)));
        });
    }

    fn start_match(&mut self) -> Result<()> {
        let free_for_all = self.melee_mode();
        let entries = if free_for_all {
            let roster = self.selected_roster();
            ensure!((melee::MIN_TANKS..=melee::MAX_TANKS).contains(&roster.len()), "请勾选 2–10 个选手");
            roster
        } else {
            vec![
                self.selected(0).context("请选择选手 A")?.clone(),
                self.selected(1).context("请选择选手 B")?.clone(),
            ]
        };
        let settings = Settings {
            start_seed: get_text(self.seed).parse().context("起始种子应为 0 到 4294967295")?,
            seed_count: if free_for_all { 1 } else {
                get_text(self.count).parse().context("种子数量应为 1 到 100")?
            },
            decision_ms: get_text(self.budget).parse().context("每步时限应为 10 到 10000 ms")?,
        };
        ensure!((1..=100).contains(&settings.seed_count), "种子数量应为 1 到 100");
        ensure!((10..=10_000).contains(&settings.decision_ms), "每步时限应为 10 到 10000 ms");
        let (store, data, sender) = (self.store.clone(), self.data.clone(), self.sender.clone());
        let latest = Arc::clone(&self.latest_frame);
        self.report = None;
        self.panel_open = false;
        self.set_busy(true);
        set_text(self.results, "");
        set_text(self.watch_status, "等待比赛开始…");
        let names = entries.iter().enumerate().map(|(index, entry)| {
            let name = &entry.manifest.name;
            if entries.iter().filter(|other| other.manifest.name == *name).count() > 1 {
                format!("{name} #{}", index + 1)
            } else {
                name.clone()
            }
        });
        battlefield::roster(self.field, names);
        self.set_status("正在复核选手 ZIP 并启动比赛…");
        thread::spawn(move || {
            let interval = Duration::from_secs_f64(1.0 / TICK_HZ as f64);
            let mut shown_at = Instant::now();
            let mut publish = |frame: Frame| {
                if frame.tick != 0 {
                    thread::sleep(interval.saturating_sub(shown_at.elapsed()));
                }
                if let Ok(mut latest) = latest.lock() {
                    *latest = Some(frame);
                }
                shown_at = Instant::now();
            };
            if free_for_all {
                let result = melee::run(
                    &store, &data, settings.start_seed, settings.decision_ms, entries,
                    |obs| publish(Frame::melee(obs)),
                );
                let _ = sender.send(Event::MeleeFinished(result));
            } else {
                let [a, b] = entries.try_into().unwrap();
                let result = series::run_observed(
                    &store, &data, settings, a, b,
                    |done, total, score| {
                        let _ = sender.send(Event::Progress(done, total, [score.a_wins, score.b_wins]));
                        if done < total {
                            thread::sleep(Duration::from_millis(750));
                        }
                    },
                    Some(&mut |game, swapped, obs| publish(Frame::capture(game, swapped, obs))),
                );
                let _ = sender.send(Event::Finished(result));
            }
        });
        Ok(())
    }

    fn poll(&mut self) {
        let frame = self.latest_frame.lock().ok().and_then(|mut latest| latest.take());
        if let Some(frame) = frame {
            let time = frame.tick as f64 / TICK_HZ as f64;
            let projectiles = frame.bullets.len();
            let status = if frame.free_for_all {
                let living = frame.tanks.iter().filter(|tank| tank.alive).count();
                format!("同图混战    {time:.2} 秒    存活 {living}/{}    在场炮弹 {projectiles}", frame.tanks.len())
            } else {
                let seats = if frame.swapped { "B / A" } else { "A / B" };
                format!("第 {} 局    {time:.2} 秒    座位 {seats}    在场炮弹 {projectiles}", frame.game)
            };
            set_text(self.watch_status, &status);
            battlefield::show(self.field, frame);
        }
        battlefield::animate(self.field);
        while let Ok(event) = self.messages.try_recv() {
            match event {
                Event::Imported(result) => {
                    self.set_busy(false);
                    let result = result.and_then(|(kind, plugin)| {
                        let current = [
                            self.selected(0).cloned().or_else(|| Some(plugin.clone())),
                            self.selected(1).cloned(),
                        ];
                        self.refresh(current, Some(&plugin))?;
                        let verb = match kind {
                            Import::Installed => "已导入",
                            Import::AlreadyInstalled => "已登记",
                            Import::Repaired => "已修复",
                        };
                        Ok(format!("{verb} · {}", plugin.label()))
                    });
                    match result {
                        Ok(text) => self.set_status(&text),
                        Err(error) => {
                            self.set_status("导入失败");
                            set_text(self.results, &format!("导入失败\r\n{error:#}"));
                        }
                    }
                }
                Event::Progress(done, total, points) => {
                    battlefield::scores(self.field, &points);
                    self.set_status(&format!("已完成 {done} / {total} 局"));
                }
                Event::MeleeFinished(result) => {
                    match result {
                        Ok(report) => {
                            let scores: Vec<_> = report.entrants.iter().map(|entrant| {
                                u32::from(report.winner == Some(entrant.number))
                            }).collect();
                            battlefield::scores(self.field, &scores);
                            let summary = match (report.winner, report.end) {
                                (Some(number), _) => format!("冠军 #{number} · {}", report.entrants[number - 1].plugin.label()),
                                (_, melee::End::AllEliminated) => "平局 · 全员淘汰".to_owned(),
                                (_, melee::End::TimeLimit) => "时间到 · 多台存活".to_owned(),
                                _ => "本局无有效冠军".to_owned(),
                            };
                            let mut text = format!("{summary}\r\n\r\n");
                            for entrant in &report.entrants {
                                let outcome = if let Some(fault) = &entrant.fault {
                                    format!("故障 · {fault}")
                                } else if let Some(tick) = entrant.eliminated_at {
                                    format!("淘汰于 {:.2} 秒", tick as f64 / TICK_HZ as f64)
                                } else {
                                    "存活".to_owned()
                                };
                                text.push_str(&format!("#{} {}\r\n{}\r\n", entrant.number, entrant.plugin.label(), outcome));
                            }
                            self.report = Some(report.directory);
                            set_text(self.results, &text);
                            self.set_status("混战结束，已保存赛果与日志。");
                        }
                        Err(error) => {
                            self.set_status("比赛未能完成");
                            set_text(self.results, &format!("{error:#}"));
                        }
                    }
                    self.set_busy(false);
                }
                Event::Finished(result) => {
                    match result {
                        Ok(report) => {
                            let score = &report.score;
                            battlefield::scores(self.field, &[score.a_wins, score.b_wins]);
                            let mut text = format!(
                                "A 胜 {}　B 胜 {}　平局 {}　无效 {}\r\n",
                                score.a_wins, score.b_wins, score.draws, score.invalid
                            );
                            for (n, game) in report.games.iter().enumerate() {
                                let outcome = match (game.outcome, game.swapped) {
                                    (series::Outcome::Seat0, false)
                                    | (series::Outcome::Seat1, true) => "A 胜",
                                    (series::Outcome::Seat1, false)
                                    | (series::Outcome::Seat0, true) => "B 胜",
                                    (series::Outcome::Draw, _) => "平局",
                                    (series::Outcome::Invalid, _) => "无效",
                                };
                                let seats = if game.swapped { "B / A" } else { "A / B" };
                                text.push_str(&format!(
                                    "第 {} 局　种子 {}　座位 {}　{}　{} 步\r\n",
                                    n + 1,
                                    game.seed,
                                    seats,
                                    outcome,
                                    game.applied_ticks
                                ));
                                for (seat, fault) in game.faults.iter().enumerate() {
                                    if let Some(fault) = fault {
                                        text.push_str(&format!("  座位 {seat} · {fault}\r\n"));
                                    }
                                }
                            }
                            set_text(self.results, &text);
                            self.report = Some(report.directory);
                            self.set_status("比赛结束，已保存赛果与选手日志。");
                        }
                        Err(error) => {
                            self.set_status("比赛未能完成");
                            set_text(self.results, &format!("{error:#}"));
                        }
                    }
                    self.set_busy(false);
                }
            }
        }
    }

    fn refresh(&mut self, previous: [Option<Plugin>; 2], fallback: Option<&Plugin>) -> Result<()> {
        let roster = self.selected_roster();
        self.catalog = self.store.catalog()?;
        unsafe { SendMessageW(self.roster, LB_RESETCONTENT, 0, 0) };
        for (index, plugin) in self.catalog.plugins.iter().enumerate() {
            let name = wide(&format!("{}  [{}]", plugin.label(), plugin.manifest.id));
            unsafe {
                SendMessageW(self.roster, LB_ADDSTRING, 0, name.as_ptr() as LPARAM);
                if roster.contains(plugin) || (roster.is_empty() && fallback == Some(plugin)) {
                    SendMessageW(self.roster, LB_SETSEL, 1, index as LPARAM);
                }
            }
        }
        for (seat, combo) in self.seats.into_iter().enumerate() {
            unsafe {
                SendMessageW(combo, CB_RESETCONTENT, 0, 0);
            }
            for plugin in &self.catalog.plugins {
                let default = if self.catalog.is_default(plugin) {
                    "　[默认]"
                } else {
                    ""
                };
                let name = wide(&format!(
                    "{}   ({}){default}",
                    plugin.label(),
                    plugin.manifest.id
                ));
                unsafe {
                    SendMessageW(combo, CB_ADDSTRING, 0, name.as_ptr() as LPARAM);
                }
            }
            let index = previous[seat]
                .as_ref()
                .or(fallback)
                .and_then(|p| self.catalog.plugins.iter().position(|item| item == p))
                .or_else(|| {
                    let defaults = self
                        .catalog
                        .plugins
                        .iter()
                        .enumerate()
                        .filter(|(_, p)| self.catalog.is_default(p));
                    defaults
                        .clone()
                        .nth(seat)
                        .or_else(|| defaults.clone().next())
                        .map(|(i, _)| i)
                });
            if let Some(index) = index {
                unsafe {
                    SendMessageW(combo, CB_SETCURSEL, index, 0);
                }
            }
        }
        let message = if self.catalog.plugins.is_empty() {
            "导入选手 ZIP 后即可选择双方。单个选手也可以自对弈。".to_owned()
        } else {
            format!(
                "已登记 {} 个选手版本。",
                self.catalog.plugins.len()
            )
        };
        self.set_status(&message);
        self.present();
        Ok(())
    }

    fn selected(&self, side: usize) -> Option<&Plugin> {
        let index = unsafe { SendMessageW(self.seats[side], CB_GETCURSEL, 0, 0) };
        self.catalog.plugins.get(usize::try_from(index).ok()?)
    }

    fn melee_mode(&self) -> bool {
        unsafe { SendMessageW(self.mode, BM_GETCHECK, 0, 0) != 0 }
    }

    fn selected_roster(&self) -> Vec<Plugin> {
        self.catalog.plugins.iter().enumerate()
            .filter(|(index, _)| unsafe { SendMessageW(self.roster, LB_GETSEL, *index, 0) > 0 })
            .map(|(_, plugin)| plugin.clone()).collect()
    }

    fn present(&self) {
        let melee_mode = self.melee_mode();
        let info = |side| {
            self.selected(side)
                .map(|p| {
                    format!(
                        "{} · 协议 {} · {} · 已登记\r\nSHA-256 {}",
                        p.label(),
                        p.manifest.protocol_version,
                        p.manifest.platform,
                        p.sha256
                    )
                })
                .unwrap_or_else(|| "待选择".to_owned())
        };
        let roster = self.selected_roster();
        let mut text = if melee_mode {
            let names = roster.iter().enumerate().map(|(seat, plugin)| format!("#{} {}", seat + 1, plugin.label()))
                .collect::<Vec<_>>().join("   |   ");
            format!("同图混战 · 已选 {} / {}\r\n{}", roster.len(), melee::MAX_TANKS, names)
        } else {
            format!("A　{}\r\nB　{}", info(0), info(1))
        };
        for warning in &self.catalog.warnings {
            text.push_str(&format!("\r\n登记异常 · {warning}"));
        }
        set_text(self.details, &text);
        let ready = if melee_mode {
            (melee::MIN_TANKS..=melee::MAX_TANKS).contains(&roster.len())
        } else {
            (0..2).all(|side| self.selected(side).is_some_and(|p| p.manifest.protocol_version == VERSION))
        };
        enable(self.start, !self.busy && ready);
        set_text(self.default_a, if melee_mode { "将所选版本设为默认" } else { "将 A 设为默认版本" });
        enable(self.default_a, !self.busy && if melee_mode { roster.len() == 1 } else { self.selected(0).is_some() });
        enable(self.import, !self.busy);
        enable(self.open, !self.busy && self.report.is_some());
        self.layout();
    }

    fn layout(&self) {
        const HEADER: i32 = 48;
        const PANEL: i32 = 328;
        let mut bounds = RECT::default();
        unsafe { GetClientRect(self.window, &mut bounds); }
        let field_width = if self.panel_open { bounds.right - PANEL } else { bounds.right };
        let mode = self.melee_mode();
        let place = |window, x, y, w: i32, h: i32| unsafe {
            MoveWindow(window, x, y, w.max(1), h.max(1), 1);
        };
        let panel = |window, x, y, w, h, applies| unsafe {
            let visible = self.panel_open && applies;
            if visible { place(window, field_width + x, y + HEADER, w, h); }
            ShowWindow(window, if visible { SW_SHOW } else { SW_HIDE });
        };

        place(self.field, 0, HEADER, field_width, bounds.bottom - HEADER);
        place(self.import, 14, 9, 124, 30);
        place(self.setup, 146, 9, 92, 30);
        place(self.start, 246, 9, 102, 30);
        place(self.watch_status, 367, 16, bounds.right - 381, 22);

        panel(self.mode, 10, 0, 305, 24, true);
        panel(self.roster, 10, 28, 304, 158, mode);
        for side in 0..2 {
            let y = 33 + side as i32 * 56;
            panel(self.seat_labels[side], 10, y, 146, 18, !mode);
            panel(self.seats[side], 10, y + 20, 304, 260, !mode);
        }
        panel(self.panel_labels[0], 10, 195, 88, 20, true);
        panel(self.seed, 10, 216, 94, 24, true);
        panel(self.count_label, 112, 195, 88, 20, !mode);
        panel(self.count, 112, 216, 94, 24, !mode);
        panel(self.panel_labels[1], 214, 195, 96, 20, true);
        panel(self.budget, 214, 216, 100, 24, true);
        panel(self.default_a, 10, 251, 152, 28, true);
        panel(self.open, 172, 251, 142, 28, true);
        panel(self.status, 10, 289, 304, 35, true);
        panel(self.details, 10, 328, 304, 53, true);
        panel(self.panel_labels[2], 10, 390, 300, 18, bounds.bottom > 520);
        panel(self.results, 10, 411, 304, bounds.bottom - HEADER - 424, bounds.bottom > 520);
        set_text(self.setup, if self.panel_open { "收起设置" } else { "选手设置" });
    }

    fn set_busy(&mut self, busy: bool) {
        self.busy = busy;
        for control in [
            self.seats[0],
            self.seats[1],
            self.seed,
            self.count,
            self.budget,
            self.roster,
            self.mode,
        ] {
            enable(control, !busy);
        }
        self.present();
    }

    fn set_status(&self, value: &str) {
        set_text(self.status, value);
    }
}

fn choose_zip(window: HWND) -> Result<Option<PathBuf>> {
    let mut path = vec![0u16; 32_768];
    let filter = wide("选手 ZIP\0*.zip\0");
    let mut dialog = OPENFILENAMEW {
        lStructSize: std::mem::size_of::<OPENFILENAMEW>() as u32,
        hwndOwner: window,
        lpstrFilter: filter.as_ptr(),
        lpstrFile: path.as_mut_ptr(),
        nMaxFile: path.len() as u32,
        Flags: OFN_FILEMUSTEXIST | OFN_PATHMUSTEXIST | OFN_NOCHANGEDIR,
        ..Default::default()
    };
    if unsafe { GetOpenFileNameW(&mut dialog) } == 0 {
        let error = unsafe { CommDlgExtendedError() };
        ensure!(error == 0, "文件选择失败 ({error})");
        return Ok(None);
    }
    let length = path
        .iter()
        .position(|&c| c == 0)
        .context("invalid selected path")?;
    Ok(Some(PathBuf::from(OsString::from_wide(&path[..length]))))
}

fn wide(value: &str) -> Vec<u16> {
    value.encode_utf16().chain([0]).collect()
}

fn control(
    parent: HWND,
    class: &str,
    text: &str,
    style: u32,
    id: usize,
    [x, y, w, h]: [i32; 4],
) -> HWND {
    unsafe {
        let handle = CreateWindowExW(
            0,
            wide(class).as_ptr(),
            wide(text).as_ptr(),
            WS_CHILD | WS_VISIBLE | style,
            x,
            y,
            w,
            h,
            parent,
            id as HMENU,
            null_mut(),
            null(),
        );
        if !handle.is_null() {
            let font = GetStockObject(DEFAULT_GUI_FONT);
            SendMessageW(handle, WM_SETFONT, font as WPARAM, 1);
        }
        handle
    }
}

fn set_text(handle: HWND, value: &str) {
    unsafe {
        SetWindowTextW(handle, wide(value).as_ptr());
    }
}

fn get_text(handle: HWND) -> String {
    let mut buffer = [0; 64];
    let size = unsafe { GetWindowTextW(handle, buffer.as_mut_ptr(), buffer.len() as i32) };
    String::from_utf16_lossy(&buffer[..size as usize])
}

fn enable(handle: HWND, enabled: bool) {
    unsafe {
        windows_sys::Win32::UI::Input::KeyboardAndMouse::EnableWindow(handle, i32::from(enabled));
    }
}

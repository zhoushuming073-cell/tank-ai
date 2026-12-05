use std::collections::BTreeMap;
use std::ffi::OsString;
use std::fs::{self, File, OpenOptions};
use std::os::windows::ffi::OsStringExt;
use std::os::windows::fs::OpenOptionsExt;
use std::path::{Path, PathBuf};
use std::ptr::{null, null_mut};
use std::sync::mpsc::{self, Receiver, Sender};
use std::sync::Arc;
use std::thread;
use std::time::{SystemTime, UNIX_EPOCH};

use anyhow::{ensure, Context, Result};
use windows_sys::Win32::Foundation::{HWND, LPARAM, LRESULT, POINT, RECT, WPARAM};
use windows_sys::Win32::Graphics::Gdi::*;
use windows_sys::Win32::System::LibraryLoader::GetModuleHandleW;
use windows_sys::Win32::UI::Controls::Dialogs::*;
use windows_sys::Win32::UI::Controls::{EM_SETLIMITTEXT, EM_SETMARGINS};
use windows_sys::Win32::UI::Input::KeyboardAndMouse::{
    EnableWindow, SetFocus, VK_DOWN, VK_LEFT, VK_RETURN, VK_RIGHT, VK_SPACE, VK_UP,
};
use windows_sys::Win32::UI::WindowsAndMessaging::*;

use crate::battlefield;
use crate::sidebar::{self, Action, Area, Card, Fonts, Layout, Log, Rect, Tab, Tone};
use crate::tournament::{self, Control, Defaults, Ledger, Mode, Recipe, Round, Session, State};
use tank_ai_arena::melee::MAX_TANKS;
use tank_ai_arena::package::{Catalog, Import, Plugin, Store};
use tank_ai_arena::protocol::{TICK_HZ, VERSION};

const IMPORT: usize = 101;
const START: usize = 102;
const WATCH_STATUS: usize = 107;
const SETUP: usize = 110;
const BUDGET: usize = 111;
const ROUNDS: usize = 112;
const TIMER: usize = 1;
const HEADER: i32 = 48;

enum Message {
    Imported(Result<(Import, Plugin)>),
    Tournament(tournament::Event),
    Finished(Result<()>),
    VideoProgress(u32),
    VideoFinished(PathBuf, Result<()>),
}

struct Match {
    control: Arc<Control>,
    state: State,
    recipe: Option<Recipe>,
    alive: Vec<bool>,
    scores: BTreeMap<String, u32>,
    replay: bool,
    exporting: bool,
}

struct Ui {
    window: HWND,
    setup: HWND,
    import: HWND,
    start: HWND,
    field: HWND,
    watch_status: HWND,
    budget: HWND,
    rounds: HWND,
    fonts: Fonts,
    panel_open: bool,
    expanded: bool,
    tab: Tab,
    multiplayer: bool,
    roster_scroll: usize,
    dock_scroll: usize,
    hits: Vec<(Rect, Action)>,
    focus: Option<Action>,
    last_seed: Option<u32>,
    settings: Defaults,
    data: PathBuf,
    store: Store,
    catalog: Catalog,
    ledger: Ledger,
    history: Vec<Round>,
    logs: Vec<Log>,
    playing: Option<Match>,
    importing: bool,
    messages: Receiver<Message>,
    sender: Sender<Message>,
    _lock: File,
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
        let mut startup_error: Option<anyhow::Error> = None;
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
            (&mut startup_error as *mut Option<anyhow::Error>).cast(),
        );
        if let Some(error) = startup_error {
            return Err(error);
        }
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
                _ if IsDialogMessageW(window, &message) == 0 => {
                    TranslateMessage(&message);
                    DispatchMessageW(&message);
                }
                _ => {}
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
        let ui = GetWindowLongPtrW(window, GWLP_USERDATA) as *mut Ui;
        match message {
            WM_CREATE => match Ui::new(window) {
                Ok(mut state) => {
                    state.layout();
                    SetWindowLongPtrW(
                        window,
                        GWLP_USERDATA,
                        Box::into_raw(Box::new(state)) as isize,
                    );
                    SetTimer(window, TIMER, 16, None);
                    return 0;
                }
                Err(error) => {
                    let create = &*(l as *const CREATESTRUCTW);
                    *(create.lpCreateParams.cast::<Option<anyhow::Error>>()) = Some(error);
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
            WM_CTLCOLORSTATIC if !ui.is_null() && l as HWND == (*ui).watch_status => {
                SetBkColor(w as HDC, battlefield::BACKGROUND);
                SetDCBrushColor(w as HDC, battlefield::BACKGROUND);
                return GetStockObject(DC_BRUSH) as LRESULT;
            }
            WM_GETMINMAXINFO => {
                let info = &mut *(l as *mut MINMAXINFO);
                info.ptMinTrackSize.x = 800;
                info.ptMinTrackSize.y = 570;
                return 0;
            }
            WM_PAINT => {
                let mut paint = PAINTSTRUCT::default();
                let dc = BeginPaint(window, &mut paint);
                if let Some(ui) = ui.as_mut() {
                    if ui.panel_open && paint.rcPaint.right > ui.sidebar().panel.x {
                        ui.paint(dc);
                    }
                }
                EndPaint(window, &paint);
                return 0;
            }
            WM_PRINTCLIENT => {
                if let Some(ui) = ui.as_mut().filter(|ui| ui.panel_open) {
                    ui.paint(w as HDC);
                }
                return 0;
            }
            WM_SIZE => {
                if let Some(ui) = ui.as_mut() {
                    ui.layout();
                }
            }
            WM_LBUTTONUP => {
                let [x, y] = point(l);
                let action = ui.as_ref().and_then(|ui| ui.hit(x, y));
                if let Some(action) = action {
                    SetFocus(window);
                    dispatch(window, action);
                    return 0;
                }
            }
            WM_MOUSEWHEEL => {
                let [x, y] = point(l);
                let mut p = POINT { x, y };
                ScreenToClient(window, &mut p);
                if let Some(ui) = ui.as_mut().filter(|ui| ui.panel_open) {
                    if let Some(area) = ui.sidebar().scroll_area(p.x, p.y) {
                        let delta = (w >> 16) as i16 as i32;
                        ui.scroll(area, if delta > 0 { -1 } else { 1 });
                        ui.invalidate_panel();
                        return 0;
                    }
                }
            }
            WM_KEYDOWN => {
                if let Some(ui) = ui.as_mut().filter(|ui| ui.panel_open) {
                    match w as u16 {
                        VK_LEFT | VK_UP | VK_RIGHT | VK_DOWN => {
                            ui.move_focus(matches!(w as u16, VK_RIGHT | VK_DOWN));
                            return 0;
                        }
                        VK_RETURN | VK_SPACE => {
                            let action = ui.focus;
                            if let Some(action) = action {
                                dispatch(window, action);
                                return 0;
                            }
                        }
                        _ => {}
                    }
                }
            }
            WM_COMMAND => {
                let id = w & 0xffff;
                let notice = ((w >> 16) & 0xffff) as u32;
                if l != 0 && !ui.is_null() {
                    match (id, notice) {
                        (IMPORT, BN_CLICKED) if !(*ui).busy() => {
                            let result = choose_zip(window);
                            let ui = GetWindowLongPtrW(window, GWLP_USERDATA) as *mut Ui;
                            if let Some(ui) = ui.as_mut() {
                                match result {
                                    Ok(Some(path)) => ui.import_zip(path),
                                    Ok(None) => {}
                                    Err(error) => ui.error(error),
                                }
                            }
                        }
                        (SETUP, BN_CLICKED) => {
                            (*ui).panel_open = !(*ui).panel_open;
                            (*ui).layout();
                        }
                        (START, BN_CLICKED) if !(*ui).busy() => (*ui).action(Action::Start),
                        (BUDGET | ROUNDS, EN_CHANGE) => (*ui).invalidate_panel(),
                        _ => {}
                    }
                }
            }
            WM_TIMER if w == TIMER => {
                if let Some(ui) = ui.as_mut() {
                    ui.poll();
                }
                return 0;
            }
            WM_DESTROY => {
                if let Some(playing) = ui.as_ref().and_then(|ui| ui.playing.as_ref()) {
                    playing.control.set(State::Stopped);
                }
                KillTimer(window, TIMER);
                PostQuitMessage(0);
                return 0;
            }
            WM_NCDESTROY => {
                SetWindowLongPtrW(window, GWLP_USERDATA, 0);
                if !ui.is_null() {
                    drop(Box::from_raw(ui));
                }
            }
            _ => {}
        }
        DefWindowProcW(window, message, w, l)
    }
}

fn dispatch(window: HWND, action: Action) {
    unsafe {
        if let Action::SaveReplay(index) = action {
            let Some(state) = (GetWindowLongPtrW(window, GWLP_USERDATA) as *mut Ui).as_ref() else {
                return;
            };
            if state.busy() {
                return;
            }
            let recipe = state.replay_recipe(index);
            let folder = tournament::match_folder(&state.data);
            let result = recipe.and_then(|recipe| {
                choose_video(window, &folder, index, recipe.seed)
                    .map(|path| path.map(|path| (recipe, path)))
            });
            if let Some(state) = (GetWindowLongPtrW(window, GWLP_USERDATA) as *mut Ui).as_mut() {
                match result {
                    Ok(Some((recipe, path))) if !state.busy() => state.start_video(recipe, path),
                    Err(error) => state.error(error),
                    _ => {}
                }
                state.layout();
            }
            return;
        }
        if action == Action::Reset
            && MessageBoxW(
                window,
                wide("确定清空胜率天梯？赛果文件和历史回放会保留。").as_ptr(),
                wide("清空榜单").as_ptr(),
                MB_YESNO | MB_DEFBUTTON2 | MB_ICONQUESTION,
            ) != IDYES
        {
            return;
        }
        if let Some(ui) = (GetWindowLongPtrW(window, GWLP_USERDATA) as *mut Ui).as_mut() {
            ui.action(action);
        }
    }
}

fn point(value: LPARAM) -> [i32; 2] {
    [value as i16 as i32, (value >> 16) as i16 as i32]
}

impl Ui {
    fn new(window: HWND) -> Result<Self> {
        let data = PathBuf::from(std::env::var_os("LOCALAPPDATA").context("missing LOCALAPPDATA")?)
            .join("TankAIArena");
        let store = Store::new(&data)?;
        let _lock = OpenOptions::new()
            .read(true)
            .write(true)
            .create(true)
            .truncate(false)
            .share_mode(0)
            .open(data.join("console.lock"))
            .context("无法锁定赛果目录。请检查是否已有赛事控制台在运行")?;
        let mut catalog = store.catalog()?;
        let name_warning = std::env::current_exe().ok().and_then(|path| {
            path.parent()
                .and_then(|folder| store.recover_archive_names(folder, &mut catalog).err())
        });
        let matches = tournament::match_folder(&data);
        fs::create_dir_all(&matches)?;
        let (mut history, skipped) = Round::history(&matches)?;
        for round in &mut history {
            fill_archive_names(&mut round.recipe, &catalog);
        }
        let mut settings: Defaults =
            tournament::load_json(&data.join("console.json")).context("读取默认规则")?;
        if !data.join("console.json").is_file() {
            let defaults: Vec<_> = catalog
                .plugins
                .iter()
                .filter(|plugin| catalog.is_default(plugin))
                .collect();
            settings.roster = if defaults.len() >= 2 {
                defaults
            } else {
                catalog.plugins.iter().collect()
            }
            .into_iter()
            .take(MAX_TANKS)
            .map(|plugin| plugin.sha256.clone())
            .collect();
        }
        settings.roster.retain(|digest| {
            catalog
                .plugins
                .iter()
                .any(|plugin| &plugin.sha256 == digest)
        });
        settings.roster.truncate(MAX_TANKS);
        let path = matches.join("ladder.json");
        let mut ledger: Ledger = tournament::load_json(&path).context("读取胜率天梯")?;
        let mut dirty = !path.exists();
        for round in &history {
            dirty |= ledger.record(round);
        }
        dirty |= ledger.refresh_names(&catalog.plugins);
        if dirty {
            tournament::save_json(&path, &ledger).context("恢复胜率天梯")?;
        }
        let fonts = Fonts::new();
        let button = |name, id| control(window, "BUTTON", name, WS_TABSTOP | BS_FLAT as u32, id);
        let input = |value: String, id| {
            let handle = control(
                window,
                "EDIT",
                &value,
                WS_TABSTOP | ES_AUTOHSCROLL as u32 | ES_NUMBER as u32,
                id,
            );
            unsafe {
                SendMessageW(handle, WM_SETFONT, fonts.input() as WPARAM, 1);
                SendMessageW(handle, EM_SETLIMITTEXT, 5, 0);
                SendMessageW(handle, EM_SETMARGINS, 3, 7 | (7 << 16));
            }
            handle
        };
        let budget = input(settings.decision_ms.to_string(), BUDGET);
        let rounds = input(settings.rounds.to_string(), ROUNDS);
        let (sender, messages) = mpsc::channel();
        let start = button("开始比赛", START);
        let setup = button("选手设置", SETUP);
        let import = button("导入选手 ZIP…", IMPORT);
        let watch_status = control(window, "STATIC", "等待开赛", 0, WATCH_STATUS);
        let field = battlefield::create(window)?;
        ensure!(
            [start, setup, import, watch_status, budget, rounds]
                .iter()
                .all(|handle| !handle.is_null()),
            "create desktop controls"
        );
        let mut ui = Self {
            window,
            start,
            setup,
            import,
            field,
            watch_status,
            budget,
            rounds,
            fonts,
            panel_open: true,
            expanded: false,
            tab: Tab::Ladder,
            multiplayer: false,
            roster_scroll: 0,
            dock_scroll: 0,
            hits: Vec::new(),
            focus: None,
            last_seed: None,
            settings,
            data,
            store,
            catalog,
            ledger,
            history,
            logs: Vec::new(),
            playing: None,
            importing: false,
            messages,
            sender,
            _lock,
        };
        for (index, round) in ui.history.iter().enumerate() {
            ui.logs.push(round_log(round, index, Some(index)));
        }
        if skipped > 0 {
            ui.log(0, format!("{skipped} 份赛果读取失败"), Tone::Warning, None);
        }
        if let Some(error) = name_warning {
            ui.log(
                0,
                format!("恢复 ZIP 显示名失败 · {error:#}"),
                Tone::Warning,
                None,
            );
        }
        for warning in ui.catalog.warnings.clone() {
            ui.log(0, format!("登记异常 · {warning}"), Tone::Warning, None);
        }
        Ok(ui)
    }

    fn busy(&self) -> bool {
        self.importing || self.playing.is_some()
    }

    fn allowed(&self, plugin: &Plugin) -> bool {
        self.settings.mode != Mode::Cycle || plugin.manifest.protocol_version == VERSION
    }

    fn selected(&self) -> Vec<Plugin> {
        self.catalog
            .plugins
            .iter()
            .filter(|p| self.allowed(p) && self.settings.roster.contains(&p.sha256))
            .cloned()
            .collect()
    }

    fn ready(&self) -> bool {
        let count = self.selected().len();
        let minimum = if self.settings.mode == Mode::Cycle {
            1
        } else {
            2
        };
        (minimum..=MAX_TANKS).contains(&count)
    }

    fn sync_parameters(&mut self, require_rounds: bool) -> Result<()> {
        let budget = get_text(self.budget)
            .parse()
            .ok()
            .filter(|n| (10..=10_000).contains(n))
            .context("每步时限应为 10–10000 ms")?;
        let rounds = get_text(self.rounds)
            .parse()
            .ok()
            .filter(|n| (1..=100).contains(n));
        if require_rounds {
            ensure!(rounds.is_some(), "多局局数应为 1–100");
        }
        self.settings.decision_ms = budget;
        self.settings.rounds = rounds.unwrap_or(self.settings.rounds);
        Ok(())
    }

    fn action(&mut self, action: Action) {
        let result = match action {
            Action::Mode(mode) if !self.busy() => {
                self.settings.mode = mode;
                Ok(())
            }
            Action::Start => self.start_or_pause(),
            Action::Stop => {
                if let Some(playing) = &mut self.playing {
                    playing.state = State::Stopped;
                    playing.control.set(playing.state);
                }
                Ok(())
            }
            Action::Plugin(index) if !self.busy() => {
                if let Some(plugin) = self.catalog.plugins.get(index).filter(|p| self.allowed(p)) {
                    if let Some(position) = self
                        .settings
                        .roster
                        .iter()
                        .position(|item| item == &plugin.sha256)
                    {
                        self.settings.roster.remove(position);
                    } else if self.settings.roster.len() < MAX_TANKS {
                        self.settings.roster.push(plugin.sha256.clone());
                    } else {
                        self.log(0, "最多可选择 10 个参赛选手", Tone::Warning, None);
                        self.show_feed();
                    }
                }
                Ok(())
            }
            Action::SelectAll if !self.busy() => {
                self.settings.roster = self
                    .catalog
                    .plugins
                    .iter()
                    .filter(|p| self.allowed(p))
                    .take(MAX_TANKS)
                    .map(|plugin| plugin.sha256.clone())
                    .collect();
                Ok(())
            }
            Action::SelectNone if !self.busy() => {
                self.settings.roster.clear();
                Ok(())
            }
            Action::Rules => {
                self.expanded = !self.expanded;
                Ok(())
            }
            Action::Save if !self.busy() => self.sync_parameters(true).and_then(|()| {
                tournament::save_json(&self.data.join("console.json"), &self.settings)
                    .context("保存默认规则和选手")?;
                self.log(0, "已保存默认规则和选手", Tone::Blue, None);
                self.show_feed();
                Ok(())
            }),
            Action::Open => open_folder(&tournament::match_folder(&self.data)),
            Action::Tab(tab) => {
                if tab != self.tab {
                    self.tab = tab;
                    self.dock_scroll = if tab == Tab::Feed { self.dock_max() } else { 0 };
                }
                Ok(())
            }
            Action::ToggleMultiplayer => {
                self.multiplayer = !self.multiplayer;
                self.dock_scroll = 0;
                Ok(())
            }
            Action::Reset if !self.busy() => {
                let mut reset = self.ledger.clone();
                reset.clear(&self.history);
                tournament::save_json(&self.ladder_path(), &reset)
                    .context("保存清空后的榜单")
                    .map(|()| self.ledger = reset)
            }
            Action::Export => self.export(),
            Action::Replay(index) if !self.busy() => self.replay(index),
            Action::Scroll(area, delta) => {
                self.scroll(area, delta);
                Ok(())
            }
            _ => Ok(()),
        };
        if let Err(error) = result {
            self.error(error);
        }
        self.layout();
    }

    fn start_or_pause(&mut self) -> Result<()> {
        if let Some(playing) = &mut self.playing {
            playing.state = match playing.state {
                State::Paused => State::Running,
                State::Running => State::Paused,
                State::Stopped => return Ok(()),
            };
            playing.control.set(playing.state);
            return Ok(());
        }
        if self.importing || !self.ready() {
            return Ok(());
        }
        self.sync_parameters(self.settings.mode == Mode::Ranked)?;
        self.start_session(None);
        Ok(())
    }

    fn replay(&mut self, index: usize) -> Result<()> {
        let recipe = self.replay_recipe(index)?;
        self.start_session(Some(recipe));
        Ok(())
    }

    fn replay_recipe(&self, index: usize) -> Result<Recipe> {
        let mut recipe = self
            .history
            .get(index)
            .context("找不到该局赛果")?
            .recipe
            .clone();
        ensure!(
            recipe
                .entries
                .iter()
                .all(|plugin| self.catalog.plugins.contains(plugin)),
            "缺少历史对局所使用的选手版本，请重新导入对应的 ZIP"
        );
        fill_archive_names(&mut recipe, &self.catalog);
        Ok(recipe)
    }

    fn start_session(&mut self, replay: Option<Recipe>) {
        let session = Session {
            entries: self.selected(),
            defaults: self.settings.clone(),
            replay,
        };
        let control = Arc::new(Control::new());
        self.playing = Some(Match {
            control: Arc::clone(&control),
            state: State::Running,
            recipe: None,
            alive: Vec::new(),
            scores: BTreeMap::new(),
            replay: session.replay.is_some(),
            exporting: false,
        });
        set_text(self.watch_status, "等待比赛开始…");
        let (store, data, sender) = (self.store.clone(), self.data.clone(), self.sender.clone());
        thread::spawn(move || {
            let result = session.run(&store, &data, &control, |event| {
                sender
                    .send(Message::Tournament(event))
                    .map_err(|_| tournament::Stopped.into())
            });
            let _ = sender.send(Message::Finished(result));
        });
    }

    fn start_video(&mut self, recipe: Recipe, path: PathBuf) {
        let control = Arc::new(Control::new());
        self.last_seed = Some(recipe.seed);
        self.playing = Some(Match {
            control: Arc::clone(&control),
            state: State::Running,
            recipe: None,
            alive: Vec::new(),
            scores: BTreeMap::new(),
            replay: true,
            exporting: true,
        });
        set_text(self.watch_status, "正在导出回放视频…");
        self.log(
            0,
            format!("开始导出视频 · Seed {}", recipe.seed),
            Tone::Blue,
            None,
        );
        self.show_feed();
        let (store, sender) = (self.store.clone(), self.sender.clone());
        thread::spawn(move || {
            let result = crate::video::export(&store, &recipe, &path, &control, |tick| {
                let _ = sender.send(Message::VideoProgress(tick));
            });
            let _ = sender.send(Message::VideoFinished(path, result));
        });
    }

    fn import_zip(&mut self, path: PathBuf) {
        let (store, sender) = (self.store.clone(), self.sender.clone());
        self.panel_open = true;
        self.importing = true;
        self.log(0, "正在校验并导入选手包…", Tone::Blue, None);
        self.layout();
        thread::spawn(move || {
            let _ = sender.send(Message::Imported(store.import(&path)));
        });
    }

    fn poll(&mut self) {
        let mut dirty = false;
        while let Ok(message) = self.messages.try_recv() {
            dirty |= match message {
                Message::Imported(result) => {
                    self.importing = false;
                    let result = result.and_then(|(kind, plugin)| {
                        self.catalog = self.store.catalog()?;
                        if self.ledger.refresh_names(&self.catalog.plugins) {
                            tournament::save_json(&self.ladder_path(), &self.ledger)
                                .context("更新天梯选手名称")?;
                        }
                        if self.allowed(&plugin)
                            && self.settings.roster.len() < MAX_TANKS
                            && !self.settings.roster.contains(&plugin.sha256)
                        {
                            self.settings.roster.push(plugin.sha256.clone());
                        }
                        let title = match kind {
                            Import::Installed => "已导入",
                            Import::AlreadyInstalled => "已登记",
                            Import::Repaired => "已修复",
                        };
                        self.log(0, format!("{title} · {}", plugin.label()), Tone::Blue, None);
                        Ok(())
                    });
                    if let Err(error) = result {
                        self.error(error);
                    }
                    true
                }
                Message::Tournament(event) => self.on_event(event),
                Message::VideoProgress(tick) => {
                    set_text(
                        self.watch_status,
                        &format!("正在导出回放视频 · {}", timecode(tick)),
                    );
                    false
                }
                Message::VideoFinished(path, result) => {
                    self.playing = None;
                    match result {
                        Ok(()) => {
                            set_text(self.watch_status, "回放视频已保存");
                            let name = path
                                .file_name()
                                .unwrap_or(path.as_os_str())
                                .to_string_lossy();
                            self.log(0, format!("视频已保存 · {name}"), Tone::Win, None);
                        }
                        Err(error) if error.is::<tournament::Stopped>() => {
                            set_text(self.watch_status, "视频导出已停止");
                            self.log(0, "视频导出已停止", Tone::Quiet, None);
                        }
                        Err(error) => {
                            set_text(self.watch_status, "视频导出失败");
                            self.error(error);
                        }
                    }
                    true
                }
                Message::Finished(result) => {
                    let replay = self.playing.take().is_some_and(|playing| playing.replay);
                    match result {
                        Ok(()) => set_text(
                            self.watch_status,
                            if replay {
                                "回放结束"
                            } else {
                                "比赛结束"
                            },
                        ),
                        Err(error) if error.is::<tournament::Stopped>() => {
                            set_text(self.watch_status, "比赛已停止");
                            self.log(0, "比赛已停止", Tone::Quiet, None);
                        }
                        Err(error) => {
                            set_text(self.watch_status, "比赛未能完成");
                            self.error(error);
                        }
                    }
                    true
                }
            };
        }
        battlefield::animate(self.field);
        if dirty {
            self.layout();
        }
    }

    fn on_event(&mut self, event: tournament::Event) -> bool {
        match event {
            tournament::Event::Started { recipe, replay } => {
                self.last_seed = Some(recipe.seed);
                let text = if replay {
                    "回放".to_owned()
                } else {
                    format!("第 {} 局开赛", self.history.len() + 1)
                };
                self.push_log(Log {
                    time: timecode(0),
                    text,
                    tone: Tone::Blue,
                    replay: None,
                    seed: Some(recipe.seed),
                });
                battlefield::roster(
                    self.field,
                    (0..recipe.entries.len()).map(|index| recipe.name_at(index)),
                );
                if let Some(playing) = &mut self.playing {
                    playing.alive = vec![true; recipe.entries.len()];
                    playing.recipe = Some(recipe);
                }
                self.show_scores();
                true
            }
            tournament::Event::Frame(frame) => {
                let time = frame.tick as f64 / TICK_HZ as f64;
                let projectiles = frame.bullets.len();
                let status = if frame.free_for_all {
                    let living = frame.tanks.iter().filter(|tank| tank.alive).count();
                    format!(
                        "同图混战    {time:.2} 秒    存活 {living}/{}    在场炮弹 {projectiles}",
                        frame.tanks.len()
                    )
                } else {
                    let seats = if frame.swapped { "B / A" } else { "A / B" };
                    format!(
                        "第 {} 局    {time:.2} 秒    座位 {seats}    在场炮弹 {projectiles}",
                        frame.game
                    )
                };
                set_text(self.watch_status, &status);
                let changed = self.playing.as_mut().is_some_and(|playing| {
                    let alive: Vec<_> = frame.tanks.iter().map(|tank| tank.alive).collect();
                    let changed = alive != playing.alive;
                    playing.alive = alive;
                    changed
                });
                battlefield::show(self.field, frame);
                changed
            }
            tournament::Event::Hit(hit) => {
                let owner = self.name(hit.owner);
                if hit.owner == hit.victim {
                    self.log(hit.tick, format!("{owner} 自爆"), Tone::Suicide, None);
                } else {
                    self.log(
                        hit.tick,
                        format!("{owner} 击杀 {}", self.name(hit.victim)),
                        Tone::Kill,
                        None,
                    );
                }
                true
            }
            tournament::Event::Fault {
                tick,
                seat,
                message,
            } => {
                let label = if message.contains("deadline") || message.contains("timeout") {
                    "响应超时"
                } else {
                    "选手异常"
                };
                self.log(
                    tick,
                    format!("{label} · {} · {message}", self.name(seat)),
                    Tone::Warning,
                    None,
                );
                if let Some(alive) = self
                    .playing
                    .as_mut()
                    .and_then(|playing| playing.alive.get_mut(seat))
                {
                    *alive = false;
                }
                true
            }
            tournament::Event::Completed { round, replay } => {
                if round.time_limit {
                    self.log(round.tick, "对局达到历史时限", Tone::Warning, None);
                }
                if replay {
                    let mut log = round_log(&round, 0, None);
                    log.text = format!("回放结算 · {}", outcome(&round));
                    self.push_log(log);
                } else {
                    let index = self.history.len();
                    self.push_log(round_log(&round, index, Some(index)));
                    if let Some(winner) =
                        round.winner.and_then(|seat| round.recipe.entries.get(seat))
                    {
                        if let Some(playing) = &mut self.playing {
                            *playing.scores.entry(winner.sha256.clone()).or_default() += 1;
                        }
                    }
                    self.ledger.record(&round);
                    self.history.push(round);
                    if let Err(error) = tournament::save_json(&self.ladder_path(), &self.ledger)
                        .context("同步胜率天梯")
                    {
                        self.error(error);
                    }
                }
                self.show_scores();
                true
            }
        }
    }

    fn show_scores(&self) {
        if let Some(playing) = &self.playing {
            if let Some(recipe) = &playing.recipe {
                let scores: Vec<_> = recipe
                    .entries
                    .iter()
                    .map(|p| playing.scores.get(&p.sha256).copied().unwrap_or(0))
                    .collect();
                battlefield::scores(self.field, &scores);
            }
        }
    }

    fn name(&self, seat: usize) -> String {
        self.playing
            .as_ref()
            .and_then(|p| p.recipe.as_ref())
            .map(|recipe| recipe.name_at(seat))
            .unwrap_or_else(|| format!("选手 {}", seat + 1))
    }

    fn export(&mut self) -> Result<()> {
        let timestamp = SystemTime::now().duration_since(UNIX_EPOCH)?.as_millis();
        let path = tournament::match_folder(&self.data).join(format!("ladder-{timestamp}.csv"));
        self.ledger.export(&path).context("导出胜率天梯")?;
        self.log(
            0,
            format!("已导出 · ladder-{timestamp}.csv"),
            Tone::Blue,
            None,
        );
        self.show_feed();
        Ok(())
    }

    fn ladder_path(&self) -> PathBuf {
        tournament::match_folder(&self.data).join("ladder.json")
    }

    fn error(&mut self, error: anyhow::Error) {
        self.log(0, format!("{error:#}"), Tone::Warning, None);
        self.show_feed();
    }

    fn log(&mut self, tick: u32, text: impl Into<String>, tone: Tone, replay: Option<usize>) {
        self.push_log(Log {
            time: timecode(tick),
            text: text.into(),
            tone,
            replay,
            seed: None,
        });
    }

    fn push_log(&mut self, log: Log) {
        self.logs.push(log);
        if self.tab == Tab::Feed {
            self.dock_scroll = self.dock_max();
        }
    }

    fn show_feed(&mut self) {
        self.tab = Tab::Feed;
        self.dock_scroll = self.dock_max();
    }

    fn sidebar(&self) -> Layout {
        let mut bounds = RECT::default();
        unsafe {
            GetClientRect(self.window, &mut bounds);
        }
        Layout::new(
            Rect::new(
                bounds.right - sidebar::WIDTH,
                HEADER,
                sidebar::WIDTH,
                (bounds.bottom - HEADER).max(1),
            ),
            self.catalog.plugins.len(),
            self.expanded,
            self.tab,
        )
    }

    fn layout(&mut self) {
        let panel = self.sidebar();
        let width = if self.panel_open {
            panel.panel.x
        } else {
            panel.panel.right()
        };
        place(self.field, Rect::new(0, HEADER, width, panel.panel.h));
        place(self.import, Rect::new(14, 9, 124, 30));
        place(self.setup, Rect::new(146, 9, 92, 30));
        place(self.start, Rect::new(246, 9, 102, 30));
        place(
            self.watch_status,
            Rect::new(367, 16, panel.panel.right() - 381, 22),
        );
        set_text(
            self.setup,
            if self.panel_open {
                "收起设置"
            } else {
                "选手设置"
            },
        );
        for (handle, rect) in [(self.budget, panel.budget), (self.rounds, panel.rounds)] {
            if self.panel_open && self.expanded {
                place(handle, rect);
            }
            unsafe {
                ShowWindow(
                    handle,
                    if self.panel_open && self.expanded {
                        SW_SHOW
                    } else {
                        SW_HIDE
                    },
                );
            }
            enable(handle, !self.busy());
        }
        enable(self.start, !self.busy() && self.ready());
        enable(self.import, !self.busy());
        self.roster_scroll = self.roster_scroll.min(self.roster_max());
        self.dock_scroll = self.dock_scroll.min(self.dock_max());
        if !self.panel_open {
            self.hits.clear();
        }
        self.invalidate_panel();
    }

    fn invalidate_panel(&self) {
        let panel = self.sidebar().panel;
        let bounds = RECT {
            left: panel.x,
            top: panel.y,
            right: panel.right(),
            bottom: panel.bottom(),
        };
        unsafe {
            InvalidateRect(self.window, &bounds, 0);
        }
    }

    fn roster_max(&self) -> usize {
        self.catalog
            .plugins
            .len()
            .div_ceil(2)
            .saturating_sub(sidebar::roster_per_page(self.sidebar()))
    }

    fn dock_max(&self) -> usize {
        let size = if self.tab == Tab::Ladder {
            if self.multiplayer {
                self.ledger.multiplayer_ranked().len()
            } else {
                self.ledger.ranked().len()
            }
        } else {
            self.logs.len()
        };
        size.saturating_sub(sidebar::entries_per_page(self.sidebar(), self.tab))
    }

    fn scroll(&mut self, area: Area, delta: i32) {
        match area {
            Area::Roster => {
                self.roster_scroll = self
                    .roster_scroll
                    .saturating_add_signed(delta as isize)
                    .min(self.roster_max())
            }
            Area::Dock => {
                self.dock_scroll = self
                    .dock_scroll
                    .saturating_add_signed(delta as isize)
                    .min(self.dock_max())
            }
        }
        self.focus = None;
    }

    fn move_focus(&mut self, forward: bool) {
        let current = self
            .focus
            .and_then(|wanted| self.hits.iter().position(|&(_, action)| action == wanted));
        let n = self.hits.len();
        if n > 0 {
            let next = current.map_or(if forward { 0 } else { n - 1 }, |i| {
                if forward {
                    (i + 1) % n
                } else {
                    (i + n - 1) % n
                }
            });
            self.focus = Some(self.hits[next].1);
            self.invalidate_panel();
        }
    }

    fn hit(&self, x: i32, y: i32) -> Option<Action> {
        self.hits
            .iter()
            .rev()
            .find(|(rect, _)| rect.contains(x, y))
            .map(|&(_, action)| action)
    }

    fn paint(&mut self, dc: HDC) {
        let standings = self.ledger.ranked();
        let multiplayer = self.multiplayer.then(|| self.ledger.multiplayer_ranked());
        let picked = self.selected();
        let cards: Vec<_> = self
            .catalog
            .plugins
            .iter()
            .enumerate()
            .map(|(index, plugin)| {
                let selected = picked.iter().position(|p| p == plugin);
                let active = self.playing.as_ref().and_then(|playing| {
                    playing.recipe.as_ref().and_then(|recipe| {
                        let mut seats = recipe
                            .entries
                            .iter()
                            .enumerate()
                            .filter(|(_, p)| *p == plugin);
                        let (first, _) = seats.next()?;
                        let living = playing.alive.get(first).copied().unwrap_or(true)
                            || seats.any(|(i, _)| playing.alive.get(i).copied().unwrap_or(true));
                        Some((first, living))
                    })
                });
                let name = if self
                    .catalog
                    .plugins
                    .iter()
                    .filter(|p| p.display_name() == plugin.display_name())
                    .count()
                    > 1
                {
                    plugin.label()
                } else {
                    plugin.display_name().to_owned()
                };
                let rank = standings
                    .iter()
                    .take(3)
                    .position(|row| row.digest == plugin.sha256)
                    .map(|i| i + 1);
                Card {
                    name,
                    selected: selected.is_some(),
                    playing: active.is_some(),
                    out: active.is_some_and(|(_, alive)| !alive),
                    allowed: self.allowed(plugin),
                    rank,
                    slot: active.map(|(seat, _)| seat).or(selected).unwrap_or(index),
                }
            })
            .collect();
        self.hits = sidebar::paint(
            dc,
            self.sidebar(),
            &self.fonts,
            sidebar::View {
                mode: self.settings.mode,
                state: self.playing.as_ref().map(|p| p.state),
                exporting: self.playing.as_ref().is_some_and(|p| p.exporting),
                busy: self.busy(),
                ready: self.ready(),
                selected: picked.len(),
                cards: &cards,
                expanded: self.expanded,
                budget: &get_text(self.budget),
                seed: self.last_seed,
                tab: self.tab,
                standings: multiplayer.as_deref().unwrap_or(&standings),
                multiplayer: self.multiplayer,
                logs: &self.logs,
                roster_scroll: self.roster_scroll,
                dock_scroll: self.dock_scroll,
                focus: self.focus,
            },
        );
        if self
            .focus
            .is_some_and(|focus| !self.hits.iter().any(|&(_, action)| action == focus))
        {
            self.focus = None;
        }
    }
}

fn timecode(tick: u32) -> String {
    let seconds = tick / TICK_HZ;
    format!("{:02}:{:02}", seconds / 60, seconds % 60)
}

fn outcome(round: &Round) -> String {
    if !round.valid {
        return "无效对局".to_owned();
    }
    round
        .winner
        .and_then(|seat| round.recipe.entries.get(seat))
        .map_or("平局".to_owned(), |winner| {
            format!("{} 胜", winner.display_name())
        })
}

fn fill_archive_names(recipe: &mut Recipe, catalog: &Catalog) {
    for plugin in &mut recipe.entries {
        if plugin.archive_name.is_none() {
            if let Some(installed) = catalog
                .plugins
                .iter()
                .find(|installed| *installed == plugin)
            {
                plugin.archive_name.clone_from(&installed.archive_name);
            }
        }
    }
}

fn choose_video(window: HWND, folder: &Path, index: usize, seed: u32) -> Result<Option<PathBuf>> {
    use std::os::windows::ffi::OsStrExt;

    let mut path = vec![0; 32_768];
    let name = wide(&format!("Tank-AI-Arena-{}-Seed-{seed}.mp4", index + 1));
    path[..name.len()].copy_from_slice(&name);
    let filter = wide("MP4 视频\0*.mp4\0");
    let extension = wide("mp4");
    let title = wide("保存回放视频");
    let initial: Vec<_> = folder.as_os_str().encode_wide().chain([0]).collect();
    let mut dialog = OPENFILENAMEW {
        lStructSize: std::mem::size_of::<OPENFILENAMEW>() as u32,
        hwndOwner: window,
        lpstrFilter: filter.as_ptr(),
        lpstrFile: path.as_mut_ptr(),
        nMaxFile: path.len() as u32,
        lpstrInitialDir: initial.as_ptr(),
        lpstrDefExt: extension.as_ptr(),
        lpstrTitle: title.as_ptr(),
        Flags: OFN_PATHMUSTEXIST | OFN_NOCHANGEDIR | OFN_OVERWRITEPROMPT,
        ..Default::default()
    };
    if unsafe { GetSaveFileNameW(&mut dialog) } == 0 {
        let error = unsafe { CommDlgExtendedError() };
        ensure!(error == 0, "无法打开视频保存窗口 ({error})");
        return Ok(None);
    }
    let end = path
        .iter()
        .position(|&c| c == 0)
        .context("无效的保存路径")?;
    let path = PathBuf::from(OsString::from_wide(&path[..end]));
    ensure!(
        path.extension()
            .is_some_and(|ext| ext.eq_ignore_ascii_case("mp4")),
        "请选择 .mp4 视频文件名"
    );
    Ok(Some(path))
}

fn round_log(round: &Round, index: usize, replay: Option<usize>) -> Log {
    Log {
        time: timecode(round.tick),
        tone: if round.winner.is_some() {
            Tone::Win
        } else {
            Tone::Quiet
        },
        text: format!("第 {} 局 · {}", index + 1, outcome(round)),
        replay,
        seed: Some(round.recipe.seed),
    }
}

fn open_folder(path: &Path) -> Result<()> {
    let directory = path.to_string_lossy();
    std::process::Command::new("explorer.exe")
        .arg(directory.strip_prefix(r"\\?\").unwrap_or(&directory))
        .spawn()
        .map(|_| ())
        .context("打开赛果文件夹")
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

pub(crate) fn wide(value: &str) -> Vec<u16> {
    value.encode_utf16().chain([0]).collect()
}

fn control(parent: HWND, class: &str, text: &str, style: u32, id: usize) -> HWND {
    unsafe {
        let handle = CreateWindowExW(
            0,
            wide(class).as_ptr(),
            wide(text).as_ptr(),
            WS_CHILD | WS_VISIBLE | style,
            0,
            0,
            0,
            0,
            parent,
            id as HMENU,
            null_mut(),
            null(),
        );
        if !handle.is_null() {
            SendMessageW(
                handle,
                WM_SETFONT,
                GetStockObject(DEFAULT_GUI_FONT) as WPARAM,
                1,
            );
        }
        handle
    }
}

fn place(handle: HWND, rect: Rect) {
    unsafe {
        MoveWindow(handle, rect.x, rect.y, rect.w.max(1), rect.h.max(1), 1);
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
        EnableWindow(handle, i32::from(enabled));
    }
}

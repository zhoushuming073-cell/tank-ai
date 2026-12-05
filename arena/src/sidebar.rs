use std::ptr::null_mut;

use windows_sys::Win32::Foundation::{COLORREF, RECT};
use windows_sys::Win32::Graphics::Gdi::*;

use crate::battlefield::COLORS;
use crate::tournament::{percent, Mode, Standing, State};

pub const WIDTH: i32 = 360;
const PAPER: u32 = 0xF5F6F8;
const WHITE: u32 = 0xFFFFFF;
const LINE: u32 = 0xE2E8F0;
const INK: u32 = 0x0F172A;
const MUTED: u32 = 0x526178;
const BLUE: u32 = 0x2563EB;
const BLUE_INK: u32 = 0x1D4ED8;
const RED: u32 = 0xB91C1C;
const SOFT_BLUE: u32 = 0xEAF1FF;

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Tab {
    Ladder,
    Feed,
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Area {
    Roster,
    Dock,
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Action {
    Mode(Mode),
    Start,
    Stop,
    Plugin(usize),
    SelectAll,
    SelectNone,
    Rules,
    Save,
    Open,
    Tab(Tab),
    ToggleMultiplayer,
    Reset,
    Export,
    Replay(usize),
    SaveReplay(usize),
    Scroll(Area, i32),
}

#[derive(Clone, Copy, Default)]
pub struct Rect {
    pub x: i32,
    pub y: i32,
    pub w: i32,
    pub h: i32,
}

impl Rect {
    pub const fn new(x: i32, y: i32, w: i32, h: i32) -> Self {
        Self { x, y, w, h }
    }
    pub fn right(self) -> i32 {
        self.x + self.w
    }
    pub fn bottom(self) -> i32 {
        self.y + self.h
    }
    pub fn contains(self, x: i32, y: i32) -> bool {
        x >= self.x && x < self.right() && y >= self.y && y < self.bottom()
    }
    pub fn inset(self, x: i32, y: i32) -> Self {
        Self::new(self.x + x, self.y + y, self.w - 2 * x, self.h - 2 * y)
    }
    fn raw(self) -> RECT {
        RECT {
            left: self.x,
            top: self.y,
            right: self.right(),
            bottom: self.bottom(),
        }
    }
}

#[derive(Clone, Copy)]
pub struct Layout {
    pub panel: Rect,
    modes: Rect,
    primary: Rect,
    raffle: Rect,
    pub roster: Rect,
    rules: Rect,
    dock: Rect,
    pub body: Rect,
    pub budget: Rect,
    pub rounds: Rect,
}

impl Layout {
    pub fn new(panel: Rect, cards: usize, expanded: bool, tab: Tab) -> Self {
        let x = panel.x + 12;
        let y = panel.y + 10;
        let w = panel.w - 24;
        let modes = Rect::new(x, y, w, 33);
        let primary = Rect::new(x, modes.bottom() + 8, w, 38);
        let max_roster = ((panel.h - if expanded { 445 } else { 351 }) / 40).clamp(1, 5) * 40;
        let roster_height = (cards.div_ceil(2).max(1) * 40) as i32;
        let roster_h = roster_height.min(max_roster);
        let raffle = Rect::new(x, primary.bottom() + 12, w, 39 + roster_h + 5);
        let roster = Rect::new(x + 8, raffle.y + 39, w - 16, roster_h);
        let rules = Rect::new(x, raffle.bottom() + 8, w, if expanded { 132 } else { 38 });
        let dock_y = rules.bottom() + 10;
        let dock = Rect::new(x, dock_y, w, (panel.bottom() - dock_y - 10).max(1));
        let headings = if tab == Tab::Ladder { 24 } else { 0 };
        let body = Rect::new(
            x + 7,
            dock.y + 38 + headings,
            w - 14,
            (dock.h - 38 - headings - if tab == Tab::Ladder { 44 } else { 7 }).max(0),
        );
        let input = Rect::new(x + 12, rules.y + 63, (w - 33) / 2, 24);
        Self {
            panel,
            modes,
            primary,
            raffle,
            roster,
            rules,
            dock,
            body,
            budget: input,
            rounds: Rect {
                x: input.right() + 9,
                ..input
            },
        }
    }

    pub fn scroll_area(&self, x: i32, y: i32) -> Option<Area> {
        if self.roster.contains(x, y) {
            Some(Area::Roster)
        } else if self.dock.contains(x, y) {
            Some(Area::Dock)
        } else {
            None
        }
    }
}

pub struct Card {
    pub name: String,
    pub selected: bool,
    pub out: bool,
    pub playing: bool,
    pub allowed: bool,
    pub rank: Option<usize>,
    pub slot: usize,
}

#[derive(Clone, Copy)]
pub enum Tone {
    Blue,
    Kill,
    Suicide,
    Warning,
    Win,
    Quiet,
}

impl Tone {
    fn color(self) -> u32 {
        match self {
            Self::Blue => BLUE_INK,
            Self::Kill => 0xB45309,
            Self::Suicide => 0xB91C1C,
            Self::Warning => 0x92400E,
            Self::Win => 0x047857,
            Self::Quiet => MUTED,
        }
    }
}

pub struct Log {
    pub time: String,
    pub text: String,
    pub tone: Tone,
    pub replay: Option<usize>,
    pub seed: Option<u32>,
}

pub struct View<'a> {
    pub mode: Mode,
    pub state: Option<State>,
    pub exporting: bool,
    pub busy: bool,
    pub ready: bool,
    pub selected: usize,
    pub cards: &'a [Card],
    pub expanded: bool,
    pub budget: &'a str,
    pub seed: Option<u32>,
    pub tab: Tab,
    pub standings: &'a [&'a Standing],
    pub multiplayer: bool,
    pub logs: &'a [Log],
    pub roster_scroll: usize,
    pub dock_scroll: usize,
    pub focus: Option<Action>,
}

pub struct Fonts {
    regular: HFONT,
    strong: HFONT,
    small: HFONT,
}

impl Fonts {
    pub fn new() -> Self {
        let font = |height, weight| unsafe {
            CreateFontW(
                height,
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
                CLEARTYPE_QUALITY as u32,
                0,
                crate::desktop::wide("Microsoft YaHei UI").as_ptr(),
            )
        };
        Self {
            regular: font(-13, 400),
            strong: font(-13, 700),
            small: font(-11, 400),
        }
    }

    pub fn input(&self) -> HFONT {
        self.regular
    }
}

impl Drop for Fonts {
    fn drop(&mut self) {
        for font in [self.regular, self.strong, self.small] {
            unsafe {
                DeleteObject(font);
            }
        }
    }
}

pub fn entries_per_page(layout: Layout, tab: Tab) -> usize {
    (layout.body.h / if tab == Tab::Ladder { 33 } else { 32 }).max(1) as usize
}

pub fn roster_per_page(layout: Layout) -> usize {
    (layout.roster.h / 40).max(1) as usize
}

pub fn paint(target: HDC, layout: Layout, fonts: &Fonts, v: View<'_>) -> Vec<(Rect, Action)> {
    let Layout {
        panel,
        modes,
        primary,
        raffle,
        roster,
        rules,
        dock,
        body,
        ..
    } = layout;
    let (dc, bitmap, previous) = unsafe {
        let dc = CreateCompatibleDC(target);
        let bitmap = CreateCompatibleBitmap(target, panel.w, panel.h.max(1));
        let previous = SelectObject(dc, bitmap);
        SetViewportOrgEx(dc, -panel.x, -panel.y, null_mut());
        SetBkMode(dc, TRANSPARENT as i32);
        (dc, bitmap, previous)
    };
    let mut p = Paint {
        dc,
        fonts,
        focus: v.focus,
        actions: Vec::new(),
    };
    p.fill(panel, PAPER);
    p.fill(Rect::new(panel.x, panel.y, 1, panel.h), LINE);

    p.round(modes, WHITE, LINE, 8);
    for (index, (mode, name)) in [
        (Mode::Watch, "单局观战"),
        (Mode::Ranked, "多局排位"),
        (Mode::Cycle, "1v1 循环"),
    ]
    .into_iter()
    .enumerate()
    {
        let segment = column(modes.inset(2, 2), index as i32, 3, 0);
        let selected = mode == v.mode;
        if selected {
            p.round(segment, SOFT_BLUE, SOFT_BLUE, 6);
        }
        p.text(
            segment,
            name,
            if selected {
                BLUE_INK
            } else if v.busy {
                MUTED
            } else {
                INK
            },
            if selected {
                fonts.strong
            } else {
                fonts.regular
            },
            DT_CENTER,
        );
        if !v.busy {
            p.hit(segment, Action::Mode(mode));
        }
    }
    let running = matches!(v.state, Some(State::Running | State::Paused));
    let main = if running {
        Rect {
            w: primary.w * 2 / 3 - 2,
            ..primary
        }
    } else {
        primary
    };
    let title = match v.state {
        Some(State::Running) if v.exporting => "Ⅱ  暂停导出",
        Some(State::Paused) if v.exporting => "▶  继续导出",
        Some(State::Running) => "Ⅱ  暂停",
        Some(State::Paused) => "▶  继续",
        Some(State::Stopped) => "正在停止…",
        None if v.busy => "正在导入…",
        None => "▶  开始比赛",
    };
    let available = running || (!v.busy && v.ready);
    p.button(
        main,
        title,
        Action::Start,
        if available { BLUE } else { 0xCBD5E1 },
        if available { WHITE } else { 0x334155 },
        available,
    );
    if running {
        p.button(
            Rect::new(
                main.right() + 8,
                main.y,
                primary.right() - main.right() - 8,
                main.h,
            ),
            "■  停止",
            Action::Stop,
            WHITE,
            RED,
            true,
        );
    }

    p.round(raffle, WHITE, LINE, 8);
    let title = format!("参赛选手（已选 {}/10）", v.selected);
    p.text(
        Rect::new(raffle.x + 11, raffle.y + 4, raffle.w - 105, 30),
        &title,
        INK,
        fonts.strong,
        DT_LEFT,
    );
    for (i, (name, action)) in [("全选", Action::SelectAll), ("清空", Action::SelectNone)]
        .into_iter()
        .enumerate()
    {
        let r = Rect::new(raffle.right() - 86 + i as i32 * 40, raffle.y + 5, 37, 27);
        p.text(
            r,
            name,
            if v.busy { MUTED } else { BLUE_INK },
            fonts.regular,
            DT_CENTER,
        );
        if !v.busy {
            p.hit(r, action);
        }
    }
    let roster_page = roster_per_page(layout);
    let roster_total = v.cards.len().div_ceil(2);
    let viewport = Rect {
        w: roster.w - if roster_total > roster_page { 7 } else { 0 },
        ..roster
    };
    if v.cards.is_empty() {
        p.text(
            roster,
            "导入选手 ZIP 后即可上场",
            MUTED,
            fonts.regular,
            DT_CENTER,
        );
    }
    for (index, card) in v
        .cards
        .iter()
        .enumerate()
        .skip(v.roster_scroll * 2)
        .take(roster_page * 2)
    {
        let offset = index - v.roster_scroll * 2;
        let row = Rect::new(
            viewport.x,
            viewport.y + (offset / 2) as i32 * 40,
            viewport.w,
            34,
        );
        let r = column(row, (offset % 2) as i32, 2, 8);
        let color = COLORS[card.slot % COLORS.len()];
        let active = (card.selected || card.playing) && !card.out;
        p.round(
            r,
            if active { WHITE } else { 0xF1F4F8 },
            if active { color } else { LINE },
            8,
        );
        p.round(
            Rect::new(r.x, r.y + 3, 4, r.h - 6),
            if card.out || !card.allowed {
                0x94A3B8
            } else {
                color
            },
            if card.out || !card.allowed {
                0x94A3B8
            } else {
                color
            },
            4,
        );
        if active {
            let check = Rect::new(r.x + 10, r.y + 10, 14, 14);
            p.round(check, color, color, 4);
            p.text(check, "✓", WHITE, fonts.small, DT_CENTER);
        }
        let badge = if card.out {
            Some(("OUT".to_owned(), 0xE2E8F0, MUTED))
        } else {
            card.rank.map(|rank| {
                (
                    format!("NO.{rank}"),
                    [0xFEF3C7, 0xE8EDF5, 0xFFEDD5][rank - 1],
                    [0x854D0E, 0x334155, 0x9A3412][rank - 1],
                )
            })
        };
        if let Some((label, bg, ink)) = &badge {
            let tag = Rect::new(r.right() - 37, r.y + 8, 32, 18);
            p.round(tag, *bg, *bg, 5);
            p.text(tag, label, *ink, fonts.small, DT_CENTER);
        }
        let start = if active { 28 } else { 12 };
        p.player_name(
            Rect::new(
                r.x + start,
                r.y,
                r.w - start - if badge.is_some() { 40 } else { 6 },
                r.h,
            ),
            &card.name,
            if active { INK } else { MUTED },
            if active { fonts.strong } else { fonts.regular },
        );
        if !v.busy && card.allowed {
            p.hit(r, Action::Plugin(index));
        }
    }
    p.scrollbar(
        roster,
        v.roster_scroll,
        roster_page,
        roster_total,
        Area::Roster,
    );

    p.round(rules, WHITE, LINE, 8);
    let seed = v.seed.map_or("自动".to_owned(), |seed| seed.to_string());
    let summary = format!("⚙  规则配置 · Seed {seed} · {}ms", v.budget);
    let head = Rect::new(rules.x + 1, rules.y + 1, rules.w - 2, 36);
    p.text(
        Rect::new(head.x + 11, head.y, head.w - 40, head.h),
        &summary,
        INK,
        fonts.regular,
        DT_LEFT,
    );
    p.text(
        Rect::new(head.right() - 30, head.y, 24, head.h),
        if v.expanded { "⌃" } else { "⌄" },
        MUTED,
        fonts.strong,
        DT_CENTER,
    );
    p.hit(head, Action::Rules);
    if v.expanded {
        p.fill(Rect::new(rules.x + 10, rules.y + 36, rules.w - 20, 1), LINE);
        for (rect, label) in [
            (layout.budget, "每步时限（ms）"),
            (layout.rounds, "多局局数"),
        ] {
            p.text(
                Rect::new(rect.x, rules.y + 40, rect.w, 20),
                label,
                MUTED,
                fonts.small,
                DT_LEFT,
            );
            p.round(
                Rect::new(rect.x - 1, rect.y - 1, rect.w + 2, rect.h + 2),
                WHITE,
                LINE,
                5,
            );
        }
        let row = Rect::new(rules.x + 11, rules.y + 94, rules.w - 22, 28);
        p.button(
            column(row, 0, 2, 8),
            "设为默认",
            Action::Save,
            WHITE,
            if v.busy { MUTED } else { INK },
            !v.busy,
        );
        p.button(
            column(row, 1, 2, 8),
            "打开赛果文件夹",
            Action::Open,
            WHITE,
            INK,
            true,
        );
    }

    p.round(dock, WHITE, LINE, 8);
    let tabs = Rect::new(dock.x + 8, dock.y + 2, 194, 34);
    for (i, (tab, title)) in [(Tab::Ladder, "胜率天梯"), (Tab::Feed, "实时战报")]
        .into_iter()
        .enumerate()
    {
        let r = column(tabs, i as i32, 2, 7);
        let selected = tab == v.tab;
        p.text(
            r,
            title,
            if selected { BLUE_INK } else { MUTED },
            if selected {
                fonts.strong
            } else {
                fonts.regular
            },
            DT_CENTER,
        );
        if selected {
            p.fill(Rect::new(r.x + 5, r.bottom() - 1, r.w - 10, 2), BLUE);
        }
        p.hit(r, Action::Tab(tab));
    }
    p.fill(Rect::new(dock.x + 1, dock.y + 37, dock.w - 2, 1), LINE);
    if v.tab == Tab::Ladder {
        let toggle = Rect::new(dock.right() - 85, dock.y + 7, 75, 24);
        p.button(
            toggle,
            if v.multiplayer {
                "返回胜率"
            } else {
                "混战排位"
            },
            Action::ToggleMultiplayer,
            SOFT_BLUE,
            BLUE_INK,
            true,
        );
    }
    let page = entries_per_page(layout, v.tab);
    let total = if v.tab == Tab::Ladder {
        v.standings.len()
    } else {
        v.logs.len()
    };
    if v.tab == Tab::Ladder {
        p.ladder(layout, &v, page);
    } else {
        p.feed(layout, &v, page);
    }
    p.scrollbar(body, v.dock_scroll, page, total, Area::Dock);
    unsafe {
        BitBlt(
            target, panel.x, panel.y, panel.w, panel.h, dc, panel.x, panel.y, SRCCOPY,
        );
        SelectObject(dc, previous);
        DeleteObject(bitmap);
        DeleteDC(dc);
    }
    p.actions
}

fn column(r: Rect, index: i32, count: i32, gap: i32) -> Rect {
    let width = r.w - (count - 1) * gap;
    let left = width * index / count;
    Rect::new(
        r.x + left + index * gap,
        r.y,
        width * (index + 1) / count - left,
        r.h,
    )
}

struct Paint<'a> {
    dc: HDC,
    fonts: &'a Fonts,
    focus: Option<Action>,
    actions: Vec<(Rect, Action)>,
}

impl Paint<'_> {
    fn fill(&self, r: Rect, shade: u32) {
        unsafe {
            SetDCBrushColor(self.dc, color(shade));
            FillRect(self.dc, &r.raw(), GetStockObject(DC_BRUSH));
        }
    }

    fn round(&self, r: Rect, fill: u32, edge: u32, radius: i32) {
        unsafe {
            let brush = SelectObject(self.dc, GetStockObject(DC_BRUSH));
            let pen = SelectObject(self.dc, GetStockObject(DC_PEN));
            SetDCBrushColor(self.dc, color(fill));
            SetDCPenColor(self.dc, color(edge));
            RoundRect(
                self.dc,
                r.x,
                r.y,
                r.right(),
                r.bottom(),
                radius * 2,
                radius * 2,
            );
            SelectObject(self.dc, pen);
            SelectObject(self.dc, brush);
        }
    }

    fn text(&self, r: Rect, value: &str, shade: u32, font: HFONT, align: u32) {
        if r.w <= 0 || r.h <= 0 {
            return;
        }
        let units: Vec<_> = value.encode_utf16().collect();
        unsafe {
            let previous = SelectObject(self.dc, font);
            SetTextColor(self.dc, color(shade));
            DrawTextW(
                self.dc,
                units.as_ptr(),
                units.len() as i32,
                &mut r.raw(),
                align | DT_SINGLELINE | DT_VCENTER | DT_NOPREFIX | DT_END_ELLIPSIS,
            );
            SelectObject(self.dc, previous);
        }
    }

    fn player_name(&self, r: Rect, name: &str, shade: u32, font: HFONT) {
        let fits = |name: &str, font: HFONT| unsafe {
            let previous = SelectObject(self.dc, font);
            let text: Vec<_> = name.encode_utf16().collect();
            let mut size = windows_sys::Win32::Foundation::SIZE::default();
            GetTextExtentPoint32W(self.dc, text.as_ptr(), text.len() as i32, &mut size);
            SelectObject(self.dc, previous);
            size.cx <= r.w
        };
        if fits(name, font) {
            self.text(r, name, shade, font, DT_LEFT);
        } else if fits(name, self.fonts.small) {
            self.text(r, name, shade, self.fonts.small, DT_LEFT);
        } else if let Some((first, last)) = name
            .char_indices()
            .skip(1)
            .map(|(index, _)| name.split_at(index))
            .filter(|(first, last)| {
                fits(first.trim_end(), self.fonts.small)
                    && fits(last.trim_start(), self.fonts.small)
            })
            .max_by_key(|(first, _)| (first.ends_with([' ', '-', '_']), first.len()))
        {
            let h = 14;
            let y = r.y + (r.h - 2 * h) / 2;
            self.text(
                Rect { y, h, ..r },
                first.trim_end().trim_end_matches('·').trim_end(),
                shade,
                self.fonts.small,
                DT_LEFT,
            );
            self.text(
                Rect { y: y + h, h, ..r },
                last.trim_start(),
                shade,
                self.fonts.small,
                DT_LEFT,
            );
        } else {
            self.text(r, name, shade, self.fonts.small, DT_LEFT);
        }
    }

    fn button(&mut self, r: Rect, label: &str, action: Action, fill: u32, ink: u32, enabled: bool) {
        self.round(r, fill, if fill == WHITE { LINE } else { fill }, 8);
        self.text(r.inset(5, 0), label, ink, self.fonts.strong, DT_CENTER);
        if enabled {
            self.hit(r, action);
        }
    }

    fn hit(&mut self, r: Rect, action: Action) {
        if self.focus == Some(action) {
            unsafe {
                DrawFocusRect(self.dc, &r.inset(3, 3).raw());
            }
        }
        self.actions.push((r, action));
    }

    fn scrollbar(&mut self, r: Rect, offset: usize, page: usize, total: usize, area: Area) {
        if total <= page || r.h < 15 {
            return;
        }
        let track = Rect::new(r.right() - 4, r.y + 2, 4, r.h - 4);
        self.round(track, 0xEEF2F7, 0xEEF2F7, 2);
        let size = (track.h * page as i32 / total as i32).clamp(14, track.h);
        let top = track.y + (track.h - size) * offset as i32 / (total - page) as i32;
        self.round(
            Rect::new(track.x, top, track.w, size),
            0x94A3B8,
            0x94A3B8,
            2,
        );
        if top > track.y {
            self.hit(
                Rect::new(track.x, track.y, track.w + 1, top - track.y),
                Action::Scroll(area, -(page as i32)),
            );
        }
        if top + size < track.bottom() {
            self.hit(
                Rect::new(
                    track.x,
                    top + size,
                    track.w + 1,
                    track.bottom() - top - size,
                ),
                Action::Scroll(area, page as i32),
            );
        }
    }

    fn ladder(&mut self, layout: Layout, v: &View<'_>, page: usize) {
        let body = layout.body;
        let h = Rect::new(body.x, body.y - 22, body.w, 21);
        self.round(h, PAPER, PAPER, 5);
        let (x, labels): (&[i32], &[&str]) = if v.multiplayer {
            (
                &[0, 29, 151, 204, 264, 316],
                &["排名", "选手", "Elo", "累计积分", "混战场次"],
            )
        } else {
            (
                &[0, 29, 125, 180, 229, 279, 316],
                &["排名", "选手", "胜率", "胜/平/负", "场均击杀", "自爆率"],
            )
        };
        let cell = |r: Rect, i: usize| Rect::new(r.x + x[i], r.y, x[i + 1] - x[i], r.h);
        for (i, label) in labels.iter().enumerate() {
            self.text(
                cell(h, i),
                label,
                MUTED,
                self.fonts.small,
                if i == 1 { DT_LEFT } else { DT_CENTER },
            );
        }
        if v.standings.is_empty() {
            self.text(
                Rect::new(body.x, body.y, body.w, body.h.min(66)),
                if v.multiplayer {
                    "完成一场 3–10 台混战后生成排位"
                } else {
                    "完成一局后显示胜率排行"
                },
                MUTED,
                self.fonts.regular,
                DT_CENTER,
            );
        }
        for (i, row) in v
            .standings
            .iter()
            .enumerate()
            .skip(v.dock_scroll)
            .take(page)
        {
            let r = Rect::new(
                body.x,
                body.y + (i - v.dock_scroll) as i32 * 33,
                body.w - 6,
                33,
            );
            if r.bottom() > body.bottom() {
                break;
            }
            self.fill(Rect::new(r.x, r.bottom() - 1, r.w, 1), LINE);
            self.text(
                cell(r, 0),
                &(i + 1).to_string(),
                INK,
                self.fonts.small,
                DT_CENTER,
            );
            let name = cell(r, 1);
            let dot = COLORS[row.color_slot % COLORS.len()];
            self.round(Rect::new(name.x, name.y + 13, 7, 7), dot, dot, 4);
            let (base, _) = row.name.rsplit_once("  ·  v").unwrap_or((&row.name, ""));
            let versions = v
                .standings
                .iter()
                .filter(|other| {
                    other
                        .name
                        .rsplit_once("  ·  v")
                        .map_or(other.name.as_str(), |(name, _)| name)
                        == base
                })
                .take(2)
                .count();
            self.player_name(
                Rect::new(name.x + 12, name.y, name.w - 15, name.h),
                if versions > 1 { &row.name } else { base },
                INK,
                self.fonts.small,
            );
            if v.multiplayer {
                let stats = &row.multiplayer;
                for (j, value) in [
                    format!("{:.0}", stats.elo),
                    format!("{:.1}", stats.points),
                    stats.rounds.to_string(),
                ]
                .iter()
                .enumerate()
                {
                    self.text(cell(r, j + 2), value, INK, self.fonts.small, DT_CENTER);
                }
                continue;
            }
            let rate = cell(r, 2).inset(4, 0);
            self.text(
                Rect::new(rate.x, rate.y + 2, rate.w, 17),
                &percent(row.rate()),
                INK,
                self.fonts.small,
                DT_LEFT,
            );
            let bar = Rect::new(rate.x, rate.y + 21, rate.w, 4);
            self.round(bar, LINE, LINE, 2);
            let filled = (bar.w as f64 * row.rate()).round() as i32;
            if filled > 0 {
                self.round(Rect { w: filled, ..bar }, BLUE, BLUE, 2);
            }
            let (kills, suicides) = row
                .combat()
                .map_or(("—".to_owned(), "—".to_owned()), |(k, s)| {
                    (format!("{k:.2}"), percent(s))
                });
            for (j, data) in [
                format!("{}/{}/{}", row.wins, row.draws, row.losses),
                kills,
                suicides,
            ]
            .into_iter()
            .enumerate()
            {
                self.text(cell(r, j + 3), &data, INK, self.fonts.small, DT_CENTER);
            }
        }
        let actions = Rect::new(
            layout.dock.x + 8,
            layout.dock.bottom() - 36,
            layout.dock.w - 16,
            28,
        );
        self.button(
            column(actions, 0, 2, 8),
            "清空榜单",
            Action::Reset,
            WHITE,
            if v.busy { MUTED } else { INK },
            !v.busy,
        );
        self.button(
            column(actions, 1, 2, 8),
            "导出 CSV",
            Action::Export,
            WHITE,
            INK,
            true,
        );
    }

    fn feed(&mut self, layout: Layout, v: &View<'_>, page: usize) {
        let body = layout.body;
        if v.logs.is_empty() {
            self.text(
                Rect::new(body.x, body.y, body.w, body.h.min(66)),
                "开赛后会在此显示战报",
                MUTED,
                self.fonts.regular,
                DT_CENTER,
            );
        }
        for (i, log) in v.logs.iter().enumerate().skip(v.dock_scroll).take(page) {
            let row = Rect::new(
                body.x,
                body.y + (i - v.dock_scroll) as i32 * 32,
                body.w - 7,
                32,
            );
            if row.bottom() > body.bottom() {
                break;
            }
            let tone = log.tone.color();
            self.fill(Rect::new(row.x + 49, row.y, 1, 32), LINE);
            self.round(Rect::new(row.x + 46, row.y + 12, 7, 7), tone, tone, 4);
            self.text(
                Rect::new(row.x, row.y, 42, row.h),
                &log.time,
                MUTED,
                self.fonts.small,
                DT_RIGHT,
            );
            let link = log.replay.is_some() && !v.busy;
            let text = Rect::new(
                row.x + 61,
                row.y,
                row.w - if link { 147 } else { 63 },
                row.h,
            );
            if let Some(seed) = log.seed {
                self.text(
                    Rect {
                        h: 16,
                        y: text.y + 1,
                        ..text
                    },
                    &log.text,
                    tone,
                    self.fonts.small,
                    DT_LEFT,
                );
                self.text(
                    Rect {
                        h: 14,
                        y: text.y + 16,
                        ..text
                    },
                    &format!("Seed {seed}"),
                    MUTED,
                    self.fonts.small,
                    DT_LEFT,
                );
            } else {
                self.text(text, &log.text, tone, self.fonts.small, DT_LEFT);
            }
            if let Some(index) = log.replay.filter(|_| link) {
                let replay = Rect::new(row.right() - 83, row.y, 33, row.h);
                let save = Rect::new(row.right() - 47, row.y, 47, row.h);
                self.text(replay, "回放", BLUE_INK, self.fonts.small, DT_CENTER);
                self.text(save, "保存视频", BLUE_INK, self.fonts.small, DT_CENTER);
                self.hit(
                    Rect::new(row.x, row.y, replay.right() - row.x, row.h),
                    Action::Replay(index),
                );
                self.hit(save, Action::SaveReplay(index));
            }
        }
    }
}

pub const fn color(rgb: u32) -> COLORREF {
    ((rgb & 0xff) << 16) | (rgb & 0xff00) | ((rgb >> 16) & 0xff)
}

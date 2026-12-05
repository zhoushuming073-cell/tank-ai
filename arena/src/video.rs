use std::fs;
use std::os::windows::ffi::OsStrExt;
use std::path::Path;
use std::ptr;
use std::time::Duration;

use anyhow::{ensure, Context, Result};
use tank_ai::MatchUpdate;
use tank_ai_arena::package::Store;
use tank_ai_arena::protocol::TICK_HZ;
use tank_ai_arena::spectator::Update;
use windows::core::{GUID, PCWSTR};
use windows::Win32::Media::MediaFoundation::*;
use windows::Win32::System::Com::{CoInitializeEx, CoUninitialize, COINIT_MULTITHREADED};

use crate::battlefield;
use crate::tournament::{Control, Recipe};

const WIDTH: i32 = 1280;
const HEIGHT: i32 = 720;
const SAMPLE_TIME: i64 = 10_000_000 / TICK_HZ as i64;

struct Com;

impl Com {
    fn start() -> Result<Self> {
        unsafe {
            CoInitializeEx(None, COINIT_MULTITHREADED).ok()?;
        }
        Ok(Self)
    }
}

impl Drop for Com {
    fn drop(&mut self) {
        unsafe {
            CoUninitialize();
        }
    }
}

struct MediaFoundation;

impl MediaFoundation {
    fn start() -> Result<Self> {
        unsafe {
            MFStartup(MF_VERSION, MFSTARTUP_FULL)?;
        }
        Ok(Self)
    }
}

impl Drop for MediaFoundation {
    fn drop(&mut self) {
        unsafe {
            let _ = MFShutdown();
        }
    }
}

struct Writer {
    sink: IMFSinkWriter,
    stream: u32,
    frames: i64,
}

impl Writer {
    fn new(path: &Path) -> Result<Self> {
        let path: Vec<_> = path.as_os_str().encode_wide().chain([0]).collect();
        unsafe {
            let mut attributes = None;
            MFCreateAttributes(&mut attributes, 1)?;
            let attributes = attributes.context("无法初始化视频编码参数")?;
            attributes.SetUINT32(&MF_SINK_WRITER_DISABLE_THROTTLING, 1)?;
            let sink = MFCreateSinkWriterFromURL(PCWSTR(path.as_ptr()), None, &attributes)?;
            let output = media_type(&MFVideoFormat_H264)?;
            output.SetUINT32(&MF_MT_AVG_BITRATE, 2_000_000)?;
            let stream = sink.AddStream(&output)?;
            let input = media_type(&MFVideoFormat_RGB32)?;
            // The positive GDI DIB height makes its pixel rows bottom-up.
            input.SetUINT32(&MF_MT_DEFAULT_STRIDE, (-(WIDTH * 4)) as u32)?;
            sink.SetInputMediaType(stream, &input, None)?;
            sink.BeginWriting()?;
            Ok(Self {
                sink,
                stream,
                frames: 0,
            })
        }
    }

    fn frame(&mut self, pixels: &[u8]) -> Result<()> {
        let length = pixels.len() as u32;
        unsafe {
            let buffer = MFCreateMemoryBuffer(length)?;
            let mut target = ptr::null_mut();
            buffer.Lock(&mut target, None, None)?;
            ptr::copy_nonoverlapping(pixels.as_ptr(), target, pixels.len());
            buffer.Unlock()?;
            buffer.SetCurrentLength(length)?;
            let sample = MFCreateSample()?;
            sample.AddBuffer(&buffer)?;
            sample.SetSampleTime(self.frames * SAMPLE_TIME)?;
            sample.SetSampleDuration(SAMPLE_TIME)?;
            self.sink.WriteSample(self.stream, &sample)?;
        }
        self.frames += 1;
        Ok(())
    }

    fn finish(self) -> Result<()> {
        unsafe {
            self.sink.Finalize()?;
        }
        Ok(())
    }
}

unsafe fn media_type(format: &GUID) -> Result<IMFMediaType> {
    let ratio = |a: u32, b: u32| (u64::from(a) << 32) | u64::from(b);
    unsafe {
        let kind = MFCreateMediaType()?;
        kind.SetGUID(&MF_MT_MAJOR_TYPE, &MFMediaType_Video)?;
        kind.SetGUID(&MF_MT_SUBTYPE, format)?;
        kind.SetUINT32(&MF_MT_INTERLACE_MODE, MFVideoInterlace_Progressive.0 as u32)?;
        kind.SetUINT64(&MF_MT_FRAME_SIZE, ratio(WIDTH as u32, HEIGHT as u32))?;
        kind.SetUINT64(&MF_MT_FRAME_RATE, ratio(TICK_HZ, 1))?;
        kind.SetUINT64(&MF_MT_PIXEL_ASPECT_RATIO, ratio(1, 1))?;
        Ok(kind)
    }
}

pub fn export(
    store: &Store,
    recipe: &Recipe,
    output: &Path,
    control: &Control,
    mut progress: impl FnMut(u32),
) -> Result<()> {
    let _com = Com::start().context("初始化 Windows 视频组件")?;
    let _media = MediaFoundation::start().context("启动 Windows Media Foundation")?;
    let _graphics = battlefield::GdiPlus::start()?;
    let directory = output.parent().context("视频保存路径缺少目录")?;
    let stage = tempfile::Builder::new()
        .prefix(".arena-video-")
        .tempdir_in(directory)?;
    let video = stage.path().join("replay.mp4");
    let work = tempfile::tempdir()?;
    let mut writer = Writer::new(&video).context("初始化 MP4 编码")?;
    let mut capture = battlefield::Capture::new(
        WIDTH,
        HEIGHT,
        (0..recipe.entries.len()).map(|i| recipe.name_at(i)),
    )?;
    let round = recipe.run(store, work.path(), &mut |update| {
        control.wait(Duration::ZERO)?;
        if let Update::Match(MatchUpdate::Frame(view)) = update {
            writer
                .frame(capture.frame(recipe.frame(1, view)))
                .context("写入回放视频")?;
            if view.tick.is_multiple_of(TICK_HZ) {
                progress(view.tick);
            }
        }
        Ok(())
    })?;
    ensure!(writer.frames > 0, "该局没有可导出的比赛画面");
    for tail_tick in 1..=TICK_HZ {
        control.wait(Duration::ZERO)?;
        writer.frame(capture.finish(round.winner, round.tick.saturating_add(tail_tick)))?;
    }
    writer.finish().context("完成 MP4 编码")?;
    control.wait(Duration::ZERO)?;
    fs::rename(&video, output).context("保存回放视频")?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn encodes_and_reads_mp4_video() -> Result<()> {
        let _com = Com::start()?;
        let _media = MediaFoundation::start()?;
        let _graphics = battlefield::GdiPlus::start()?;
        let directory = tempfile::tempdir()?;
        let path = directory.path().join("赛果.mp4");
        let mut writer = Writer::new(&path)?;
        let mut canvas = battlefield::Capture::new(WIDTH, HEIGHT, ["doubao".to_owned()])?;
        let pixels = canvas.finish(None, 0);
        assert_eq!(pixels.len(), (WIDTH * HEIGHT * 4) as usize);
        for _ in 0..TICK_HZ {
            writer.frame(pixels)?;
        }
        writer.finish()?;
        let path: Vec<_> = path.as_os_str().encode_wide().chain([0]).collect();
        unsafe {
            let reader = MFCreateSourceReaderFromURL(PCWSTR(path.as_ptr()), None)
                .context("打开已保存的 MP4")?;
            let stream = MF_SOURCE_READER_FIRST_VIDEO_STREAM.0 as u32;
            let format = reader.GetNativeMediaType(stream, 0)?;
            assert_eq!(format.GetGUID(&MF_MT_SUBTYPE)?, MFVideoFormat_H264);
            let mut sample = None;
            let mut flags = 0;
            reader
                .ReadSample(stream, 0, None, Some(&mut flags), None, Some(&mut sample))
                .context("读取已保存的 MP4 帧")?;
            assert!(sample.is_some());
        }
        Ok(())
    }
}

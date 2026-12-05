use std::fs::File;
use std::io::{self, BufReader, Read, Write};
use std::path::Path;
use std::process::{Child, Command, Stdio};
use std::sync::mpsc::{self, Receiver, SyncSender, TryRecvError};
use std::thread;
use std::time::{Duration, Instant};

use anyhow::{anyhow, bail, ensure, Context, Result};

use crate::protocol::{read_line, Reply, Request, MAX_OBSERVE_BYTES, MAX_REPLY_BYTES};

const STOP_BUDGET: Duration = Duration::from_millis(500);
const LOG_LIMIT: usize = 1024 * 1024;

enum Output {
    Line(Instant, Vec<u8>),
    Error(io::Error),
    Eof,
}

pub(crate) struct Worker {
    child: Child,
    input: SyncSender<Vec<u8>>,
    output: Receiver<Output>,
    #[cfg(windows)]
    job: Option<Job>,
}

impl Worker {
    pub fn start(directory: &Path, log: &Path) -> Result<Self> {
        let log = File::create(log).context("create stderr log")?;
        let executable = directory.join("bot.exe");
        // Local development copies the native binary into this path for integration tests.
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            std::fs::set_permissions(&executable, std::fs::Permissions::from_mode(0o700))?;
        }
        let mut command = Command::new(executable);
        command
            .current_dir(directory)
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped());
        #[cfg(windows)]
        {
            use std::os::windows::process::CommandExt;
            use windows_sys::Win32::System::Threading::CREATE_NO_WINDOW;
            command.creation_flags(CREATE_NO_WINDOW);
        }
        #[cfg(windows)]
        let job = Job::new()?;
        let mut child = command.spawn().context("launch bot.exe")?;
        #[cfg(windows)]
        if let Err(error) = job.attach(&child) {
            let _ = child.kill();
            let _ = child.wait();
            return Err(error);
        }
        let mut stdin = child.stdin.take().expect("piped stdin");
        let stdout = child.stdout.take().expect("piped stdout");
        let stderr = child.stderr.take().expect("piped stderr");
        let (input, messages) = mpsc::sync_channel::<Vec<u8>>(1);
        let (replies, output) = mpsc::sync_channel(3);

        thread::spawn(move || {
            for message in messages {
                if stdin
                    .write_all(&message)
                    .and_then(|_| stdin.flush())
                    .is_err()
                {
                    break;
                }
            }
        });
        thread::spawn(move || {
            let mut reader = BufReader::new(stdout);
            loop {
                match read_line(&mut reader, MAX_REPLY_BYTES) {
                    Ok(Some(line)) => {
                        if replies
                            .try_send(Output::Line(Instant::now(), line))
                            .is_err()
                        {
                            break;
                        }
                    }
                    Ok(None) => {
                        let _ = replies.try_send(Output::Eof);
                        break;
                    }
                    Err(error) => {
                        let _ = replies.try_send(Output::Error(error));
                        break;
                    }
                }
            }
        });
        thread::spawn(move || drain_log(stderr, log));
        Ok(Self {
            child,
            input,
            output,
            #[cfg(windows)]
            job: Some(job),
        })
    }

    pub fn submit(&self, request: &Request<'_>) -> Result<()> {
        match self.output.try_recv() {
            Ok(Output::Line(_, _)) => bail!("unsolicited or duplicate response"),
            Ok(Output::Error(error)) => return Err(error).context("read response"),
            Ok(Output::Eof) | Err(TryRecvError::Disconnected) => bail!("bot exited early"),
            Err(TryRecvError::Empty) => {}
        }
        let mut bytes = serde_json::to_vec(request)?;
        bytes.push(b'\n');
        ensure!(
            bytes.len() <= MAX_OBSERVE_BYTES,
            "request exceeds protocol limit"
        );
        self.input.try_send(bytes).map_err(|error| match error {
            mpsc::TrySendError::Full(_) => anyhow!("bot input pipe is blocked"),
            mpsc::TrySendError::Disconnected(_) => anyhow!("bot closed its input"),
        })
    }

    pub fn receive(&self, deadline: Instant) -> Result<Reply> {
        match self
            .output
            .recv_timeout(deadline.saturating_duration_since(Instant::now()))
        {
            Ok(Output::Line(arrived, line)) => {
                ensure!(arrived <= deadline, "response deadline exceeded");
                serde_json::from_slice(&line).context("invalid response JSON or schema")
            }
            Ok(Output::Error(error)) => Err(error).context("read response"),
            Ok(Output::Eof) | Err(mpsc::RecvTimeoutError::Disconnected) => {
                bail!("bot exited early")
            }
            Err(mpsc::RecvTimeoutError::Timeout) => bail!("response deadline exceeded"),
        }
    }

    pub fn finish(&mut self) -> Result<()> {
        ensure!(self.child.try_wait()?.is_none(), "bot exited before stop");
        self.submit(&Request::Stop)?;
        let deadline = Instant::now() + STOP_BUDGET;
        loop {
            if let Some(status) = self.child.try_wait()? {
                ensure!(status.success(), "bot exited with {status}");
                break;
            }
            ensure!(Instant::now() < deadline, "bot did not exit after stop");
            thread::sleep(Duration::from_millis(5));
        }
        #[cfg(windows)]
        drop(self.job.take());
        match self
            .output
            .recv_timeout(deadline.saturating_duration_since(Instant::now()))
        {
            Ok(Output::Eof) | Err(mpsc::RecvTimeoutError::Disconnected) => Ok(()),
            Ok(Output::Line(_, _)) => bail!("unsolicited response at end of match"),
            Ok(Output::Error(error)) => Err(error).context("read trailing response"),
            Err(mpsc::RecvTimeoutError::Timeout) => bail!("bot left its output pipe open"),
        }
    }
}

impl Drop for Worker {
    fn drop(&mut self) {
        #[cfg(windows)]
        drop(self.job.take());
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

fn drain_log(mut stderr: impl Read, mut log: File) {
    let marker = b"\n[stderr truncated by Arena]\n";
    let mut remaining = LOG_LIMIT - marker.len();
    let mut marked = false;
    let mut buffer = [0; 8192];
    while let Ok(n) = stderr.read(&mut buffer) {
        if n == 0 {
            break;
        }
        let count = n.min(remaining);
        let _ = log.write_all(&buffer[..count]);
        remaining -= count;
        if count < n && !marked {
            let _ = log.write_all(marker);
            marked = true;
        }
    }
}

#[cfg(windows)]
struct Job(windows_sys::Win32::Foundation::HANDLE);

#[cfg(windows)]
impl Job {
    fn new() -> Result<Self> {
        use windows_sys::Win32::System::JobObjects::*;
        // The job handle is private to Arena and closes all assigned processes on drop.
        let handle = unsafe { CreateJobObjectW(std::ptr::null(), std::ptr::null()) };
        if handle.is_null() {
            return Err(io::Error::last_os_error()).context("create bot job object");
        }
        let job = Self(handle);
        let mut limits = JOBOBJECT_EXTENDED_LIMIT_INFORMATION::default();
        limits.BasicLimitInformation.LimitFlags = JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE;
        let result = unsafe {
            SetInformationJobObject(
                job.0,
                JobObjectExtendedLimitInformation,
                (&limits as *const JOBOBJECT_EXTENDED_LIMIT_INFORMATION).cast(),
                std::mem::size_of_val(&limits) as u32,
            )
        };
        if result == 0 {
            return Err(io::Error::last_os_error()).context("configure bot job object");
        }
        Ok(job)
    }

    fn attach(&self, child: &Child) -> Result<()> {
        use std::os::windows::io::AsRawHandle;
        use windows_sys::Win32::System::JobObjects::AssignProcessToJobObject;
        if unsafe { AssignProcessToJobObject(self.0, child.as_raw_handle().cast()) } == 0 {
            return Err(io::Error::last_os_error()).context("assign bot process to job object");
        }
        Ok(())
    }
}

#[cfg(windows)]
impl Drop for Job {
    fn drop(&mut self) {
        unsafe { windows_sys::Win32::Foundation::CloseHandle(self.0) };
    }
}

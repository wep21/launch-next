//! Unix process groups, stable timer ordering, retries and bounded shutdown.
use crate::{Action, Plan, Process, process::valid_key};
use anyhow::{Context, Result, ensure};
use nix::{
    sys::signal::{Signal, killpg},
    unistd::Pid,
};
use std::{
    cmp::Reverse,
    collections::BinaryHeap,
    io::Seek,
    io::{ErrorKind, Read},
    os::unix::{
        net::UnixStream,
        process::{CommandExt, ExitStatusExt},
    },
    process::{Child, Command, Stdio},
    sync::{
        Arc,
        atomic::{AtomicUsize, Ordering},
    },
    thread,
    time::{Duration, Instant},
};

const RETRY_MIN: Duration = Duration::from_millis(10);

pub struct Options {
    pub timeout: Option<Duration>,
    /// Grace period for each of SIGINT and SIGTERM before escalating.
    pub grace: Duration,
    /// Set to the number of a received signal to request shutdown.
    pub interrupt: Arc<AtomicUsize>,
    /// Enable process-wide SIGINT and SIGTERM handlers in standalone executables.
    pub catch_signals: bool,
}

impl Default for Options {
    fn default() -> Self {
        Self {
            timeout: None,
            grace: Duration::from_secs(2),
            interrupt: Arc::default(),
            catch_signals: false,
        }
    }
}

// Register before spawning. A child exiting between try_wait and read leaves
// a byte queued, so short-lived commands don't pay a polling interval.
struct Events {
    reader: UnixStream,
    registrations: Vec<signal_hook::SigId>,
}

impl Events {
    fn new(options: &Options) -> Result<Self> {
        use signal_hook::{
            consts::{SIGCHLD, SIGINT, SIGTERM},
            flag,
            low_level::pipe,
        };
        let (reader, writer) = UnixStream::pair()?;
        let mut events = Self {
            reader,
            registrations: vec![],
        };
        events
            .registrations
            .push(pipe::register(SIGCHLD, writer.try_clone()?)?);
        if options.catch_signals {
            for sig in [SIGINT, SIGTERM] {
                events.registrations.push(flag::register_usize(
                    sig,
                    Arc::clone(&options.interrupt),
                    sig as usize,
                )?);
                events
                    .registrations
                    .push(pipe::register(sig, writer.try_clone()?)?);
            }
        }
        Ok(events)
    }

    fn wait(&mut self, duration: Duration) -> Result<()> {
        if duration.is_zero() {
            return Ok(());
        }
        self.reader.set_read_timeout(Some(duration))?;
        match self.reader.read(&mut [0; 512]) {
            Ok(_) => Ok(()),
            Err(e)
                if matches!(
                    e.kind(),
                    ErrorKind::Interrupted | ErrorKind::TimedOut | ErrorKind::WouldBlock
                ) =>
            {
                Ok(())
            }
            Err(e) => Err(e.into()),
        }
    }
}

impl Drop for Events {
    fn drop(&mut self) {
        for id in self.registrations.drain(..) {
            signal_hook::low_level::unregister(id);
        }
    }
}

#[derive(Debug, PartialEq, Eq)]
pub enum Outcome {
    Finished,
    Failed(i32),
    Interrupted(usize),
    TimedOut,
}

impl Outcome {
    pub fn code(&self) -> u8 {
        match self {
            Self::Finished => 0,
            Self::Failed(n) => (*n).clamp(1, 255) as u8,
            Self::Interrupted(sig) => 128_u8.saturating_add(*sig as u8),
            Self::TimedOut => 124,
        }
    }
}

struct Running {
    child: Child,
    _parameters: Option<tempfile::NamedTempFile>,
    group: Pid,
    index: usize,
    attempt: u32,
}

impl Running {
    fn start(p: &Process, index: usize, attempt: u32) -> Result<Self> {
        let mut cmd = Command::new(&p.program);
        cmd.stdin(Stdio::null()).process_group(0);
        let mut parameters = None;
        if let Some(yaml) = &p.parameter_yaml {
            use std::io::Write;
            let mut file = tempfile::Builder::new()
                .prefix("launch-next-")
                .suffix(".yaml")
                .tempfile()?;
            file.write_all(yaml.as_bytes())?;
            let index = p
                .args
                .iter()
                .position(|a| a == "--ros-args")
                .context("generated parameters require --ros-args")?;
            cmd.args(&p.args[..=index])
                .arg("--params-file")
                .arg(file.path())
                .args(&p.args[index + 1..]);
            parameters = Some(file);
        } else {
            cmd.args(&p.args);
        }
        if let Some(load) = &p.load {
            // An anonymous file avoids argv length limits and a blocking stdin pipe.
            let mut input = tempfile::tempfile()?;
            serde_json::to_writer(&mut input, load)?;
            input.rewind()?;
            cmd.stdin(input);
        }
        if let Some(cwd) = &p.cwd {
            cmd.current_dir(cwd);
        }
        for (key, value) in &p.env {
            match value {
                Some(v) => cmd.env(key, v),
                None => cmd.env_remove(key),
            };
        }
        let child = cmd
            .spawn()
            .with_context(|| format!("starting {} ({})", p.name, p.program.display()))?;
        let group = Pid::from_raw(child.id() as i32);
        eprintln!("[launch-next] {} started pid={group}", p.name);
        Ok(Self {
            child,
            _parameters: parameters,
            group,
            index,
            attempt,
        })
    }

    fn send(&self, signal: Signal) {
        // Only address the dedicated process group created for this child.
        if self.group.as_raw() > 0 {
            let _ = killpg(self.group, signal);
        }
    }
}

impl Drop for Running {
    fn drop(&mut self) {
        // Clean up any descendants of an exited leader, including on error.
        self.send(Signal::SIGKILL);
        let _ = self.child.wait();
    }
}

fn shutdown(children: &mut Vec<Running>, options: &Options, events: &mut Events) {
    for signal in [Signal::SIGINT, Signal::SIGTERM] {
        if children.is_empty() {
            return;
        }
        for item in children.iter() {
            item.send(signal);
        }
        let start = Instant::now();
        loop {
            children.retain_mut(|item| {
                let Ok(Some(status)) = item.child.try_wait() else {
                    return true;
                };
                if killpg(item.group, None).is_ok() {
                    return true;
                }
                if !status.success()
                    && !matches!(status.signal(), Some(n) if n == Signal::SIGINT as i32 || n == Signal::SIGTERM as i32)
                {
                    eprintln!("[launch-next] pid={} {status} during shutdown", item.group);
                }
                false
            });
            if children.is_empty() {
                return;
            }
            if start.elapsed() >= options.grace {
                break;
            }
            let wait = Duration::from_millis(20).min(options.grace.saturating_sub(start.elapsed()));
            if events.wait(wait).is_err() {
                thread::sleep(wait);
            }
        }
    }
    // Drop sends the final SIGKILL and reaps each direct child.
    for item in children.drain(..) {
        eprintln!("[launch-next] forcing shutdown of group {}", item.group);
    }
}

fn schedule(
    plan: &Plan,
    options: &Options,
    children: &mut Vec<Running>,
    events: &mut Events,
) -> Result<Outcome> {
    let mut queue = BinaryHeap::new();
    for (index, step) in plan.steps.iter().enumerate() {
        if let Action::Process(p) = &step.action {
            if p.load.is_some() {
                ensure!(
                    crate::packages::runnable(&p.program),
                    "missing or non-executable {}. Build launch-next-ros alongside the launcher or set LAUNCH_NEXT_ROS",
                    p.program.display()
                );
            }
            ensure!(!p.program.as_os_str().is_empty(), "empty program");
            ensure!(
                p.args.iter().all(|arg| !arg.contains('\0')),
                "NUL in argv for {}",
                p.name
            );
            for (key, value) in &p.env {
                valid_key(key)?;
                ensure!(
                    !value.as_ref().is_some_and(|v| v.contains('\0')),
                    "NUL in environment for {}",
                    p.name
                );
            }
        }
        queue.push(Reverse((step.after, index, 0_u32)));
    }

    let mut result = Outcome::Finished;
    let start = Instant::now();
    while !queue.is_empty() || !children.is_empty() {
        let sig = options.interrupt.load(Ordering::Relaxed);
        if sig != 0 {
            return Ok(Outcome::Interrupted(sig));
        }
        let now = start.elapsed();
        if options.timeout.is_some_and(|limit| now >= limit) {
            return Ok(Outcome::TimedOut);
        }
        if let Some(&Reverse((when, index, attempt))) = queue.peek()
            && when <= now
        {
            queue.pop();
            match &plan.steps[index].action {
                Action::Process(p) => children.push(Running::start(p, index, attempt)?),
                Action::Log { level, message } => eprintln!("[{level}] {message}"),
                Action::Shutdown { reason } => {
                    eprintln!("[launch-next] {reason}");
                    return Ok(result);
                }
            }
            continue;
        }

        let mut i = 0;
        while i < children.len() {
            let Some(status) = children[i].child.try_wait()? else {
                i += 1;
                continue;
            };
            let child = children.swap_remove(i);
            let Action::Process(spec) = &plan.steps[child.index].action else {
                unreachable!()
            };
            eprintln!("[launch-next] {} {status}", spec.name);
            if !spec.shutdown_on_exit
                && let Some(retry) = &spec.respawn
                && retry.max_retries.is_none_or(|max| child.attempt < max)
            {
                let at = start
                    .elapsed()
                    .checked_add(retry.delay.max(RETRY_MIN))
                    .context("retry time overflow")?;
                queue.push(Reverse((at, child.index, child.attempt.saturating_add(1))));
                continue;
            }
            if !status.success() && result == Outcome::Finished {
                result =
                    Outcome::Failed(status.code().unwrap_or(128 + status.signal().unwrap_or(1)));
            }
            if spec.shutdown_on_exit || (spec.load.is_some() && !status.success()) {
                return Ok(result);
            }
        }
        if queue.is_empty() && children.is_empty() {
            break;
        }
        let now = start.elapsed();
        // Programmatic cancellation via the atomic flag has no associated FD.
        let mut wait = Duration::from_millis(250);
        if let Some(Reverse((when, ..))) = queue.peek() {
            wait = wait.min(when.saturating_sub(now));
        }
        if let Some(timeout) = options.timeout {
            wait = wait.min(timeout.saturating_sub(now));
        }
        events.wait(wait)?;
    }
    Ok(result)
}

/// Execute a plan. Always shut down and reap remaining process groups on return.
pub fn run(plan: &Plan, options: &Options) -> Result<Outcome> {
    let mut children = Vec::new();
    let mut events = Events::new(options)?;
    let status = schedule(plan, options, &mut children, &mut events);
    shutdown(&mut children, options, &mut events);
    status
}

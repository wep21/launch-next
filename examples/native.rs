//! A launch written directly in Rust.
use launch_next::{Action, Options, Plan, Process, run};
use std::{process::ExitCode, time::Duration};

fn main() -> anyhow::Result<ExitCode> {
    let mut plan = Plan::default();
    let mut worker = Process::new("sleep");
    worker.args.push("10".into());
    plan.push(Duration::ZERO, Action::Process(worker));
    plan.push(
        Duration::from_millis(100),
        Action::Shutdown {
            reason: "native launch complete".into(),
        },
    );
    let options = Options {
        catch_signals: true,
        ..Options::default()
    };
    Ok(ExitCode::from(run(&plan, &options)?.code()))
}

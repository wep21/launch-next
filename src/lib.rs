//! Plan declarative launches without executing them, then supervise the plan.
#![forbid(unsafe_code)]

mod components;
mod demos;
mod frontend;
mod packages;
mod parameters;
mod planner;
mod process;
#[cfg(feature = "python-syntax")]
mod python;
mod runtime;
mod substitution;

use serde::Serialize;
use std::{collections::BTreeMap, path::PathBuf, time::Duration};

pub use components::{Component, Load};
pub use frontend::{Argument, arguments};
pub use packages::Packages;
pub use planner::Launcher;
pub use runtime::{Options, Outcome, run};

/// An ordered list of events relative to the start of a launch.
#[derive(Clone, Debug, Default, Serialize)]
pub struct Plan {
    pub files: Vec<PathBuf>,
    pub steps: Vec<Step>,
}

impl Plan {
    pub fn push(&mut self, after: Duration, action: Action) {
        self.steps.push(Step { after, action });
    }
}

#[derive(Clone, Debug, Serialize)]
pub struct Step {
    pub after: Duration,
    #[serde(flatten)]
    pub action: Action,
}

#[derive(Clone, Debug, Serialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum Action {
    Log { level: String, message: String },
    Process(Process),
    Shutdown { reason: String },
}

#[derive(Clone, Debug, Serialize)]
pub struct Process {
    pub name: String,
    pub program: PathBuf,
    pub args: Vec<String>,
    /// Overrides only. None removes an inherited variable.
    pub env: BTreeMap<String, Option<String>>,
    pub cwd: Option<PathBuf>,
    pub shutdown_on_exit: bool,
    pub respawn: Option<Respawn>,
    /// A one-shot LoadNode client. Delivered on stdin to the native ROS helper.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub load: Option<Load>,
    /// Resolved ROS parameter YAML, materialized only while this process runs.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub parameter_yaml: Option<String>,
}

impl Process {
    pub fn new(program: impl Into<PathBuf>) -> Self {
        let program = program.into();
        Self {
            name: program
                .file_name()
                .unwrap_or_default()
                .to_string_lossy()
                .into_owned(),
            program,
            args: Vec::new(),
            env: BTreeMap::new(),
            cwd: None,
            shutdown_on_exit: false,
            respawn: None,
            load: None,
            parameter_yaml: None,
        }
    }
}

#[derive(Clone, Debug, Serialize)]
pub struct Respawn {
    pub delay: Duration,
    /// None means unbounded. The first attempt is not a retry.
    pub max_retries: Option<u32>,
}

pub(crate) fn duration(value: &str) -> anyhow::Result<Duration> {
    let seconds = value.parse::<f64>()?;
    Ok(Duration::try_from_secs_f64(seconds)?)
}

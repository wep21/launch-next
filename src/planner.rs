use crate::{
    Action, Packages, Plan, duration,
    frontend::{self, Entity},
    process,
    substitution::{Scope, boolean},
};
use anyhow::{Context, Result, bail, ensure};
use std::{
    collections::{BTreeMap, HashMap},
    path::{Path, PathBuf},
    rc::Rc,
    time::Duration,
};

#[derive(Default, Debug)]
pub struct Launcher {
    pub packages: Packages,
    pub arguments: BTreeMap<String, String>,
}

impl Launcher {
    /// Resolve all active actions before starting any process.
    pub fn plan(&self, root: impl AsRef<Path>) -> Result<Plan> {
        let mut planner = Planner {
            packages: &self.packages,
            files: HashMap::new(),
            active: Vec::new(),
            budget: 100_000,
            plan: Plan::default(),
        };
        let mut scope = Scope {
            vars: self.arguments.clone(),
            ..Scope::default()
        };
        planner.file(root.as_ref(), &mut scope, Duration::ZERO, 0)?;
        planner.plan.steps.sort_by_key(|s| s.after);
        crate::components::order_isolated_loads(&mut planner.plan.steps);
        Ok(planner.plan)
    }
}

struct Planner<'a> {
    packages: &'a Packages,
    files: HashMap<PathBuf, Rc<Vec<Entity>>>,
    active: Vec<PathBuf>,
    budget: usize,
    plan: Plan,
}

impl Planner<'_> {
    fn file(
        &mut self,
        path: &Path,
        scope: &mut Scope,
        after: Duration,
        depth: usize,
    ) -> Result<()> {
        let file = path
            .canonicalize()
            .with_context(|| format!("opening {}", path.display()))?;
        ensure!(file.is_file(), "{} is not a regular file", file.display());
        ensure!(
            !self.active.contains(&file),
            "include cycle at {}",
            file.display()
        );
        ensure!(self.active.len() < 64, "include nesting exceeds 64 files");
        let actions = match self.files.get(&file) {
            Some(actions) => Rc::clone(actions),
            None => {
                let data =
                    Rc::new(frontend::read(&file).with_context(|| file.display().to_string())?);
                self.plan.files.push(file.clone());
                self.files.insert(file.clone(), Rc::clone(&data));
                data
            }
        };
        self.active.push(file.clone());
        let result = self.walk(&actions, scope, &file, after, depth);
        self.active.pop();
        result
    }

    fn walk(
        &mut self,
        actions: &[Entity],
        scope: &mut Scope,
        file: &Path,
        after: Duration,
        depth: usize,
    ) -> Result<()> {
        ensure!(depth < 64, "excessive action nesting");
        for e in actions {
            self.budget = self
                .budget
                .checked_sub(1)
                .context("expanded action limit exceeded")?;
            self.visit(e, scope, file, after, depth).with_context(|| {
                let location = e.line.map(|n| format!(":{n}")).unwrap_or_default();
                format!("{}{location} <{}>", file.display(), e.tag)
            })?;
        }
        Ok(())
    }

    fn visit(
        &mut self,
        e: &Entity,
        s: &mut Scope,
        file: &Path,
        after: Duration,
        depth: usize,
    ) -> Result<()> {
        let packages = self.packages;
        let eval = |text: &str| s.eval(text, file, packages);
        let field = |key| eval(e.require(key)?);
        let flag = |key, default| {
            e.get(key)
                .map(|raw| boolean(&eval(raw)?))
                .unwrap_or(Ok(default))
        };
        ensure!(
            e.get("if").is_none() || e.get("unless").is_none(),
            "cannot combine if and unless"
        );
        if !flag("if", true)? || flag("unless", false)? {
            return Ok(());
        }
        match e.tag.as_str() {
            "arg" | "bool_arg" => {
                e.action(&["name", "default", "description"], &["choice"])?;
                let name = e.require("name")?;
                let value = match s.vars.get(name) {
                    Some(value) => value.clone(),
                    None => eval(
                        e.get("default")
                            .with_context(|| format!("missing required argument '{name}'"))?,
                    )?,
                };
                let choices = frontend::choices(e)?;
                ensure!(
                    choices.is_empty() || choices.contains(&value),
                    "'{name}' received '{value}', expected one of {choices:?}"
                );
                s.vars.insert(name.into(), value);
            }
            "let" => {
                e.action(&["name", "value"], &[])?;
                s.vars.insert(field("name")?, field("value")?);
            }
            "include" => {
                e.action(&["file"], &["arg", "let"])?;
                let target = file.parent().unwrap().join(field("file")?);
                // Like IncludeLaunchDescription, forwarded settings remain in
                // the current scope. Wrap an include in a group for isolation.
                for child in &e.children {
                    child.check(&["name", "value"], &[])?;
                    let key = s.eval(child.require("name")?, file, packages)?;
                    let value = s.eval(child.require("value")?, file, packages)?;
                    s.vars.insert(key, value);
                }
                self.file(&target, s, after, depth + 1)?;
            }
            "group" => {
                e.action(&["scoped", "forwarding"], &["*"])?;
                let scoped = flag("scoped", true)?;
                let mut keep = BTreeMap::new();
                for child in e.children.iter().filter(|c| c.tag == "keep") {
                    child.check(&["name", "value"], &[])?;
                    keep.insert(
                        eval(child.require("name")?)?,
                        eval(child.require("value")?)?,
                    );
                }
                let mut local;
                let target = if scoped {
                    local = if flag("forwarding", true)? {
                        s.clone()
                    } else {
                        Scope::default()
                    };
                    &mut local
                } else {
                    &mut *s
                };
                target.vars.extend(keep);
                for child in e.children.iter().filter(|c| c.tag != "keep") {
                    self.walk(std::slice::from_ref(child), target, file, after, depth + 1)?;
                }
            }
            "timer" => {
                e.action(&["period", "cancel_on_shutdown"], &["*"])?;
                ensure!(
                    flag("cancel_on_shutdown", true)?,
                    "timers must cancel on shutdown"
                );
                let at = after
                    .checked_add(duration(&field("period")?)?)
                    .context("timer overflow")?;
                self.walk(&e.children, &mut s.clone(), file, at, depth + 1)?;
            }
            "set_env" | "unset_env" | "append_env" => {
                match e.tag.as_str() {
                    "unset_env" => e.action(&["name"], &[])?,
                    "append_env" => e.action(&["name", "value", "prepend", "separator"], &[])?,
                    _ => e.action(&["name", "value"], &[])?,
                }
                let key = field("name")?;
                process::valid_key(&key)?;
                let value = match e.tag.as_str() {
                    "unset_env" => None,
                    "append_env" => {
                        let new = field("value")?;
                        let sep = eval(e.get("separator").unwrap_or(":"))?;
                        Some(match s.environment(&key) {
                            Some(v) if flag("prepend", false)? => format!("{new}{sep}{v}"),
                            Some(v) => format!("{v}{sep}{new}"),
                            None => new,
                        })
                    }
                    _ => Some(field("value")?),
                };
                s.env.insert(key, value);
            }
            "push-ros-namespace" | "push_ros_namespace" => {
                e.action(&["namespace"], &[])?;
                s.namespace = process::namespace(&s.namespace, &field("namespace")?);
            }
            "set_parameter" | "set_remap" | "set_parameters_from_file" => {
                let pair = match e.tag.as_str() {
                    "set_parameter" => {
                        e.action(&["name", "value"], &[])?;
                        [
                            "-p".into(),
                            format!("{}:={}", field("name")?, field("value")?),
                        ]
                    }
                    "set_remap" => {
                        e.action(&["from", "to"], &[])?;
                        ["-r".into(), format!("{}:={}", field("from")?, field("to")?)]
                    }
                    _ => {
                        e.action(&["filename"], &[])?;
                        ["--params-file".into(), field("filename")?]
                    }
                };
                s.ros.extend(pair);
            }
            "node_container" | "load_composable_node" => {
                for p in crate::components::build(e, s, file, packages)? {
                    self.plan.push(after, Action::Process(p));
                }
            }
            "node" | "executable" => {
                self.plan.push(
                    after,
                    Action::Process(process::build(e, s, file, packages)?),
                );
            }
            "log" | "log_info" | "log_warning" | "log_error" | "log_debug" => {
                e.action(&["message", "level"], &[])?;
                let level = eval(
                    e.get("level")
                        .unwrap_or_else(|| e.tag.strip_prefix("log_").unwrap_or("info")),
                )?;
                self.plan.push(
                    after,
                    Action::Log {
                        level,
                        message: field("message")?,
                    },
                );
            }
            "shutdown" => {
                e.action(&["reason"], &[])?;
                self.plan.push(
                    after,
                    Action::Shutdown {
                        reason: eval(e.get("reason").unwrap_or("shutdown requested"))?,
                    },
                );
            }
            tag => bail!("unsupported launch action <{tag}>"),
        }
        Ok(())
    }
}

//! Translate process and ROS node actions to explicit argv vectors.
use crate::{
    Packages, Process, Respawn, duration,
    frontend::Entity,
    packages, parameters,
    substitution::{Scope, boolean},
};
use anyhow::{Context, Result, bail, ensure};
use std::{env, path::Path};

pub(crate) fn valid_key(key: &str) -> Result<()> {
    ensure!(
        !key.is_empty() && !key.contains(['=', '\0']),
        "invalid environment variable name"
    );
    Ok(())
}

pub(crate) fn namespace(parent: &str, child: &str) -> String {
    if child.is_empty() {
        return parent.into();
    }
    let ns = if child.starts_with('/') {
        child.into()
    } else {
        format!("{}/{}", parent.trim_end_matches('/'), child)
    };
    if ns == "/" {
        ns
    } else {
        ns.trim_end_matches('/').into()
    }
}

pub(crate) fn parameter(
    e: &Entity,
    prefix: &str,
    eval: &impl Fn(&str) -> Result<String>,
    args: &mut Vec<String>,
) -> Result<()> {
    if let Some(path) = e.get("from") {
        e.check(&["from", "allow_substs"], &[])?;
        ensure!(prefix.is_empty(), "nested parameter files are unsupported");
        ensure!(
            !boolean(&eval(e.get("allow_substs").unwrap_or("false"))?)?,
            "parameter file substitutions are unsupported"
        );
        args.extend(["--params-file".into(), eval(path)?]);
    } else {
        e.check(&["name", "value"], &["param"])?;
        let name = format!("{prefix}{}", eval(e.require("name")?)?);
        if e.children.is_empty() {
            let value = eval(e.require("value")?)?;
            let value = if value.is_empty() { "''" } else { &value };
            args.extend(["-p".into(), format!("{name}:={value}")]);
        } else {
            ensure!(
                e.get("value").is_none(),
                "cannot mix nested parameters and a value"
            );
            for p in &e.children {
                parameter(p, &format!("{name}."), eval, args)?;
            }
        }
    }
    Ok(())
}

pub(crate) fn build(
    e: &Entity,
    scope: &Scope,
    file: &Path,
    packages: &Packages,
) -> Result<Process> {
    let eval = |s: &str| scope.eval(s, file, packages);
    let attr = |key| e.get(key).map(eval).transpose();
    let words = |key| scope.argv(e.get(key).unwrap_or_default(), file, packages);
    let node = e.tag == "node";
    let mut keys = vec![
        "name",
        "cwd",
        "output",
        "on_exit",
        "respawn",
        "respawn_delay",
        "respawn_max_retries",
        "launch-prefix",
    ];
    if node {
        keys.extend(["exec", "pkg", "namespace", "exec_name", "args", "ros_args"]);
        e.action(&keys, &["remap", "param", "env"])?;
    } else {
        keys.extend(["cmd", "shell"]);
        e.action(&keys, &["env"])?;
        ensure!(
            !boolean(&eval(e.get("shell").unwrap_or("false"))?)?,
            "shell=true is unsupported"
        );
    }
    if let Some(output) = attr("output")? {
        ensure!(output == "screen", "only output='screen' is supported");
    }
    let mut environment = scope.env.clone();
    for child in e.children.iter().filter(|c| c.tag == "env") {
        child.check(&["name", "value"], &[])?;
        let key = eval(child.require("name")?)?;
        valid_key(&key)?;
        environment.insert(key, Some(eval(child.require("value")?)?));
    }
    let base = env::current_dir()?;
    let cwd = attr("cwd")?.map(|p| base.join(p));
    let workdir = cwd.as_deref().unwrap_or(&base);
    ensure!(workdir.is_dir(), "invalid cwd: {}", workdir.display());
    let search_path = match environment.get("PATH") {
        Some(Some(p)) => p.clone(),
        Some(None) => String::new(),
        None => env::var("PATH").unwrap_or_default(),
    };
    let mut parameter_yaml = None;
    let mut command = if node {
        let exec = eval(e.require("exec")?)?;
        let program = match attr("pkg")? {
            Some(pkg) => packages
                .executable(&pkg, &exec, &scope.ament())?
                .display()
                .to_string(),
            None => exec,
        };
        let mut cmd = vec![program];
        cmd.extend(words("args")?);
        cmd.push("--ros-args".into());
        cmd.extend(words("ros_args")?);
        if let Some(name) = attr("name")? {
            cmd.extend(["-r".into(), format!("__node:={name}")]);
        }
        let ns = namespace(&scope.namespace, &attr("namespace")?.unwrap_or_default());
        if !ns.is_empty() {
            cmd.extend(["-r".into(), format!("__ns:={ns}")]);
        }
        cmd.extend_from_slice(&scope.ros);
        for child in &e.children {
            match child.tag.as_str() {
                "remap" => {
                    child.check(&["from", "to"], &[])?;
                    let from = eval(child.require("from")?)?;
                    let to = eval(child.require("to")?)?;
                    cmd.extend(["-r".into(), format!("{from}:={to}")]);
                }
                "param" if parameters::transformed(child) => {
                    ensure!(
                        parameter_yaml.is_none(),
                        "multiple generated parameter files per node are unsupported"
                    );
                    parameter_yaml = Some(parameters::emit(&parameters::resolve(child, &eval)?)?);
                }
                "param" => parameter(child, "", &eval, &mut cmd)?,
                _ => {}
            }
        }
        cmd
    } else {
        scope.argv(e.require("cmd")?, file, packages)?
    };
    let head = command.first_mut().context("empty command")?;
    let program = packages::program(head, &search_path, workdir)?;
    *head = program.display().to_string();
    let mut prefix = words("launch-prefix")?;
    let mut process = Process::new(&program);
    process.parameter_yaml = parameter_yaml;
    if !prefix.is_empty() {
        process.program = packages::program(&prefix[0], &search_path, workdir)?;
        prefix.remove(0);
        prefix.extend(command);
        process.args = prefix;
    } else {
        process.args = command.into_iter().skip(1).collect();
    }
    if let Some(name) = attr(if node { "exec_name" } else { "name" })? {
        process.name = name;
    }
    process.env = environment;
    process.cwd = cwd;
    process.shutdown_on_exit = match attr("on_exit")?.as_deref() {
        None => false,
        Some("shutdown") => true,
        Some(other) => bail!("unsupported on_exit '{other}'"),
    };
    if boolean(&eval(e.get("respawn").unwrap_or("false"))?)? {
        let delay = duration(&eval(e.get("respawn_delay").unwrap_or("0"))?)?;
        let retries = eval(e.get("respawn_max_retries").unwrap_or("-1"))?.parse::<i64>()?;
        let max_retries = if retries == -1 {
            None
        } else {
            Some(u32::try_from(retries)?)
        };
        process.respawn = Some(Respawn { delay, max_retries });
    }
    Ok(process)
}

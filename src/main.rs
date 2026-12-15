use anyhow::{Context, Result, bail, ensure};
use launch_next::{Launcher, Options, arguments, run};
use std::{env, io, path::PathBuf, process::ExitCode, time::Duration};

const HELP: &str = "\
launch-next [run|plan|check|args] [OPTIONS] FILE [NAME:=VALUE ...]
launch-next [run|plan|check] --demo panda|nav2 [OPTIONS] [NAME:=VALUE ...]
launch-next [run|plan|check|args] [OPTIONS] PACKAGE FILENAME [NAME:=VALUE ...]

  run                   Start and supervise the launch (default)
  plan, -p, --print     Print the resolved plan as JSON (--dry-run)
  check                 Validate the active graph without launching
  args, -s, --show-args Print direct declarations as JSON without expanding
  --prefix PKG=DIR      Installed prefix containing lib/PKG and share/PKG
  --share PKG=DIR       Source or installed package share directory
  --demo NAME           Optional built-in example, independent of launch files
  --timeout SECONDS     Shut down after the specified run time
  --grace SECONDS       Wait per shutdown stage (default 2)
  -h, --help            Show this help
  -V, --version         Print the version";

#[derive(Clone, Copy, PartialEq)]
enum Mode {
    Run,
    Plan,
    Check,
    Args,
}

fn seconds(value: &str) -> Result<Duration> {
    Duration::try_from_secs_f64(value.parse()?).context("expected finite nonnegative seconds")
}

fn cli() -> Result<ExitCode> {
    let mut launcher = Launcher::default();
    let mut options = Options::default();
    let mut mode = None;
    let mut inputs = Vec::new();
    let mut demo = None;
    let mut args = env::args().skip(1);
    while let Some(arg) = args.next() {
        let option = match arg.as_str() {
            "-h" | "--help" => {
                println!("{HELP}");
                return Ok(ExitCode::SUCCESS);
            }
            "-V" | "--version" => {
                println!("launch-next {}", env!("CARGO_PKG_VERSION"));
                return Ok(ExitCode::SUCCESS);
            }
            "--demo" => {
                ensure!(demo.is_none(), "choose one demo");
                demo = Some(args.next().context("missing demo name")?);
                continue;
            }
            "--share" | "--prefix" => {
                let value = args.next().context("missing PKG=DIR")?;
                let (pkg, dir) = value.split_once('=').context("expected PKG=DIR")?;
                ensure!(!pkg.is_empty() && !dir.is_empty(), "expected PKG=DIR");
                let path = PathBuf::from(dir)
                    .canonicalize()
                    .with_context(|| format!("opening '{dir}'"))?;
                ensure!(path.is_dir(), "not a directory: {dir}");
                let map = if arg == "--share" {
                    &mut launcher.packages.shares
                } else {
                    &mut launcher.packages.prefixes
                };
                map.insert(pkg.into(), path);
                continue;
            }
            "--timeout" | "--grace" => {
                let time = seconds(&args.next().context("missing time in seconds")?)?;
                if arg == "--timeout" {
                    options.timeout = Some(time);
                } else {
                    options.grace = time;
                }
                continue;
            }
            "--dry-run" | "-p" | "--print" | "--print-description" => Mode::Plan,
            "-s" | "--show-args" | "--show-arguments" => Mode::Args,
            "run" if inputs.is_empty() && mode.is_none() => Mode::Run,
            "plan" if inputs.is_empty() && mode.is_none() => Mode::Plan,
            "args" if inputs.is_empty() && mode.is_none() => Mode::Args,
            "check" if inputs.is_empty() && mode.is_none() => Mode::Check,
            _ if arg.starts_with('-') => bail!("unknown option '{arg}'"),
            _ => {
                if let Some((name, value)) = arg.split_once(":=") {
                    ensure!(!name.is_empty(), "empty argument name");
                    launcher.arguments.insert(name.into(), value.into());
                } else {
                    inputs.push(arg);
                }
                continue;
            }
        };
        ensure!(
            mode.replace(option).is_none(),
            "choose only one launch mode"
        );
    }
    let mode = mode.unwrap_or(Mode::Run);
    if !launcher.packages.prefixes.contains_key("nav2_bringup")
        && let Some(dir) = env::var_os("NAV2_BRINGUP").filter(|dir| !dir.is_empty())
    {
        launcher
            .packages
            .shares
            .entry("nav2_bringup".into())
            .or_insert_with(|| dir.into());
    }
    let plan = if let Some(name) = demo {
        ensure!(
            inputs.is_empty() && mode != Mode::Args,
            "use run, check or plan with --demo and no file"
        );
        launcher.demo(&name)?
    } else {
        let file = match inputs.as_slice() {
            [file] => PathBuf::from(file),
            [pkg, filename] => launcher.packages.launch_file(pkg, filename)?,
            _ => bail!("{HELP}"),
        };
        if mode == Mode::Args {
            serde_json::to_writer_pretty(io::stdout().lock(), &arguments(&file)?)?;
            println!();
            return Ok(ExitCode::SUCCESS);
        }
        launcher.plan(file)?
    };
    match mode {
        Mode::Plan => {
            serde_json::to_writer_pretty(io::stdout().lock(), &plan)?;
            println!();
        }
        Mode::Check => println!(
            "{} files, {} scheduled actions",
            plan.files.len(),
            plan.steps.len()
        ),
        Mode::Run => {
            options.catch_signals = true;
            return Ok(ExitCode::from(run(&plan, &options)?.code()));
        }
        Mode::Args => unreachable!(),
    }
    Ok(ExitCode::SUCCESS)
}

fn main() -> ExitCode {
    match cli() {
        Ok(code) => code,
        Err(err) => {
            eprintln!("launch-next: {err:#}");
            ExitCode::from(2)
        }
    }
}

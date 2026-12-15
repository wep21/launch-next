use nix::{
    errno::Errno,
    sys::signal::{Signal, kill},
    unistd::Pid,
};
use std::{
    fs,
    os::unix::fs::PermissionsExt,
    path::Path,
    process::{Command, Stdio},
    thread,
    time::{Duration, Instant},
};
use tempfile::tempdir;

fn cli(dir: &Path, xml: &str) -> Command {
    fs::write(dir.join("launch.xml"), xml).unwrap();
    let mut cmd = Command::new(env!("CARGO_BIN_EXE_launch-next"));
    cmd.current_dir(dir)
        .arg("--grace")
        .arg("0.1")
        .arg("launch.xml");
    cmd
}

fn script(dir: &Path, name: &str, body: &str) {
    let path = dir.join(name);
    fs::write(&path, body).unwrap();
    fs::set_permissions(&path, fs::Permissions::from_mode(0o755)).unwrap();
}

#[test]
fn dry_run_and_invalid_late_action_never_spawn() {
    let d = tempdir().unwrap();
    let ok = cli(
        d.path(),
        "<launch><executable cmd='touch marker'/></launch>",
    )
    .arg("--dry-run")
    .output()
    .unwrap();
    assert!(ok.status.success());
    let data: serde_json::Value = serde_json::from_slice(&ok.stdout).unwrap();
    assert_eq!(data["steps"][0]["args"][0], "marker");
    assert!(!d.path().join("marker").exists());
    let bad = cli(
        d.path(),
        "<launch><executable cmd='touch marker'/><unknown/></launch>",
    )
    .output()
    .unwrap();
    assert_eq!(bad.status.code(), Some(2));
    assert!(!d.path().join("marker").exists());
}

#[test]
fn child_failure_retries_are_bounded_and_exit_status_propagates() {
    let d = tempdir().unwrap();
    script(d.path(), "retry", "#!/bin/sh\necho \"$LABEL\"\nexit 7\n");
    let out = cli(
        d.path(),
        r#"<launch>
        <executable cmd="./retry" respawn="true" respawn_max_retries="2" respawn_delay="0.01">
            <env name="LABEL" value="attempt"/>
        </executable>
    </launch>"#,
    )
    .args(["--timeout", "3"])
    .output()
    .unwrap();
    assert_eq!(out.status.code(), Some(7));
    assert_eq!(out.stdout, b"attempt\nattempt\nattempt\n");
}

#[test]
fn exit_handler_cancels_running_and_scheduled_processes() {
    let d = tempdir().unwrap();
    let now = Instant::now();
    let out = cli(
        d.path(),
        r#"<launch>
        <executable cmd="sleep 15"/>
        <timer period="0.05"><executable cmd="true" on_exit="shutdown"/></timer>
        <timer period="10"><executable cmd="touch later"/></timer>
    </launch>"#,
    )
    .args(["--timeout", "3"])
    .output()
    .unwrap();
    assert!(out.status.success(), "{:?}", out);
    assert!(now.elapsed() < Duration::from_secs(4));
    assert!(!d.path().join("later").exists());
}

#[test]
fn failed_spawn_also_cleans_up_siblings() {
    let d = tempdir().unwrap();
    script(
        d.path(),
        "broken",
        "#!/nonexistent-launch-next-interpreter\n",
    );
    let now = Instant::now();
    let out = cli(
        d.path(),
        "<launch><executable cmd='sleep 15'/><executable cmd='./broken'/></launch>",
    )
    .output()
    .unwrap();
    assert_eq!(out.status.code(), Some(2));
    assert!(String::from_utf8_lossy(&out.stderr).contains("starting broken"));
    assert!(now.elapsed() < Duration::from_secs(4));
}

#[test]
fn timeout_interrupt_and_term_reap_the_process_group() {
    for (signal, exit) in [
        (Some(Signal::SIGINT), 130),
        (Some(Signal::SIGTERM), 143),
        (None, 124),
    ] {
        let d = tempdir().unwrap();
        script(
            d.path(),
            "worker",
            "#!/bin/sh\ntrap '' INT TERM\nsleep 15 &\necho $$ $! > pids\nwait\n",
        );
        let mut cmd = cli(d.path(), "<launch><executable cmd='./worker'/></launch>");
        let mut child = cmd
            .args(["--timeout", if signal.is_some() { "5" } else { "0.5" }])
            .stderr(Stdio::piped())
            .spawn()
            .unwrap();
        let start = Instant::now();
        let pids = loop {
            if let Ok(data) = fs::read_to_string(d.path().join("pids"))
                && data.contains('\n')
            {
                break data;
            }
            assert!(
                start.elapsed() < Duration::from_secs(3),
                "worker was never ready"
            );
            thread::sleep(Duration::from_millis(10));
        };
        if let Some(sig) = signal {
            kill(Pid::from_raw(child.id() as i32), sig).unwrap();
        }
        assert_eq!(child.wait().unwrap().code(), Some(exit));
        assert!(start.elapsed() < Duration::from_secs(4));
        for id in pids.split_whitespace() {
            let pid = Pid::from_raw(id.parse().unwrap());
            let until = Instant::now() + Duration::from_secs(2);
            while kill(pid, None) != Err(Errno::ESRCH) {
                assert!(Instant::now() < until, "{pid} still exists");
                thread::sleep(Duration::from_millis(10));
            }
        }
    }
}

#[test]
fn generated_parameters_exist_only_while_the_child_runs() {
    use launch_next::{Action, Options, Outcome, Plan, Process, run};

    let d = tempdir().unwrap();
    script(
        d.path(),
        "reader",
        r#"#!/bin/sh
set -eu
test "$1" = "--ros-args"
test "$2" = "--params-file"
test "$4" = "-r"
printf '%s' "$3" > name
cat "$3" > snapshot
"#,
    );
    let contents = "/**:\n  ros__parameters:\n    count: 5\n";
    let mut p = Process::new(d.path().join("reader"));
    p.cwd = Some(d.path().to_owned());
    p.args = vec!["--ros-args".into(), "-r".into(), "from:=to".into()];
    p.parameter_yaml = Some(contents.into());
    let mut plan = Plan::default();
    plan.push(Duration::ZERO, Action::Process(p));
    assert_eq!(run(&plan, &Options::default()).unwrap(), Outcome::Finished);
    assert_eq!(
        fs::read_to_string(d.path().join("snapshot")).unwrap(),
        contents
    );
    let name = fs::read_to_string(d.path().join("name")).unwrap();
    assert!(!Path::new(&name).exists());
}

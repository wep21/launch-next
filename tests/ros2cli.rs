//! Opt-in checks against an installed ros2cli and ros2launch-next entry point.
//! Run with cargo test --locked --test ros2cli -- --ignored.
use std::process::{Command, Output};

fn cli() -> Command {
    let mut cmd = Command::new("ros2");
    cmd.arg("launch-next")
        .env("LAUNCH_NEXT_BIN", env!("CARGO_BIN_EXE_launch-next"));
    cmd
}

fn checked(output: Output) -> String {
    assert!(output.status.success(), "{output:?}");
    String::from_utf8(output.stdout).unwrap()
}

#[test]
#[ignore = "requires ros2cli with the launch-next plugin"]
fn command_is_discoverable_and_runs_the_selected_binary() {
    assert!(checked(Command::new("ros2").arg("--help").output().unwrap()).contains("launch-next"));
    let help = checked(cli().arg("--help").output().unwrap());
    assert!(help.contains("[PACKAGE] FILE"));
    assert!(!help.contains("demo"));
    let out = checked(cli().arg("--version").output().unwrap());
    assert_eq!(
        out.trim(),
        concat!("launch-next ", env!("CARGO_PKG_VERSION"))
    );
    let missing = cli()
        .env("LAUNCH_NEXT_BIN", "/missing/launch-next")
        .arg("--version")
        .output()
        .unwrap();
    assert_eq!(missing.status.code(), Some(2));
    assert!(String::from_utf8_lossy(&missing.stderr).contains("LAUNCH_NEXT_BIN"));
}

#[test]
#[ignore = "requires ros2cli with the launch-next plugin"]
fn package_overrides_and_launch_arguments_are_forwarded_verbatim() {
    let out = checked(
        cli()
            .args([
                "--share",
                "demo=.",
                "--share",
                "demo=examples",
                "--dry-run",
                "demo",
                "hello.launch.xml",
                "robot:=A B; $HOME",
            ])
            .output()
            .unwrap(),
    );
    let plan: serde_json::Value = serde_json::from_str(&out).unwrap();
    assert_eq!(plan["steps"][0]["args"][1], "A B; $HOME");
    let out = checked(
        cli()
            .args([
                "check",
                "--share",
                "demo=examples",
                "demo",
                "hello.launch.xml",
            ])
            .output()
            .unwrap(),
    );
    assert!(out.contains("2 files"));
    let out = checked(
        cli()
            .args(["examples/hello.launch.xml", "robot:=one two"])
            .output()
            .unwrap(),
    );
    assert_eq!(out, "Hello, one two!\n");
    for arguments in [
        ["-s", "examples/hello.launch.xml"],
        ["examples/hello.launch.xml", "--show-arguments"],
    ] {
        let output = checked(cli().args(arguments).output().unwrap());
        let args: serde_json::Value = serde_json::from_str(&output).unwrap();
        assert_eq!(args[0]["name"], "robot");
    }
    let output = checked(
        cli()
            .args(["-p", "examples/hello.launch.xml"])
            .output()
            .unwrap(),
    );
    let plan: serde_json::Value = serde_json::from_str(&output).unwrap();
    assert_eq!(plan["steps"][0]["args"][1], "rover");
}

#[test]
#[ignore = "requires ros2cli with the launch-next plugin"]
fn native_timeout_status_survives_ros2cli() {
    let out = cli()
        .args([
            "--timeout",
            "0.01",
            "--grace",
            "0.1",
            "examples/hello.launch.xml",
        ])
        .output()
        .unwrap();
    assert_eq!(out.status.code(), Some(124), "{out:?}");
}

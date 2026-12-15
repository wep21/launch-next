use launch_next::{Action, Launcher, Plan, Process, arguments};
use std::{
    fs,
    os::unix::fs::symlink,
    path::{Path, PathBuf},
    time::Duration,
};
use tempfile::tempdir;

fn write(dir: &Path, name: &str, text: &str) -> PathBuf {
    let p = dir.join(name);
    fs::write(&p, text).unwrap();
    p
}

fn process(plan: &Plan, i: usize) -> &Process {
    let Action::Process(p) = &plan.steps[i].action else {
        panic!("expected a process")
    };
    p
}

fn error(xml: &str) -> String {
    let dir = tempdir().unwrap();
    let launch = write(dir.path(), "root.xml", xml);
    format!("{:#}", Launcher::default().plan(launch).unwrap_err())
}

#[test]
fn scoped_mixed_includes_reuse_syntax_but_expand_each_call() {
    let d = tempdir().unwrap();
    write(
        d.path(),
        "leaf.yaml",
        r#"
launch:
  - arg:
      name: label
  - executable:
      cmd: "printf %s $(var label)"
      env:
        - name: ONE
          value: "$(env SHARED missing)"
"#,
    );
    let path = write(
        d.path(),
        "root.xml",
        r#"<launch>
        <let name="label" value="outer"/>
        <group>
            <set_env name="SHARED" value="yes"/>
            <include file="$(dirname)/leaf.yaml"><arg name="label" value="one"/></include>
        </group>
        <include file="$(find-pkg-share config)/leaf.yaml"><let name="label" value="two"/></include>
        <log_info message="$(var label)"/>
    </launch>"#,
    );
    let mut launcher = Launcher::default();
    launcher
        .packages
        .shares
        .insert("config".into(), d.path().into());
    let plan = launcher.plan(path).unwrap();
    assert_eq!(plan.files.len(), 2);
    assert_eq!(process(&plan, 0).args, ["%s", "one"]);
    assert_eq!(process(&plan, 0).env["ONE"].as_deref(), Some("yes"));
    assert_eq!(process(&plan, 1).args, ["%s", "two"]);
    assert_eq!(process(&plan, 1).env["ONE"].as_deref(), Some("missing"));
    assert!(matches!(&plan.steps[2].action, Action::Log {message, ..} if message == "two"));
}

#[test]
fn nested_substitutions_do_not_resplit_or_evaluate_user_values() {
    let d = tempdir().unwrap();
    let path = write(
        d.path(),
        "root.xml",
        r#"<launch>
      <arg name="label" default="$(var missing)"/>
      <arg name="mode" default="go"><choice value="go" description="Run"/><choice value="stop"/></arg>
      <group if="$(and $(equals $(var mode) go) $(not false))">
        <executable cmd="printf '%s' '' 'A B' $(if true $(var label) $(var absent))"/>
      </group>
      <include unless="$(var enabled)" file="missing.xml"/>
    </launch>"#,
    );
    let mut launcher = Launcher::default();
    let input = "a b $(command not-executed) ; echo 'other'";
    launcher.arguments.insert("label".into(), input.into());
    launcher.arguments.insert("enabled".into(), "true".into());
    let args = arguments(&path).unwrap();
    assert_eq!(args[0].default.as_deref(), Some("$(var missing)"));
    assert_eq!(args[1].choices, ["go", "stop"]);
    let plan = launcher.plan(&path).unwrap();
    assert_eq!(process(&plan, 0).args, ["%s", "", "A B", input]);
    launcher.arguments.insert("mode".into(), "bad".into());
    assert!(format!("{:#}", launcher.plan(path).unwrap_err()).contains("expected one of"));
}

#[test]
fn ros_node_uses_ament_overlay_namespace_and_parameters() {
    let d = tempdir().unwrap();
    let dir = d.path().canonicalize().unwrap();
    let index = dir.join("share/ament_index/resource_index/packages");
    fs::create_dir_all(&index).unwrap();
    write(&index, "demo", "");
    fs::create_dir_all(dir.join("lib/demo")).unwrap();
    symlink("/bin/echo", dir.join("lib/demo/talker")).unwrap();
    fs::create_dir_all(dir.join("share/demo/launch")).unwrap();
    let path = write(
        &dir.join("share/demo/launch"),
        "test.launch.xml",
        r#"<launch>
      <set_env name="AMENT_PREFIX_PATH" value="$(var prefix)"/>
      <push_ros_namespace namespace="unit"/>
      <set_parameter name="rate" value="4"/>
      <node pkg="demo" exec="talker" namespace="camera" name="front" args="--a 'two words'">
        <param name="image"><param name="height" value="42"/></param>
        <param from="$(find-pkg-share demo)/settings.yaml"/>
        <remap from="out" to="rgb"/>
      </node>
      <node pkg="demo" exec="talker" namespace="/global"/>
    </launch>"#,
    );
    let mut launcher = Launcher::default();
    launcher
        .arguments
        .insert("prefix".into(), dir.display().to_string());
    let plan = launcher.plan(&path).unwrap();
    let p = process(&plan, 0);
    assert_eq!(p.program, dir.join("lib/demo/talker"));
    assert_eq!(
        p.args,
        [
            "--a",
            "two words",
            "--ros-args",
            "-r",
            "__node:=front",
            "-r",
            "__ns:=/unit/camera",
            "-p",
            "rate:=4",
            "-p",
            "image.height:=42",
            "--params-file",
            &format!("{}/share/demo/settings.yaml", dir.display()),
            "-r",
            "out:=rgb"
        ]
    );
    assert!(process(&plan, 1).args.contains(&"__ns:=/global".into()));
    launcher.packages.prefixes.insert("demo".into(), dir);
    assert_eq!(
        launcher
            .packages
            .launch_file("demo", "test.launch.xml")
            .unwrap(),
        path
    );
}

#[test]
fn timers_capture_scope_and_keep_order() {
    let d = tempdir().unwrap();
    let path = write(
        d.path(),
        "root.xml",
        r#"<launch>
        <let name="value" value="first"/>
        <timer period="0.5"><log message="$(var value)"/></timer>
        <let name="value" value="second"/>
        <timer period="0.5"><log message="$(var value)"/></timer>
        <group forwarding="false"><keep name="value" value="$(var value)"/><log message="$(var value)"/></group>
    </launch>"#,
    );
    let plan = Launcher::default().plan(path).unwrap();
    let messages: Vec<_> = plan
        .steps
        .iter()
        .map(|step| match &step.action {
            Action::Log { message, .. } => message.as_str(),
            _ => panic!("expected log"),
        })
        .collect();
    assert_eq!(messages, ["second", "first", "second"]);
    assert_eq!(plan.steps[2].after, Duration::from_millis(500));
}

#[test]
fn unsupported_syntax_required_values_and_cycles_have_diagnostics() {
    for (xml, needle) in [
        (
            "<launch><arg name='key'/></launch>",
            "missing required argument",
        ),
        (
            "<launch><include file='root.xml'/></launch>",
            "include cycle",
        ),
        ("<launch><log message='$(eval bad)'/></launch>", "disabled"),
        (
            "<launch><log message='$(command bad)'/></launch>",
            "disabled",
        ),
        ("<launch><log message='$(var x'/></launch>", "unterminated"),
        (
            "<launch><unknown_action/></launch>",
            "unsupported launch action",
        ),
        (
            "<launch><node exec='x' typo='x'/></launch>",
            "unsupported attribute",
        ),
        (
            "<launch><executable cmd='true' shell='true'/></launch>",
            "shell=true",
        ),
        ("<launch><timer period='NaN'/></launch>", "timer"),
        ("<launch><group if='maybe'/></launch>", "true/false"),
        (
            "<launch><group if='true' unless='false'/></launch>",
            "cannot combine",
        ),
    ] {
        let diagnostic = error(xml);
        assert!(
            diagnostic.contains("root.xml:1") && diagnostic.contains(needle),
            "{diagnostic}"
        );
    }
    assert!(error("<!DOCTYPE launch><launch/>").contains("DTD"));
}

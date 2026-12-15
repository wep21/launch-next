use launch_next::{Action, Launcher, Plan, Process};
use std::{fs, os::unix::fs::symlink, path::Path};
use tempfile::tempdir;

fn stub(launcher: &mut Launcher, root: &Path, package: &str, exe: &str) {
    let lib = root.join("lib").join(package);
    fs::create_dir_all(&lib).unwrap();
    symlink("/bin/echo", lib.join(exe)).unwrap();
    launcher
        .packages
        .prefixes
        .insert(package.into(), root.into());
}

fn process(plan: &Plan, i: usize) -> &Process {
    let Action::Process(p) = &plan.steps[i].action else {
        panic!("expected process")
    };
    p
}

#[test]
fn native_help_only_lists_file_and_package_inputs() {
    let out = std::process::Command::new(env!("CARGO_BIN_EXE_launch-next"))
        .arg("--help")
        .output()
        .unwrap();
    assert!(out.status.success());
    let help = String::from_utf8(out.stdout).unwrap();
    assert!(help.contains("[OPTIONS] FILE"));
    assert!(help.contains("[OPTIONS] PACKAGE FILENAME"));
    assert!(!help.contains("demo"));
}

#[cfg(feature = "python-syntax")]
#[test]
fn nav2_includes_the_package_launch_file_with_map_and_overrides() {
    let dir = tempdir().unwrap();
    let root = dir.path().canonicalize().unwrap();
    let mut launcher = Launcher::default();
    stub(
        &mut launcher,
        &root,
        "tf2_ros",
        "static_transform_publisher",
    );
    launcher
        .packages
        .shares
        .insert("nav2_bringup".into(), root.clone());
    fs::create_dir(root.join("launch")).unwrap();
    fs::write(
        root.join("launch/bringup_launch.py"),
        r#"
from launch import LaunchDescription
from launch.actions import LogInfo
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    return LaunchDescription([LogInfo(msg=LaunchConfiguration("map")),
                              LogInfo(msg=LaunchConfiguration("autostart"))])
"#,
    )
    .unwrap();
    launcher
        .arguments
        .insert("autostart".into(), "false".into());
    let plan = launcher.plan("examples/lyrical/nav2.launch.xml").unwrap();
    assert_eq!(plan.steps.len(), 6);
    for i in 0..4 {
        assert!(process(&plan, i).args.contains(&"--child-frame-id".into()));
    }
    let Action::Log { message, .. } = &plan.steps[4].action else {
        panic!("expected map")
    };
    assert_eq!(
        message,
        root.join("maps/tb3_sandbox.yaml").to_str().unwrap()
    );
    assert!(matches!(&plan.steps[5].action, Action::Log {message, ..} if message=="false"));
}

#[test]
fn panda_uses_the_supplied_parameters_and_optional_rviz() {
    let dir = tempdir().unwrap();
    let root = dir.path();
    let mut launcher = Launcher::default();
    for (pkg, exe) in [
        ("tf2_ros", "static_transform_publisher"),
        ("robot_state_publisher", "robot_state_publisher"),
        ("moveit_ros_move_group", "move_group"),
        ("rviz2", "rviz2"),
    ] {
        stub(&mut launcher, root, pkg, exe);
    }
    launcher
        .packages
        .shares
        .insert("moveit_resources_panda_moveit_config".into(), root.into());
    launcher
        .arguments
        .insert("params_dir".into(), root.display().to_string());
    let file = "examples/lyrical/panda.launch.xml";
    let plan = launcher.plan(file).unwrap();
    assert_eq!(plan.steps.len(), 3);
    for (i, name) in [(0, "robot.yaml"), (2, "move_group.yaml")] {
        let args = &process(&plan, i).args;
        assert_eq!(
            args,
            &[
                "--ros-args",
                "--params-file",
                root.join(name).to_str().unwrap()
            ]
        );
    }
    launcher.arguments.insert("rviz".into(), "true".into());
    let plan = launcher.plan(file).unwrap();
    assert_eq!(
        process(&plan, 3).args[1],
        root.join("launch/moveit.rviz").to_str().unwrap()
    );
}

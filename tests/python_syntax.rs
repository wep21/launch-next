#![cfg(feature = "python-syntax")]

use launch_next::{Action, Launcher};
use std::{fs, process::Command};
use tempfile::tempdir;

#[test]
fn xml_can_include_python_without_an_interpreter_on_path() {
    let dir = tempdir().unwrap();
    let root = dir.path().join("root.launch.xml");
    fs::write(
        &root,
        r#"<launch>
      <include file="$(dirname)/leaf.launch.py"><arg name="name" value="robot A"/></include>
    </launch>"#,
    )
    .unwrap();
    fs::write(
        dir.path().join("leaf.launch.py"),
        r#"
from launch import LaunchDescription as LD
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition

def generate_launch_description():
    ld = LD()
    ld.add_action(DeclareLaunchArgument("name"))
    label = LaunchConfiguration("name")
    ld.add_action(ExecuteProcess(cmd=["/bin/echo", label], condition=IfCondition("true")))
    return ld
"#,
    )
    .unwrap();
    let result = Command::new(env!("CARGO_BIN_EXE_launch-next"))
        .env_clear()
        .env("PATH", dir.path())
        .arg(root)
        .output()
        .unwrap();
    assert!(result.status.success(), "{result:?}");
    assert_eq!(result.stdout, b"robot A\n");
}

#[test]
fn python_to_yaml_includes_preserve_forwarding_and_path_joins() {
    let dir = tempdir().unwrap();
    let root = dir.path().join("root.py");
    fs::write(
        &root,
        r#"
import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, GroupAction
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    child = os.path.join(os.path.dirname(__file__), "child file.yaml")
    inc = IncludeLaunchDescription(AnyLaunchDescriptionSource(child),
          launch_arguments={"label": LaunchConfiguration("robot")}.items())
    return LaunchDescription([GroupAction(actions=[inc])])
"#,
    )
    .unwrap();
    fs::write(
        dir.path().join("child file.yaml"),
        "launch:\n- log_info:\n    message: $(var label)",
    )
    .unwrap();
    let mut launcher = Launcher::default();
    launcher.arguments.insert("robot".into(), "unit 1".into());
    let plan = launcher.plan(root).unwrap();
    assert_eq!(plan.files.len(), 2);
    assert!(matches!(&plan.steps[0].action, Action::Log { message, .. } if message == "unit 1"));
}

#[test]
fn python_node_arguments_are_tokens_not_shell_text() {
    let dir = tempdir().unwrap();
    let root = dir.path().join("root.py");
    fs::write(
        &root,
        r#"
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    return LaunchDescription([Node(
        executable="/bin/echo", name="camera",
        arguments=["", "a' b", LaunchConfiguration("user")],
        parameters=[{"rate": 10}], remappings=[("out", "raw")])])
"#,
    )
    .unwrap();
    let mut launcher = Launcher::default();
    launcher.arguments.insert("user".into(), "r --shell".into());
    let plan = launcher.plan(root).unwrap();
    let Action::Process(p) = &plan.steps[0].action else {
        panic!()
    };
    assert_eq!(
        p.args,
        [
            "",
            "a' b",
            "r --shell",
            "--ros-args",
            "-r",
            "__node:=camera",
            "-r",
            "out:=raw",
            "-p",
            "rate:=10"
        ]
    );
}

#[test]
fn module_side_effects_callbacks_dynamic_control_and_unknown_keywords_fail_closed() {
    let dir = tempdir().unwrap();
    let root = dir.path().join("root.py");
    let marker = dir.path().join("unexpected");
    let imports = "from launch import LaunchDescription\nfrom launch.actions import OpaqueFunction, ExecuteProcess\n";
    for snippet in [
        "return LaunchDescription([OpaqueFunction(function=callback)])",
        "if True:\n        return LaunchDescription([])",
        "return LaunchDescription([ExecuteProcess(cmd=['true'], unsupported=True)])",
        "result = arbitrary()\n    return LaunchDescription([])",
    ] {
        fs::write(
            &root,
            format!("{imports}def generate_launch_description():\n    {snippet}\n"),
        )
        .unwrap();
        assert!(Launcher::default().plan(&root).is_err(), "{snippet}");
    }
    fs::write(&root, format!("open('{}', 'w').close()\n{imports}def generate_launch_description():\n    return LaunchDescription([])\n",marker.display())).unwrap();
    assert!(Launcher::default().plan(root).is_err());
    assert!(!marker.exists());
}

use launch_next::{Action, Launcher, Plan, Process};
use serde_json::json;
use std::{fs, os::unix::fs::PermissionsExt, process::Command};
use tempfile::tempdir;

fn process(plan: &Plan, i: usize) -> &Process {
    let Action::Process(p) = &plan.steps[i].action else {
        panic!("expected process")
    };
    p
}

#[test]
fn container_and_components_have_independent_namespaces_and_typed_parameters() {
    let dir = tempdir().unwrap();
    fs::write(
        dir.path().join("params.yaml"),
        r#"
/**:
  ros__parameters:
    enabled: true
    count: 2
/robot/camera:
  ros__parameters:
    count: 3
    lens:
      offsets: [0.5, -0.125]
other:
  ros__parameters:
    count: 9
"#,
    )
    .unwrap();
    let file = dir.path().join("launch.xml");
    fs::write(
        &file,
        r#"<launch>
        <push_ros_namespace namespace="robot"/>
        <set_parameter name="rate" value="32"/>
        <set_remap from="a" to="b"/>
        <node_container exec="/bin/echo" namespace="host" name="container" load_timeout="2">
            <composable_node pkg="demo" plugin="demo::Unused" unless="true"/>
            <composable_node pkg="demo" plugin="demo::Camera" name="camera">
                <param from="$(dirname)/params.yaml"/>
                <param name="lens"><param name="name" value="'123'"/></param>
                <param name="rate" value="64"/>
                <remap from="in" to="out"/>
                <extra_arg name="use_intra_process_comms" value="true"/>
            </composable_node>
        </node_container>
    </launch>"#,
    )
    .unwrap();
    let plan = Launcher::default().plan(file).unwrap();
    assert_eq!(plan.steps.len(), 2);
    let host = process(&plan, 0);
    assert!(host.shutdown_on_exit);
    assert!(host.args.iter().any(|arg| arg == "__ns:=/robot/host"));
    let client = process(&plan, 1).load.as_ref().unwrap();
    assert_eq!(client.target, "/robot/host/container");
    assert_eq!(client.timeout_sec, 2.);
    assert_eq!(client.components.len(), 1);
    let camera = &client.components[0];
    assert_eq!(camera.namespace, "/robot");
    assert_eq!(camera.remaps, ["a:=b", "in:=out"]);
    assert_eq!(camera.extra_arguments["use_intra_process_comms"], true);
    assert_eq!(
        json!(camera.parameters),
        json!({
            "count":3, "enabled":true, "lens.offsets":[0.5,-0.125], "lens.name":"123", "rate":64
        })
    );
}

#[test]
fn yaml_loads_into_an_existing_container() {
    let dir = tempdir().unwrap();
    let file = dir.path().join("launch.yaml");
    fs::write(
        &file,
        r#"launch:
  - push_ros_namespace:
      namespace: cell
  - load_composable_node:
      target: /external
      composable_node:
        - pkg: demo
          plugin: demo::Node
          param:
            - name: flags
              value: [true, false]
"#,
    )
    .unwrap();
    let plan = Launcher::default().plan(file).unwrap();
    assert_eq!(plan.steps.len(), 1);
    let load = process(&plan, 0).load.as_ref().unwrap();
    assert_eq!(load.target, "/external");
    assert_eq!(load.components[0].namespace, "/cell");
    assert_eq!(load.components[0].parameters["flags"], json!([true, false]));
}

#[cfg(feature = "python-syntax")]
#[test]
fn python_component_descriptions_compile_without_importing_ros() {
    let dir = tempdir().unwrap();
    let file = dir.path().join("launch.py");
    fs::write(&file,r#"
from launch import LaunchDescription
from launch_ros.actions import ComposableNodeContainer, LoadComposableNodes
from launch_ros.descriptions import ComposableNode

def generate_launch_description():
    sensor = ComposableNode(package="demo", plugin="demo::Camera", name="sensor",
        parameters=[{"label": "true", "rate": 12, "gains": [1.25, 2.0]}],
        remappings=[("left", "image")], extra_arguments=[{"use_intra_process_comms": True}])
    container = ComposableNodeContainer(name="host", namespace="robot", executable="/bin/echo",
        composable_node_descriptions=[sensor])
    load = LoadComposableNodes(target_container="/robot/other", composable_node_descriptions=[sensor])
    return LaunchDescription([container, load])
"#).unwrap();
    let plan = Launcher::default().plan(file).unwrap();
    assert_eq!(plan.steps.len(), 3);
    for (i, target) in [(1, "/robot/host"), (2, "/robot/other")] {
        let load = process(&plan, i).load.as_ref().unwrap();
        assert_eq!(load.target, target);
        let node = &load.components[0];
        assert_eq!(node.parameters["label"], "true");
        assert_eq!(node.parameters["rate"], 12);
        assert_eq!(node.parameters["gains"], json!([1.25, 2.0]));
        assert_eq!(node.remaps, ["left:=image"]);
        assert_eq!(node.extra_arguments["use_intra_process_comms"], true);
    }
}

#[test]
fn invalid_loads_fail_before_anything_runs() {
    let dir = tempdir().unwrap();
    let file = dir.path().join("launch.xml");
    for (value, timeout, detail) in [
        ("[1, true]", "1", "mixed"),
        ("[]", "1", "empty"),
        ("1", "0", "timeout"),
        ("1", "NaN", "timeout"),
    ] {
        fs::write(&file,format!(r#"<launch>
            <load_composable_node target="host" load_timeout="{timeout}">
                <composable_node pkg="demo" plugin="demo::Node"><param name="p" value="{value}"/></composable_node>
            </load_composable_node></launch>"#)).unwrap();
        let err = Launcher::default().plan(&file).unwrap_err();
        assert!(format!("{err:#}").contains(detail), "{err:#}");
    }
}

#[test]
fn helper_is_preflighted_receives_json_and_propagates_load_failure() {
    let dir = tempdir().unwrap();
    let helper = dir.path().join("helper");
    fs::write(
        dir.path().join("launch.xml"),
        r#"<launch>
        <executable cmd="touch marker"/>
        <executable cmd="sleep 15"/>
        <load_composable_node target="/container">
            <composable_node pkg="demo" plugin="demo::Node"/>
        </load_composable_node>
    </launch>"#,
    )
    .unwrap();
    let launch = || {
        Command::new(env!("CARGO_BIN_EXE_launch-next"))
            .current_dir(dir.path())
            .env("LAUNCH_NEXT_ROS", &helper)
            .args(["--timeout", "3", "launch.xml"])
            .output()
            .unwrap()
    };
    let missing = launch();
    assert_eq!(missing.status.code(), Some(2));
    assert!(!dir.path().join("marker").exists());
    fs::write(&helper, "#!/bin/sh\ncat\nexit 7\n").unwrap();
    fs::set_permissions(&helper, fs::Permissions::from_mode(0o755)).unwrap();
    let failed = launch();
    assert_eq!(failed.status.code(), Some(7));
    let load: serde_json::Value = serde_json::from_slice(&failed.stdout).unwrap();
    assert_eq!(load["target"], "/container");
    assert_eq!(load["components"][0]["plugin"], "demo::Node");
}

#[test]
fn nav2_managers_only_move_ahead_in_a_local_isolated_container() {
    let dir = tempdir().unwrap();
    let lib = dir.path().join("lib/rclcpp_components");
    fs::create_dir_all(&lib).unwrap();
    for binary in ["component_container", "component_container_isolated"] {
        std::os::unix::fs::symlink("/bin/echo", lib.join(binary)).unwrap();
    }
    let mut launcher = Launcher::default();
    launcher
        .packages
        .prefixes
        .insert("rclcpp_components".into(), dir.path().into());
    let file = dir.path().join("test.xml");
    for (binary, target, combined) in [
        ("component_container_isolated", "/host", true),
        ("component_container", "/host", false),
        ("component_container_isolated", "/another", false),
    ] {
        fs::write(&file,format!(r#"<launch>
          <node pkg="rclcpp_components" exec="{binary}" name="host"/>
          <load_composable_node target="{target}">
            <composable_node pkg="nav2_map_server" plugin="nav2_map_server::MapServer" name="map_server"/>
          </load_composable_node>
          <load_composable_node target="{target}">
            <composable_node pkg="nav2_lifecycle_manager" plugin="nav2_lifecycle_manager::LifecycleManager" name="manager"/>
          </load_composable_node>
        </launch>"#)).unwrap();
        let plan = launcher.plan(&file).unwrap();
        let batch = process(&plan, 1).load.as_ref().unwrap();
        if combined {
            assert_eq!(plan.steps.len(), 2);
            assert_eq!(batch.components[0].name, "manager");
            assert_eq!(batch.components[1].name, "map_server");
        } else {
            assert_eq!(plan.steps.len(), 3);
            assert_eq!(batch.components[0].name, "map_server");
        }
    }
}

use launch_next::{Action, Launcher, Plan, Process};
use std::{fs, os::unix::fs::symlink, path::Path};
use tempfile::tempdir;
use yaml_rust2::YamlLoader;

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
fn nav2_loads_the_manager_and_twelve_servers_with_the_resolved_map() {
    let dir = tempdir().unwrap();
    let root = dir.path().canonicalize().unwrap();
    let mut launcher = Launcher::default();
    stub(
        &mut launcher,
        &root,
        "tf2_ros",
        "static_transform_publisher",
    );
    stub(
        &mut launcher,
        &root,
        "rclcpp_components",
        "component_container",
    );
    launcher
        .packages
        .shares
        .insert("nav2_bringup".into(), root.clone());
    fs::create_dir(root.join("params")).unwrap();
    fs::create_dir(root.join("maps")).unwrap();
    fs::write(
        root.join("params/nav2_params.yaml"),
        r#"map_server:
  ros__parameters:
    yaml_filename: other
planner_server:
  ros__parameters:
    GridBased:
      use_astar: true
    filters: KEEPOUT_ZONE_ENABLED
"#,
    )
    .unwrap();
    fs::write(root.join("maps/tb3_sandbox.yaml"), "image: example.pgm\n").unwrap();
    assert!(
        launcher
            .demo("nav2")
            .unwrap_err()
            .to_string()
            .contains("missing map image")
    );
    fs::write(root.join("maps/example.pgm"), "P2\n1 1\n255\n0\n").unwrap();
    launcher
        .arguments
        .insert("autostart".into(), "false".into());
    let plan = launcher.demo("nav2").unwrap();
    assert_eq!(plan.steps.len(), 6);
    assert!(process(&plan, 4).args.contains(&"--isolated".into()));
    let batch = process(&plan, 5).load.as_ref().unwrap();
    assert_eq!(batch.target, "/nav2_container");
    assert_eq!(batch.components.len(), 13);
    let manager = &batch.components[0];
    assert_eq!(manager.name, "lifecycle_manager_navigation");
    assert_eq!(manager.parameters["autostart"], false);
    let names: Vec<_> = batch.components[1..].iter().map(|s| &s.name).collect();
    assert_eq!(manager.parameters["node_names"], serde_json::json!(names));
    let map = &batch.components[1].parameters;
    assert_eq!(
        map["yaml_filename"],
        root.join("maps/tb3_sandbox.yaml").to_str().unwrap()
    );
    let planner = batch
        .components
        .iter()
        .find(|n| n.name == "planner_server")
        .unwrap();
    assert_eq!(planner.parameters["GridBased.use_astar"], true);
    assert_eq!(planner.parameters["filters"], false);
}

#[test]
fn panda_reads_installed_models_and_disables_execution() {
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
    for pkg in [
        "moveit_resources_panda_description",
        "moveit_resources_panda_moveit_config",
        "moveit_ros_perception",
    ] {
        launcher.packages.shares.insert(pkg.into(), root.into());
    }
    for folder in ["urdf", "config", "launch"] {
        fs::create_dir(root.join(folder)).unwrap();
    }
    for model in ["urdf/panda.urdf", "config/panda.srdf"] {
        fs::write(root.join(model), "<robot name=\"panda\"/>\n").unwrap();
    }
    for yaml in [
        "kinematics",
        "joint_limits",
        "ompl_planning",
        "gripper_moveit_controllers",
    ] {
        fs::write(root.join(format!("config/{yaml}.yaml")), "---\nkey: 4\n").unwrap();
    }
    fs::write(
        root.join("config/sensors_kinect_pointcloud.yaml"),
        "sensors:\n  - sensor_plugin: updater\n",
    )
    .unwrap();
    let plan = launcher.demo("panda").unwrap();
    assert_eq!(plan.steps.len(), 3);
    let group = process(&plan, 2);
    assert_eq!(group.name, "move_group");
    let docs = YamlLoader::load_from_str(group.parameter_yaml.as_deref().unwrap()).unwrap();
    let params = &docs[0]["/**"]["ros__parameters"];
    assert_eq!(
        params["robot_description"].as_str().unwrap(),
        "<robot name=\"panda\"/>\n"
    );
    assert_eq!(params["allow_trajectory_execution"].as_bool(), Some(false));
    assert_eq!(params["ompl"]["key"].as_i64(), Some(4));
    assert_eq!(
        params["point_cloud"]["sensor_plugin"].as_str(),
        Some("updater")
    );
    launcher.arguments.insert("rviz".into(), "true".into());
    fs::write(root.join("launch/moveit.rviz"), "").unwrap();
    let plan = launcher.demo("panda").unwrap();
    assert_eq!(
        process(&plan, 3).args[1],
        root.join("launch/moveit.rviz").to_str().unwrap()
    );
}

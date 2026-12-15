//! Generate the two parameter files used by panda.launch.xml from a sourced MoveIt installation.
use anyhow::{Context, Result, ensure};
use launch_next::Packages;
use std::{env, fs, path::Path};
use yaml_rust2::{Yaml, YamlEmitter, YamlLoader};

fn mapping(text: &str) -> Result<Yaml> {
    let mut docs = YamlLoader::load_from_str(text)?;
    ensure!(
        docs.len() == 1 && docs[0].as_hash().is_some(),
        "expected a single YAML mapping"
    );
    Ok(docs.pop().unwrap())
}

fn append_mapping(result: &mut String, key: Option<&str>, source: &str) -> Result<()> {
    mapping(source)?;
    let indent = if let Some(key) = key {
        result.push_str(&format!("    {key}:\n"));
        "      "
    } else {
        "    "
    };
    for line in source
        .lines()
        .filter(|line| !matches!(line.trim(), "---" | "..."))
    {
        result.push_str(indent);
        result.push_str(line);
        result.push('\n');
    }
    Ok(())
}

fn parameters(packages: &Packages, ament: &str) -> Result<(String, String)> {
    let package_share = |pkg: &str| packages.share(pkg, ament);
    let read = |path: &Path| fs::read_to_string(path).with_context(|| path.display().to_string());
    let config = package_share("moveit_resources_panda_moveit_config")?.join("config");
    let description = package_share("moveit_resources_panda_description")?;
    let urdf = read(&description.join("urdf/panda.urdf"))?;
    let srdf = read(&config.join("panda.srdf"))?;
    for text in [&urdf, &srdf] {
        ensure!(
            roxmltree::Document::parse(text)?
                .root_element()
                .has_tag_name("robot"),
            "expected a robot model"
        );
    }
    let robot = format!(
        "/**:\n  ros__parameters:\n    robot_description: {}\n",
        serde_json::to_string(&urdf)?
    );
    let mut params = format!(
        "{robot}    robot_description_semantic: {}\n",
        serde_json::to_string(&srdf)?
    );
    for (key, file) in [
        ("robot_description_kinematics", "kinematics.yaml"),
        ("robot_description_planning", "joint_limits.yaml"),
        ("ompl", "ompl_planning.yaml"),
    ] {
        append_mapping(&mut params, Some(key), &read(&config.join(file))?)?;
    }
    append_mapping(
        &mut params,
        None,
        &read(&config.join("gripper_moveit_controllers.yaml"))?,
    )?;
    params.push_str("    octomap_resolution: 0.1\n");
    if package_share("moveit_ros_perception").is_ok() {
        // Panda's resource file uses a list of plugin mappings. MoveIt 2
        // expects a list of sensor names with a separate map for each name.
        let source = read(&config.join("sensors_kinect_pointcloud.yaml"))?;
        let sensor = &mapping(&source)?["sensors"][0];
        ensure!(
            sensor["sensor_plugin"].as_str().is_some(),
            "expected Panda point cloud updater"
        );
        let mut plugin = String::new();
        YamlEmitter::new(&mut plugin).dump(sensor)?;
        params.push_str("    sensors: [point_cloud]\n");
        append_mapping(&mut params, Some("point_cloud"), &plugin)?;
    }
    params.push_str(concat!(
        "    planning_pipelines: [ompl]\n",
        "    default_planning_pipeline: ompl\n",
        "    allow_trajectory_execution: false\n",
        "    moveit_manage_controllers: false\n",
        "    publish_robot_description_semantic: true\n",
        "    publish_planning_scene: true\n",
        "    publish_geometry_updates: true\n",
        "    publish_state_updates: true\n",
        "    publish_transforms_updates: true\n",
    ));
    mapping(&params)?;
    Ok((robot, params))
}

fn main() -> Result<()> {
    let ament = env::var("AMENT_PREFIX_PATH").context("source the ROS environment first")?;
    let (robot, group) = parameters(&Packages::default(), &ament)?;
    let out = Path::new(env!("CARGO_MANIFEST_DIR")).join("target/panda");
    fs::create_dir_all(&out)?;
    fs::write(out.join("robot.yaml"), robot)?;
    fs::write(out.join("move_group.yaml"), group)?;
    Ok(())
}

#[test]
fn panda_reads_installed_models_and_disables_execution() {
    let dir = tempfile::tempdir().unwrap();
    let root = dir.path();
    let mut packages = Packages::default();
    for pkg in [
        "moveit_resources_panda_description",
        "moveit_resources_panda_moveit_config",
        "moveit_ros_perception",
    ] {
        packages.shares.insert(pkg.into(), root.into());
    }
    for folder in ["urdf", "config"] {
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
    let (robot, group) = parameters(&packages, "").unwrap();
    let state_publisher = mapping(&robot).unwrap();
    let docs = YamlLoader::load_from_str(&group).unwrap();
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
    assert_eq!(
        state_publisher["/**"]["ros__parameters"]["robot_description"],
        params["robot_description"]
    );
}

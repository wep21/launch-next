//! Native headless demos for ROS 2 Lyrical. All model and map data comes
//! from the caller's installation. Planning only reads files.
use crate::{
    Action, Component, Launcher, Load, Plan, Process,
    components::flatten,
    substitution::{Scope, boolean},
};
use anyhow::{Context, Result, bail, ensure};
use std::{
    fs,
    path::{Path, PathBuf},
    time::Duration,
};
use yaml_rust2::{Yaml, YamlEmitter, YamlLoader};

impl Launcher {
    /// Construct a native demo plan without importing the upstream Python launch files.
    pub fn demo(&self, name: &str) -> Result<Plan> {
        let mut d = Demo {
            launcher: self,
            scope: Scope::default(),
            plan: Plan::default(),
        };
        match name {
            "panda" => d.panda()?,
            "nav2" => d.nav2()?,
            _ => bail!("unknown demo '{name}', expected panda or nav2"),
        }
        Ok(d.plan)
    }
}

struct Demo<'a> {
    launcher: &'a Launcher,
    scope: Scope,
    plan: Plan,
}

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

impl Demo<'_> {
    fn validate(&self, allowed: &[&str]) -> Result<()> {
        for key in self.launcher.arguments.keys() {
            ensure!(
                allowed.contains(&key.as_str()),
                "unsupported demo option '{key}'"
            );
        }
        Ok(())
    }

    fn flag(&self, key: &str, default: bool) -> Result<bool> {
        self.launcher
            .arguments
            .get(key)
            .map_or(Ok(default), |s| boolean(s))
    }

    fn share(&self, package: &str) -> Result<PathBuf> {
        self.launcher.packages.share(package, &self.scope.ament())
    }

    fn read(&mut self, path: &Path) -> Result<String> {
        let text = fs::read_to_string(path).with_context(|| path.display().to_string())?;
        self.plan.files.push(path.to_owned());
        Ok(text)
    }

    fn exec(&self, package: &str, program: &str, name: &str) -> Result<Process> {
        let path = self
            .launcher
            .packages
            .executable(package, program, &self.scope.ament())?;
        let mut p = Process::new(path);
        p.name = name.into();
        p.args = vec!["--ros-args".into(), "-r".into(), format!("__node:={name}")];
        p.shutdown_on_exit = true;
        Ok(p)
    }

    fn push(&mut self, p: Process) {
        self.plan.push(Duration::ZERO, Action::Process(p));
    }

    fn transform(&mut self, from: &str, to: &str, x: f64, y: f64) -> Result<()> {
        let mut p = self.exec(
            "tf2_ros",
            "static_transform_publisher",
            &format!("tf_{from}_{to}"),
        )?;
        p.args.splice(
            ..0,
            [
                "--x".into(),
                x.to_string(),
                "--y".into(),
                y.to_string(),
                "--frame-id".into(),
                from.into(),
                "--child-frame-id".into(),
                to.into(),
            ],
        );
        self.push(p);
        Ok(())
    }

    fn panda(&mut self) -> Result<()> {
        self.validate(&["rviz"])?;
        let share = self.share("moveit_resources_panda_moveit_config")?;
        let config = share.join("config");
        let description = self.share("moveit_resources_panda_description")?;
        let urdf = self.read(&description.join("urdf/panda.urdf"))?;
        let srdf = self.read(&config.join("panda.srdf"))?;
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
            append_mapping(&mut params, Some(key), &self.read(&config.join(file))?)?;
        }
        append_mapping(
            &mut params,
            None,
            &self.read(&config.join("gripper_moveit_controllers.yaml"))?,
        )?;
        params.push_str("    octomap_resolution: 0.1\n");
        if self.share("moveit_ros_perception").is_ok() {
            // Panda's resource file uses a list of plugin mappings. MoveIt 2
            // expects a list of sensor names with a separate map for each name.
            let source = self.read(&config.join("sensors_kinect_pointcloud.yaml"))?;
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
        let mut rsp = self.exec(
            "robot_state_publisher",
            "robot_state_publisher",
            "robot_state_publisher",
        )?;
        rsp.parameter_yaml = Some(robot);
        self.push(rsp);
        self.transform("world", "panda_link0", 0., 0.)?;
        let mut group = self.exec("moveit_ros_move_group", "move_group", "move_group")?;
        // A global __node remapping would rename MoveIt's internal nodes too.
        group.args = vec!["--ros-args".into()];
        group.parameter_yaml = Some(params.clone());
        self.push(group);
        if self.flag("rviz", false)? {
            let mut rviz = self.exec("rviz2", "rviz2", "rviz2")?;
            let file = share.join("launch/moveit.rviz");
            ensure!(file.is_file(), "missing {}", file.display());
            rviz.args
                .splice(..0, ["-d".into(), file.display().to_string()]);
            rviz.parameter_yaml = Some(params);
            self.push(rviz);
        }
        Ok(())
    }

    fn nav2(&mut self) -> Result<()> {
        self.validate(&[
            "map",
            "params_file",
            "use_composition",
            "autostart",
            "graph",
        ])?;
        let file = |key: &str, rel: &str| -> Result<PathBuf> {
            let p = match self.launcher.arguments.get(key) {
                Some(p) => PathBuf::from(p),
                None => self.share("nav2_bringup")?.join(rel),
            };
            p.canonicalize()
                .with_context(|| format!("resolving {}", p.display()))
        };
        let path = file("params_file", "params/nav2_params.yaml")?;
        let map = file("map", "maps/tb3_sandbox.yaml")?;
        let graph = self
            .launcher
            .arguments
            .get("graph")
            .cloned()
            .unwrap_or_default();
        let composed = self.flag("use_composition", true)?;
        let autostart = self.flag("autostart", true)?;
        let map_description = mapping(&self.read(&map)?)?;
        let image = map_description["image"]
            .as_str()
            .context("map YAML requires image")?;
        ensure!(
            map.parent().unwrap().join(image).is_file(),
            "missing map image {image}"
        );
        let raw = self.read(&path)?;
        let yaml = self
            .scope
            .eval(&raw, &path, &self.launcher.packages)?
            .replace("KEEPOUT_ZONE_ENABLED", "false")
            .replace("SPEED_ZONE_ENABLED", "false");
        let settings = mapping(&yaml)?;
        // Fixed frames for a stationary demonstration. No robot driver or motion goals.
        // The origin in tb3_sandbox lies inside an obstacle.
        self.transform("map", "odom", -0.5, 0.5)?;
        for (from, to) in [
            ("odom", "base_footprint"),
            ("base_footprint", "base_link"),
            ("base_link", "base_scan"),
        ] {
            self.transform(from, to, 0., 0.)?;
        }

        let mut batch = Vec::new();
        let mut names = Vec::new();
        for &(pkg, executable, name, plugin) in SERVERS {
            let mut spec = Component {
                name: name.into(),
                package: pkg.into(),
                plugin: plugin.into(),
                remaps: vec!["/tf:=tf".into(), "/tf_static:=tf_static".into()],
                ..Component::default()
            };
            if matches!(
                name,
                "controller_server" | "behavior_server" | "velocity_smoother"
            ) {
                spec.remaps.push("cmd_vel:=cmd_vel_nav".into());
            }
            if name == "lifecycle_manager_navigation" {
                spec.parameters
                    .insert("node_names".into(), serde_json::Value::Array(names.clone()));
                spec.parameters.insert("autostart".into(), autostart.into());
            } else {
                names.push(name.into());
            }
            if name == "map_server" {
                spec.parameters
                    .insert("yaml_filename".into(), map.display().to_string().into());
            }
            if name == "route_server" && !graph.is_empty() {
                spec.parameters
                    .insert("graph_filepath".into(), graph.clone().into());
            }
            if composed {
                let params = &settings[name]["ros__parameters"];
                if !params.is_badvalue() {
                    let mut base = Default::default();
                    flatten(params, "", &mut base)
                        .with_context(|| format!("parameters for {name}"))?;
                    base.append(&mut spec.parameters);
                    spec.parameters = base;
                }
                batch.push(spec);
            } else {
                let mut p = self.exec(pkg, executable, name)?;
                p.parameter_yaml = Some(yaml.clone());
                for remap in spec.remaps {
                    p.args.extend(["-r".into(), remap]);
                }
                for (key, value) in spec.parameters {
                    p.args.extend(["-p".into(), format!("{key}:={value}")]);
                }
                self.push(p);
            }
        }
        if composed {
            // Register the manager's pre-shutdown callback before the managed
            // nodes start dropping their bonds. Its executor waits for discovery.
            batch.rotate_right(1);
            let mut container =
                self.exec("rclcpp_components", "component_container", "nav2_container")?;
            // Each lifecycle server gets its own executor, like the standalone processes.
            container.args.insert(0, "--isolated".into());
            // Nested costmaps consume their own sections from global ROS arguments.
            container.parameter_yaml = Some(yaml);
            self.push(container);
            self.push(
                Load {
                    target: "/nav2_container".into(),
                    timeout_sec: 60.,
                    components: batch,
                }
                .process()?,
            );
        }
        Ok(())
    }
}

// Package, executable, node name, plugin. Collect all node names before
// constructing the manager, then load it first in an isolated container.
const SERVERS: &[(&str, &str, &str, &str)] = &[
    (
        "nav2_map_server",
        "map_server",
        "map_server",
        "nav2_map_server::MapServer",
    ),
    (
        "nav2_controller",
        "controller_server",
        "controller_server",
        "nav2_controller::ControllerServer",
    ),
    (
        "nav2_smoother",
        "smoother_server",
        "smoother_server",
        "nav2_smoother::SmootherServer",
    ),
    (
        "nav2_planner",
        "planner_server",
        "planner_server",
        "nav2_planner::PlannerServer",
    ),
    (
        "nav2_route",
        "route_server",
        "route_server",
        "nav2_route::RouteServer",
    ),
    (
        "nav2_behaviors",
        "behavior_server",
        "behavior_server",
        "behavior_server::BehaviorServer",
    ),
    (
        "nav2_velocity_smoother",
        "velocity_smoother",
        "velocity_smoother",
        "nav2_velocity_smoother::VelocitySmoother",
    ),
    (
        "nav2_collision_monitor",
        "collision_monitor",
        "collision_monitor",
        "nav2_collision_monitor::CollisionMonitor",
    ),
    (
        "nav2_bt_navigator",
        "bt_navigator",
        "bt_navigator",
        "nav2_bt_navigator::BtNavigator",
    ),
    (
        "nav2_waypoint_follower",
        "waypoint_follower",
        "waypoint_follower",
        "nav2_waypoint_follower::WaypointFollower",
    ),
    (
        "opennav_docking",
        "opennav_docking",
        "docking_server",
        "opennav_docking::DockingServer",
    ),
    (
        "opennav_following",
        "opennav_following",
        "following_server",
        "opennav_following::FollowingServer",
    ),
    (
        "nav2_lifecycle_manager",
        "lifecycle_manager",
        "lifecycle_manager_navigation",
        "nav2_lifecycle_manager::LifecycleManager",
    ),
];

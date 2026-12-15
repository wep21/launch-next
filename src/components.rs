//! Translate component actions into a typed batch for the native ROS service client.
use crate::{Packages, Process, frontend::Entity, process, substitution::Scope};
use anyhow::{Context, Result, bail, ensure};
use serde::{Deserialize, Serialize};
use serde_json::Value;
use std::{collections::BTreeMap, env, fs, path::Path};
use yaml_rust2::{Yaml, YamlLoader};

pub type Params = BTreeMap<String, Value>;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Load {
    pub target: String,
    pub timeout_sec: f64,
    pub components: Vec<Component>,
}

#[derive(Debug, Clone, Serialize, Deserialize, Default)]
pub struct Component {
    pub package: String,
    pub plugin: String,
    pub name: String,
    pub namespace: String,
    pub remaps: Vec<String>,
    pub parameters: Params,
    pub extra_arguments: Params,
}

impl Load {
    // Nav2 registers its ROS pre-shutdown callbacks in construction order.
    // An isolated manager can wait for the servers on its own executor. It
    // should release their bonds before individual servers start shutting down.
    pub(crate) fn managers_first(&mut self) {
        self.components
            .sort_by_key(|c| c.plugin != "nav2_lifecycle_manager::LifecycleManager");
    }

    pub fn process(self) -> Result<Process> {
        ensure!(!self.components.is_empty(), "empty component batch");
        ensure!(
            self.timeout_sec.is_finite() && self.timeout_sec > 0.,
            "invalid component timeout"
        );
        ensure!(
            self.target.starts_with('/') && self.target.len() > 1,
            "expected an absolute container name"
        );
        let helper = match env::var_os("LAUNCH_NEXT_ROS") {
            Some(path) => path.into(),
            None => env::current_exe()?.with_file_name("launch-next-ros"),
        };
        let mut p = Process::new(helper);
        p.name = format!("load {}", self.target);
        p.load = Some(self);
        Ok(p)
    }
}

pub(crate) fn scalar(v: &Yaml) -> Result<Value> {
    Ok(match v {
        Yaml::String(s) => Value::String(s.clone()),
        Yaml::Boolean(b) => Value::Bool(*b),
        Yaml::Integer(n) => Value::from(*n),
        Yaml::Real(x) => {
            let f = x.parse::<f64>()?;
            ensure!(f.is_finite(), "non-finite parameter");
            Value::from(f)
        }
        Yaml::Array(items) => {
            let values = items.iter().map(scalar).collect::<Result<Vec<_>>>()?;
            let first = values
                .first()
                .context("empty arrays need an explicit ROS type")?;
            ensure!(
                values.iter().all(|v| !v.is_array()
                    && v.is_boolean() == first.is_boolean()
                    && v.is_string() == first.is_string()
                    && v.is_i64() == first.is_i64()),
                "mixed or nested parameter array"
            );
            Value::Array(values)
        }
        _ => bail!("parameter requires a scalar or homogeneous array"),
    })
}

fn decode(raw: &str) -> Result<Value> {
    if raw.is_empty() {
        return Ok(Value::String(String::new()));
    }
    let yaml = YamlLoader::load_from_str(raw)?;
    ensure!(yaml.len() == 1, "expected one parameter value");
    scalar(&yaml[0]).with_context(|| format!("invalid parameter '{raw}'"))
}

pub(crate) fn flatten(node: &Yaml, path: &str, into: &mut Params) -> Result<()> {
    for (k, v) in node.as_hash().context("expected parameter mapping")? {
        let key = format!(
            "{path}{}",
            k.as_str().context("parameter key must be a string")?
        );
        if v.as_hash().is_some() {
            flatten(v, &format!("{key}."), into)?;
        } else {
            into.insert(key.clone(), scalar(v).with_context(|| key)?);
        }
    }
    Ok(())
}

pub(crate) fn parameters(
    file: &Path,
    node: &str,
    namespace: &str,
    into: &mut Params,
) -> Result<()> {
    let text = fs::read_to_string(file).with_context(|| file.display().to_string())?;
    let yaml = YamlLoader::load_from_str(&text)?;
    ensure!(yaml.len() == 1, "expected one parameter document");
    let matched = select(&yaml[0], node, namespace, into)?;
    ensure!(
        matched,
        "no matching parameters for {} in {}",
        process::namespace(namespace, node),
        file.display()
    );
    Ok(())
}

fn select(root: &Yaml, node: &str, namespace: &str, into: &mut Params) -> Result<bool> {
    let full = process::namespace(namespace, node);
    let mut matched = false;
    for selector in ["/**", node, full.as_str()] {
        if !selector.is_empty() && !root[selector]["ros__parameters"].is_badvalue() {
            flatten(&root[selector]["ros__parameters"], "", into)?;
            matched = true;
        }
    }
    let ns = namespace.trim_matches('/');
    if !ns.is_empty() {
        for name in [ns, namespace] {
            let nested = &root[name][node]["ros__parameters"];
            if !nested.is_badvalue() {
                flatten(nested, "", into)?;
                matched = true;
            }
        }
    }
    Ok(matched)
}

fn component(
    e: &Entity,
    scope: &Scope,
    file: &Path,
    packages: &Packages,
) -> Result<Option<Component>> {
    let eval = |raw: &str| scope.eval(raw, file, packages);
    e.action(
        &["name", "pkg", "plugin", "namespace"],
        &["param", "remap", "extra_arg"],
    )?;
    ensure!(
        e.get("if").is_none() || e.get("unless").is_none(),
        "cannot combine if and unless"
    );
    for (key, skip) in [("if", false), ("unless", true)] {
        if let Some(value) = e.get(key)
            && crate::substitution::boolean(&eval(value)?)? == skip
        {
            return Ok(None);
        }
    }
    let mut spec = Component {
        package: eval(e.require("pkg")?)?,
        plugin: eval(e.require("plugin")?)?,
        name: eval(e.get("name").unwrap_or_default())?,
        namespace: process::namespace(
            &scope.namespace,
            &eval(e.get("namespace").unwrap_or_default())?,
        ),
        ..Component::default()
    };
    ensure!(
        !spec.package.is_empty() && !spec.plugin.is_empty(),
        "empty component package or plugin"
    );
    let mut args = scope.ros.clone();
    for item in &e.children {
        match item.tag.as_str() {
            "remap" => {
                item.check(&["from", "to"], &[])?;
                args.extend([
                    "-r".into(),
                    format!(
                        "{}:={}",
                        eval(item.require("from")?)?,
                        eval(item.require("to")?)?
                    ),
                ]);
            }
            "param" if crate::parameters::transformed(item) => {
                let root = crate::parameters::resolve(item, &eval)?;
                select(&root, &spec.name, &spec.namespace, &mut spec.parameters)?;
            }
            "param" => process::parameter(item, "", &eval, &mut args)?,
            "extra_arg" => {
                item.check(&["name", "value"], &[])?;
                spec.extra_arguments.insert(
                    eval(item.require("name")?)?,
                    decode(&eval(item.require("value")?)?)?,
                );
            }
            _ => unreachable!(),
        }
    }
    let (pairs, rest) = args.as_chunks::<2>();
    ensure!(rest.is_empty(), "incomplete ROS argument");
    for pair in pairs {
        match pair[0].as_str() {
            "-r" => spec.remaps.push(pair[1].clone()),
            "-p" => {
                let (key, value) = pair[1].split_once(":=").context("invalid parameter")?;
                spec.parameters.insert(key.into(), decode(value)?);
            }
            "--params-file" => parameters(
                Path::new(&pair[1]),
                &spec.name,
                &spec.namespace,
                &mut spec.parameters,
            )?,
            _ => bail!("unsupported component option {}", pair[0]),
        }
    }
    Ok(Some(spec))
}

pub(crate) fn build(
    e: &Entity,
    s: &Scope,
    file: &Path,
    packages: &Packages,
) -> Result<Vec<Process>> {
    let eval = |raw: &str| s.eval(raw, file, packages);
    let mut processes = Vec::new();
    let target = if e.tag == "node_container" {
        let mut container = e.clone();
        container.tag = "node".into();
        container.children.retain(|c| c.tag != "composable_node");
        container.attrs.remove("load_timeout");
        let ns = process::namespace(&s.namespace, &eval(e.get("namespace").unwrap_or_default())?);
        let name = eval(e.require("name")?)?;
        ensure!(!name.is_empty(), "empty container name");
        let mut p = process::build(&container, s, file, packages)?;
        ensure!(
            p.respawn.is_none(),
            "automatic component reloading on respawn is unsupported"
        );
        p.shutdown_on_exit = true;
        processes.push(p);
        process::namespace(&ns, &name)
    } else {
        e.action(&["target", "load_timeout"], &["composable_node"])?;
        let name = eval(e.require("target")?)?;
        ensure!(!name.is_empty(), "empty target name");
        process::namespace(&s.namespace, &name)
    };
    let mut components = Vec::new();
    for item in e.children.iter().filter(|c| c.tag == "composable_node") {
        if let Some(spec) = component(item, s, file, packages)? {
            components.push(spec);
        }
    }
    if !components.is_empty() {
        let timeout_sec = eval(e.get("load_timeout").unwrap_or("30"))?.parse()?;
        let mut client = Load {
            target,
            timeout_sec,
            components,
        }
        .process()?;
        client.env = s.env.clone();
        processes.push(client);
    }
    Ok(processes)
}

// Only coordinate consecutive, simultaneous requests to a container that this
// plan starts. External containers have an unknown executor and lifetime.
pub(crate) fn order_isolated_loads(steps: &mut Vec<crate::Step>) {
    use crate::{Action, Step};
    fn isolated(p: &Process) -> Option<String> {
        if p.program.parent()?.file_name()? != "rclcpp_components" {
            return None;
        }
        match p.program.file_name()?.to_str()? {
            "component_container_isolated" => {}
            "component_container" if p.args.iter().any(|a| a == "--isolated") => {}
            _ => return None,
        }
        let remap = |key: &str| {
            p.args.windows(2).find_map(|pair| {
                if pair[0] == "-r" {
                    pair[1].strip_prefix(key)
                } else {
                    None
                }
            })
        };
        Some(process::namespace(
            remap("__ns:=").unwrap_or_default(),
            remap("__node:=")?,
        ))
    }
    fn request(step: &Step) -> Option<&Load> {
        let Action::Process(p) = &step.action else {
            return None;
        };
        p.load.as_ref()
    }

    let mut index = 0;
    while index < steps.len() {
        let host = &steps[index];
        index += 1;
        let Action::Process(p) = &host.action else {
            continue;
        };
        let Some(target) = isolated(p) else { continue };
        let Some(first) = steps.get(index) else { break };
        let Action::Process(client) = &first.action else {
            continue;
        };
        let Some(load) = &client.load else { continue };
        let count = steps[index..]
            .iter()
            .take_while(|step| {
                let Action::Process(p) = &step.action else {
                    return false;
                };
                step.after == host.after
                    && p.env == client.env
                    && p.program == client.program
                    && p.load
                        .as_ref()
                        .is_some_and(|l| l.target == target && l.timeout_sec == load.timeout_sec)
            })
            .count();
        if !steps[index..index + count]
            .iter()
            .filter_map(request)
            .flat_map(|l| &l.components)
            .any(|c| c.plugin == "nav2_lifecycle_manager::LifecycleManager")
        {
            continue;
        }
        let (head, tail) = steps.split_at_mut(index + 1);
        let Action::Process(p) = &mut head[index].action else {
            unreachable!()
        };
        let batch = p.load.as_mut().unwrap();
        for step in &mut tail[..count - 1] {
            let Action::Process(p) = &mut step.action else {
                unreachable!()
            };
            batch
                .components
                .append(&mut p.load.as_mut().unwrap().components);
        }
        batch.managers_first();
        steps.drain(index + 1..index + count);
    }
}

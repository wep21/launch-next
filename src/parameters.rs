//! In-memory translation of ParameterFile and the scalar subset of RewrittenYaml.
//! Only the supervisor materializes YAML, after the plan succeeds.
use crate::{frontend::Entity, substitution::boolean};
use anyhow::{Context, Result, ensure};
use std::{collections::BTreeMap, fs};
use yaml_rust2::{Yaml, YamlEmitter, YamlLoader};

pub(crate) fn transformed(e: &Entity) -> bool {
    e.tag == "param"
        && e.get("from").is_some()
        && (e
            .get("allow_substs")
            .is_some_and(|s| !matches!(boolean(s), Ok(false)))
            || e.get("root_key").is_some()
            || e.get("convert_types").is_some()
            || !e.children.is_empty())
}

struct Rewrites {
    keys: BTreeMap<String, Yaml>,
    values: BTreeMap<String, Yaml>,
}

impl Rewrites {
    fn apply(&self, node: &mut Yaml, depth: usize) -> Result<()> {
        ensure!(depth < 128, "parameter nesting too deep");
        match node {
            Yaml::Hash(items) => {
                for (key, value) in items {
                    if !matches!(value, Yaml::Hash(_) | Yaml::Array(_))
                        && let Some(v) = key.as_str().and_then(|k| self.keys.get(k))
                    {
                        *value = v.clone();
                    }
                    self.apply(value, depth + 1)?;
                }
            }
            Yaml::Array(items) => {
                for value in items {
                    self.apply(value, depth + 1)?;
                }
            }
            Yaml::String(s) => {
                if let Some(rewrite) = self.values.get(s) {
                    *node = rewrite.clone();
                }
            }
            _ => {}
        }
        Ok(())
    }
}

fn convert(value: String, typed: bool) -> Yaml {
    if typed {
        if let Ok(i) = value.parse::<i64>() {
            return Yaml::Integer(i);
        }
        if value.contains('.') && value.parse::<f64>().is_ok_and(f64::is_finite) {
            return Yaml::Real(value);
        }
        if let Ok(flag) = value.to_ascii_lowercase().parse::<bool>() {
            return Yaml::Boolean(flag);
        }
    }
    Yaml::String(value)
}

pub(crate) fn resolve(e: &Entity, eval: &impl Fn(&str) -> Result<String>) -> Result<Yaml> {
    e.check(
        &["from", "root_key", "convert_types", "allow_substs"],
        &["rewrite_param", "rewrite_value"],
    )?;
    let path = eval(e.require("from")?)?;
    let allow = boolean(&eval(e.get("allow_substs").unwrap_or("false"))?)?;
    let typed = boolean(&eval(e.get("convert_types").unwrap_or("false"))?)?;
    let mut text = fs::read_to_string(&path).with_context(|| path.clone())?;
    if allow {
        text = eval(&text)?;
    }
    let mut docs = YamlLoader::load_from_str(&text).with_context(|| path.clone())?;
    ensure!(
        docs.len() == 1 && docs[0].as_hash().is_some(),
        "expected a single YAML mapping in {path}"
    );
    let mut root = docs.pop().unwrap();
    let mut rules = Rewrites {
        keys: BTreeMap::new(),
        values: BTreeMap::new(),
    };
    for item in &e.children {
        item.check(&["name", "value"], &[])?;
        let map = if item.tag == "rewrite_param" {
            &mut rules.keys
        } else {
            &mut rules.values
        };
        map.insert(
            item.require("name")?.to_string(),
            convert(eval(item.require("value")?)?, typed),
        );
    }
    rules.apply(&mut root, 0)?;
    let namespace = eval(e.get("root_key").unwrap_or(""))?;
    if !namespace.is_empty() {
        root = Yaml::Hash([(Yaml::String(namespace), root)].into_iter().collect());
    }
    Ok(root)
}

pub(crate) fn emit(root: &Yaml) -> Result<String> {
    let mut text = String::new();
    YamlEmitter::new(&mut text).dump(root)?;
    text.push('\n');
    Ok(text)
}

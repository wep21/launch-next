//! XML and YAML normalize to the same small action tree before any expansion.
use anyhow::{Context, Result, bail, ensure};
use serde::Serialize;
use std::{collections::BTreeMap, fs, path::Path};
use yaml_rust2::{Yaml, YamlLoader};

#[derive(Clone, Debug, Default)]
pub(crate) struct Entity {
    pub tag: String,
    pub line: Option<usize>,
    pub attrs: BTreeMap<String, String>,
    pub children: Vec<Entity>,
}

impl Entity {
    pub fn get(&self, key: &str) -> Option<&str> {
        self.attrs.get(key).map(String::as_str)
    }

    pub fn require(&self, key: &str) -> Result<&str> {
        self.get(key)
            .with_context(|| format!("<{}> requires '{key}'", self.tag))
    }

    pub fn check(&self, attrs: &[&str], children: &[&str]) -> Result<()> {
        for key in self.attrs.keys() {
            ensure!(
                attrs.contains(&key.as_str()),
                "unsupported attribute '{key}' on <{}>",
                self.tag
            );
        }
        for child in &self.children {
            ensure!(
                children.contains(&"*") || children.contains(&child.tag.as_str()),
                "unsupported <{}> under <{}>",
                child.tag,
                self.tag
            );
        }
        Ok(())
    }

    pub fn action(&self, attrs: &[&str], children: &[&str]) -> Result<()> {
        let mut allowed = vec!["if", "unless"];
        allowed.extend_from_slice(attrs);
        self.check(&allowed, children)
    }
}

fn xml(node: roxmltree::Node<'_, '_>, newlines: &[usize], depth: usize) -> Result<Entity> {
    ensure!(depth < 128, "excessive XML nesting");
    ensure!(
        node.tag_name().namespace().is_none(),
        "XML namespaces are unsupported"
    );
    let mut out = Entity {
        tag: node.tag_name().name().to_owned(),
        line: Some(newlines.partition_point(|i| *i < node.range().start) + 1),
        ..Entity::default()
    };
    for a in node.attributes() {
        ensure!(a.namespace().is_none(), "namespaced attribute {}", a.name());
        out.attrs.insert(a.name().into(), a.value().into());
    }
    for child in node.children() {
        if child.is_element() {
            out.children.push(xml(child, newlines, depth + 1)?);
        } else if child.is_text() {
            ensure!(
                child.text().unwrap_or_default().trim().is_empty(),
                "unexpected text under <{}>",
                out.tag
            );
        }
    }
    Ok(out)
}

fn yaml_action(item: &Yaml, depth: usize) -> Result<Entity> {
    let fields = item.as_hash().context("expected a YAML action mapping")?;
    ensure!(fields.len() == 1, "expected one action per YAML entry");
    let (key, value) = fields.iter().next().unwrap();
    yaml_entity(key.as_str().context("expected action name")?, value, depth)
}

fn yaml_entity(tag: &str, body: &Yaml, depth: usize) -> Result<Entity> {
    ensure!(depth < 128, "excessive YAML nesting");
    let mut out = Entity {
        tag: tag.into(),
        ..Entity::default()
    };
    if body.is_null() {
        return Ok(out);
    }
    for (key, val) in body
        .as_hash()
        .with_context(|| format!("expected a mapping for '{tag}'"))?
    {
        let name = key.as_str().context("expected attribute name")?;
        let value = match val {
            Yaml::Array(_) if name == "value" && matches!(tag, "param" | "extra_arg") => {
                serde_json::to_string(&crate::components::scalar(val)?)?
            }
            Yaml::Array(items) => {
                for item in items {
                    out.children.push(if name == "children" {
                        yaml_action(item, depth + 1)?
                    } else {
                        yaml_entity(name, item, depth + 1)?
                    });
                }
                continue;
            }
            Yaml::String(v) | Yaml::Real(v) => v.clone(),
            Yaml::Integer(v) => v.to_string(),
            Yaml::Boolean(v) => v.to_string(),
            _ => bail!("expected a scalar or child list for '{name}'"),
        };
        out.attrs.insert(name.into(), value);
    }
    Ok(out)
}

pub(crate) fn read(path: &Path) -> Result<Vec<Entity>> {
    let text = fs::read_to_string(path)?;
    match path.extension().and_then(|ext| ext.to_str()) {
        Some("xml" | "launch") => {
            let doc = roxmltree::Document::parse(&text)?;
            let newlines: Vec<_> = text.match_indices('\n').map(|(i, _)| i).collect();
            let root = xml(doc.root_element(), &newlines, 0)?;
            ensure!(root.tag == "launch", "expected <launch> root");
            root.check(&[], &["*"])?;
            Ok(root.children)
        }
        Some("yaml" | "yml") => {
            let docs = YamlLoader::load_from_str(&text)?;
            ensure!(
                docs.len() == 1 && docs[0].as_hash().is_some_and(|m| m.len() == 1),
                "expected one document containing a launch sequence"
            );
            docs[0]["launch"]
                .as_vec()
                .context("expected a 'launch' sequence")?
                .iter()
                .map(|item| yaml_action(item, 0))
                .collect()
        }
        #[cfg(feature = "python-syntax")]
        Some("py") => crate::python::compile(&text),
        #[cfg(not(feature = "python-syntax"))]
        Some("py") => bail!("Python syntax support was disabled at build time"),
        _ => bail!("unsupported launch file extension"),
    }
}

#[derive(Debug, Serialize)]
pub struct Argument {
    pub name: String,
    pub default: Option<String>,
    pub description: Option<String>,
    pub choices: Vec<String>,
}

/// Read direct declarations without resolving includes, environment or packages.
pub fn arguments(path: &Path) -> Result<Vec<Argument>> {
    let actions = read(path).with_context(|| path.display().to_string())?;
    actions
        .iter()
        .filter(|e| matches!(e.tag.as_str(), "arg" | "bool_arg"))
        .map(|e| {
            Ok(Argument {
                name: e.require("name")?.into(),
                default: e.get("default").map(str::to_owned),
                description: e.get("description").map(str::to_owned),
                choices: choices(e)?,
            })
        })
        .collect()
}

pub(crate) fn choices(e: &Entity) -> Result<Vec<String>> {
    if e.tag == "bool_arg" {
        ensure!(
            e.children.is_empty(),
            "<bool_arg> cannot have explicit choices"
        );
        return Ok(["true", "false", "True", "False", "TRUE", "FALSE"]
            .map(str::to_owned)
            .into());
    }
    e.children
        .iter()
        .map(|c| {
            ensure!(c.tag == "choice", "unexpected <{}> in argument", c.tag);
            c.check(&["value", "description"], &[])?;
            Ok(c.require("value")?.to_owned())
        })
        .collect()
}

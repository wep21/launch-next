use anyhow::{Context, Result, bail, ensure};
use std::{
    collections::BTreeMap,
    env, fs,
    os::unix::fs::PermissionsExt,
    path::{Path, PathBuf},
};

/// Optional source-tree shares and installed prefixes take precedence over ament.
#[derive(Clone, Debug, Default)]
pub struct Packages {
    pub shares: BTreeMap<String, PathBuf>,
    pub prefixes: BTreeMap<String, PathBuf>,
}

fn leaf(value: &str) -> Result<()> {
    ensure!(
        !value.is_empty() && !value.contains('/') && value != "." && value != "..",
        "expected a single name, got '{value}'"
    );
    Ok(())
}

impl Packages {
    pub(crate) fn prefix(&self, pkg: &str, ament: &str) -> Result<PathBuf> {
        leaf(pkg)?;
        if let Some(p) = self.prefixes.get(pkg) {
            return Ok(p.clone());
        }
        env::split_paths(ament)
            .filter(|p| !p.as_os_str().is_empty())
            .find(|prefix| {
                prefix
                    .join("share/ament_index/resource_index/packages")
                    .join(pkg)
                    .is_file()
            })
            .with_context(|| format!("package '{pkg}' missing from AMENT_PREFIX_PATH and --prefix"))
    }

    /// Resolve a package share directory from overrides or the ament search path.
    pub fn share(&self, pkg: &str, ament: &str) -> Result<PathBuf> {
        leaf(pkg)?;
        if let Some(dir) = self.shares.get(pkg) {
            return Ok(dir.clone());
        }
        Ok(self.prefix(pkg, ament)?.join("share").join(pkg))
    }

    pub(crate) fn executable(&self, pkg: &str, name: &str, ament: &str) -> Result<PathBuf> {
        leaf(name)?;
        let dir = self.prefix(pkg, ament)?.join("lib").join(pkg);
        let program = dir.join(name);
        ensure!(
            runnable(&program),
            "not an executable: {}",
            program.display()
        );
        Ok(program)
    }

    /// Find a launch file by basename within a package, rejecting ambiguous matches.
    pub fn launch_file(&self, package: &str, filename: &str) -> Result<PathBuf> {
        leaf(filename)?;
        let dir = self.share(package, &env::var("AMENT_PREFIX_PATH").unwrap_or_default())?;
        let mut dirs = vec![dir.clone()];
        let mut found = Vec::new();
        while let Some(parent) = dirs.pop() {
            for entry in fs::read_dir(&parent).with_context(|| parent.display().to_string())? {
                let item = entry?;
                if item.file_type()?.is_dir() {
                    dirs.push(item.path());
                } else if item.file_name() == filename && item.path().is_file() {
                    found.push(item.path());
                }
            }
        }
        match found.len() {
            0 => bail!("'{filename}' not found under {}", dir.display()),
            1 => Ok(found.pop().unwrap()),
            _ => bail!("ambiguous launch filename '{filename}': {found:?}"),
        }
    }
}

pub(crate) fn runnable(file: &Path) -> bool {
    file.metadata()
        .is_ok_and(|m| m.is_file() && m.permissions().mode() & 0o111 != 0)
}

/// Make lookup independent of Command's platform-specific PATH and cwd behavior.
pub(crate) fn program(name: &str, path: &str, cwd: &Path) -> Result<PathBuf> {
    ensure!(!name.is_empty(), "empty executable name");
    if name.contains('/') {
        let p = cwd.join(name);
        ensure!(runnable(&p), "not an executable: {}", p.display());
        return Ok(p);
    }
    ensure!(!path.is_empty(), "PATH is unset or empty");
    env::split_paths(path)
        .map(|p| cwd.join(p).join(name))
        .find(|p| runnable(p))
        .with_context(|| format!("'{name}' not found on PATH"))
}

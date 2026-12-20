use std::env;
use std::fs::File;
use std::io::Write;
use std::path::PathBuf;
use std::process::Command;

fn main() {
    let out = &PathBuf::from(env::var_os("OUT_DIR").unwrap());
    File::create(out.join("memory.x"))
        .unwrap()
        .write_all(include_bytes!("memory.x"))
        .unwrap();
    println!("cargo:rustc-link-search={}", out.display());
    println!("cargo:rerun-if-changed=memory.x");
    println!("cargo:rustc-link-arg-bins=--nmagic");
    println!("cargo:rustc-link-arg-bins=-Tlink.x");

    version();
}

/// FW_VERSION (short, for the menu's Info title) and FW_DESCRIBE (full),
/// from `git describe` against the release tags (`v2.0.0` style):
///   on a tag, no local changes:  v2.0.0
///   past it / local changes:     v2.0.0+3, v2.0.0+3*, v2.0.0*
/// Without git or a v tag, both are "v" + the Cargo.toml version.
fn version() {
    let pkg = format!("v{}", env::var("CARGO_PKG_VERSION").unwrap());
    let describe = Command::new("git")
        .args(["describe", "--tags", "--long", "--dirty", "--match", "v[0-9]*"])
        .output()
        .ok()
        .filter(|o| o.status.success())
        .and_then(|o| String::from_utf8(o.stdout).ok())
        .map(|s| s.trim().to_string());

    let (short, full) = match describe.as_deref().and_then(parse) {
        Some((tag, n, dirty)) => {
            let mut short = tag.to_string();
            if n > 0 {
                short += &format!("+{n}");
            }
            if dirty {
                short.push('*');
            }
            (short, describe.clone().unwrap())
        }
        None => (pkg.clone(), pkg),
    };
    println!("cargo:rustc-env=FW_VERSION={short}");
    println!("cargo:rustc-env=FW_DESCRIBE={full}");

    // Re-run on a commit, checkout, tag or staged change, and on source edits
    // (for the dirty mark). Ask git where its directory is: the crate is in a
    // subfolder of the repository. Skip missing paths: they make cargo re-run
    // every build.
    let git_dir = Command::new("git")
        .args(["rev-parse", "--git-dir"])
        .output()
        .ok()
        .filter(|o| o.status.success())
        .and_then(|o| String::from_utf8(o.stdout).ok())
        .map(|s| PathBuf::from(s.trim()));
    let mut watch: Vec<PathBuf> = vec!["src".into(), "Cargo.toml".into()];
    if let Some(g) = git_dir {
        for f in ["HEAD", "index", "refs", "packed-refs"] {
            watch.push(g.join(f));
        }
    }
    for p in watch {
        if p.exists() {
            println!("cargo:rerun-if-changed={}", p.display());
        }
    }
}

/// "v1.0-11-ga2a81e1[-dirty]" -> ("v1.0", 11, dirty).
fn parse(d: &str) -> Option<(&str, u32, bool)> {
    let (d, dirty) = match d.strip_suffix("-dirty") {
        Some(rest) => (rest, true),
        None => (d, false),
    };
    let (rest, _hash) = d.rsplit_once("-g")?;
    let (tag, n) = rest.rsplit_once('-')?;
    Some((tag, n.parse().ok()?, dirty))
}

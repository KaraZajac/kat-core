//! Where the user's own key files are, if the program names a folder. The core never looks for one:
//! until [`set_config_dir`] is called it runs on its embedded keys alone.

use std::path::PathBuf;
use std::sync::RwLock;

static CONFIG_DIR: RwLock<Option<PathBuf>> = RwLock::new(None);

/// Name the folder that holds the user's key files.
pub fn set_config_dir(dir: PathBuf) {
    *CONFIG_DIR.write().unwrap_or_else(|e| e.into_inner()) = Some(dir);
}

/// The folder [`set_config_dir`] named.
pub fn resolve_config_dir() -> Option<PathBuf> {
    CONFIG_DIR.read().unwrap_or_else(|e| e.into_inner()).clone()
}

//! Inspection and manipulation of the process’s environment.

#[cfg(any(feature = "fs", feature = "ramfs"))]
extern crate alloc;

#[cfg(any(feature = "fs", feature = "ramfs"))]
use {crate::StdResult, alloc::string::String};

/// Returns the current working directory as a [`String`].
#[cfg(any(feature = "fs", feature = "ramfs"))]
pub fn current_dir() -> StdResult<String> {
    Ok(ax_api::fs::ax_current_dir()?)
}

/// Changes the current working directory to the specified path.
#[cfg(any(feature = "fs", feature = "ramfs"))]
pub fn set_current_dir(path: &str) -> StdResult {
    ax_api::fs::ax_set_current_dir(path)?;
    Ok(())
}

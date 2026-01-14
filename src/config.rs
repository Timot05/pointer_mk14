use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::fs;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CompileConfig {
    /// Path to the .dek source file
    pub source: PathBuf,

    /// Initial values for free variables (by name)
    /// These values are used at compilation time to properly solve the kinematic structure
    #[serde(default)]
    pub initial_values: HashMap<String, f64>,
}

impl CompileConfig {
    /// Load config from JSON file
    pub fn from_file(path: impl AsRef<Path>) -> anyhow::Result<Self> {
        let contents = fs::read_to_string(path.as_ref())?;
        let config: Self = serde_json::from_str(&contents)?;
        Ok(config)
    }

    /// Save config to JSON file
    pub fn to_file(&self, path: impl AsRef<Path>) -> anyhow::Result<()> {
        let contents = serde_json::to_string_pretty(self)?;
        fs::write(path.as_ref(), contents)?;
        Ok(())
    }

    /// Create a minimal config for a given .dek file
    pub fn minimal(source: impl Into<PathBuf>) -> Self {
        Self {
            source: source.into(),
            initial_values: HashMap::new(),
        }
    }
}

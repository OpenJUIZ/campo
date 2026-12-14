mod archive;
mod parser;
mod path;
mod storage;

use thiserror::Error;

pub use crate::archive::{
    extract_model_zip, extract_model_zip_with_limits, ExtractedModelArchive, ZipExtractLimits,
};
pub use crate::parser::{
    parse_urdf, validate_urdf, CollisionInfo, GeometryInfo, InertiaInfo, InertialInfo, JointInfo,
    JointLimitInfo, JointTypeInfo, LinkInfo, MaterialInfo, ModelStructure, OriginInfo, VisualInfo,
};
pub use crate::path::{resolve_mesh_url, sanitize_relative_mesh_path, validate_model_id};
pub use crate::storage::{InitialPose, MeshFile, ModelMetadata, ModelStorage, NewModel};

/// Error type for model storage, URDF parsing, ZIP extraction, and mesh path resolution.
#[derive(Debug, Error)]
pub enum ModelStorageError {
    #[error("invalid model id: {0}")]
    InvalidModelId(String),

    #[error("invalid model name: {0}")]
    InvalidModelName(String),

    #[error("invalid mesh path or URI: {0}")]
    InvalidPath(String),

    #[error("invalid URDF: {0}")]
    InvalidUrdf(String),

    #[error("invalid ZIP archive: {0}")]
    InvalidArchive(String),

    #[error("model or file not found: {0}")]
    NotFound(String),

    #[error("I/O error: {0}")]
    Io(#[from] std::io::Error),

    #[error("JSON serialization/deserialization error: {0}")]
    Json(#[from] serde_json::Error),
}

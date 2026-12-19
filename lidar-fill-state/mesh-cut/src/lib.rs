
#![cfg_attr(not(test), no_std)]

extern crate core;

pub mod math;
pub mod mesh;
pub mod intersection;
pub mod intersection_graph;
pub mod cut;
pub mod split;
pub mod cap;
pub mod surface_cut;
pub mod reconstruct;
pub mod merge;
pub mod pipeline;
pub mod triangle_cut;
pub mod clip;
pub mod boundary;
pub mod validation;
pub mod surface_clip;

pub use math::Vec3;

pub use mesh::{
    Mesh,
    Triangle,
    CutError,
};

pub use intersection::{
    Segment,
    intersect_triangles,
};

pub use intersection_graph::{
    GraphEdge,
    GraphLoop,
    IntersectionGraph,
};

pub use pipeline::{
    CutConfig,
    CutStats,
    add_intersection_caps,
    build_cap_mesh,
    build_intersection_graph,
    collect_cut_stats,
    validate_cut_output,
};

pub use surface_cut::{
    SurfaceSide,
    classify_point,
    is_negative_side,
};

pub use reconstruct::{
    reconstruct_mesh,
    reconstruct_mesh_with_tolerance,
};

pub use clip::{
    ClipSide,
    clip_triangle,
    clip_mesh,
};

pub use validation::{
    validate_finite_vertices,
    validate_non_degenerate,
    validate_mesh_integrity,
    validate_closed_solid,
};

pub use merge::{
    merge_meshes,
};
pub use cut::{cut_negative_side,cut_with_workspace,CutMesh,Workspace};

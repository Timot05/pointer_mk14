use crate::dual::{self, Dual};
use crate::model::*;
use crate::quaternion::Quaternion;
use crate::rigid_transform::{RigidTransform, mean_rigid_transform, error_between};
use crate::translation::Translation as DualTranslation;
use nalgebra::linalg::LU;
use nalgebra::{DMatrix, DVector};
use serde::Serialize;
use std::collections::{HashMap, HashSet};

#[derive(Serialize, Clone)]
pub struct OneDofRotOp {
    x: f64,
    y: f64,
    z: f64,
    value_index: Option<usize>,
    const_mag: Option<f64>,
}

#[derive(Serialize, Clone)]
pub struct TwoDofRotOp {
    x: f64,
    y: f64,
    z: f64,
    value_index: Option<(usize, usize)>,
    const_mag: Option<(f64, f64)>,
}

#[derive(Serialize, Clone)]
pub struct ThreeDofRotOp {
    x: f64,
    y: f64,
    z: f64,
    value_index: Option<(usize, usize, usize)>,
    const_mag: Option<(f64, f64, f64)>,
}

#[derive(Serialize, Clone)]
pub struct OneDofTransOp {
    x: f64,
    y: f64,
    z: f64,
    value_index: Option<usize>,
    const_mag: Option<f64>,
}

#[derive(Serialize, Clone)]
pub struct TwoDofTransOp {
    x: f64,
    y: f64,
    z: f64,
    value_index: Option<(usize, usize)>,
    const_mag: Option<(f64, f64)>,
}

#[derive(Serialize, Clone)]
pub struct ThreeDofTransOp {
    x: f64,
    y: f64,
    z: f64,
    value_index: Option<(usize, usize, usize)>,
    const_mag: Option<(f64, f64, f64)>,
}

#[derive(Serialize, Clone)]
pub enum SolveOp {
    OneDofRotOp(OneDofRotOp),
    TwoDofRotOp(TwoDofRotOp),
    ThreeDofRotOp(ThreeDofRotOp),
    OneDofTransOp(OneDofTransOp),
    TwoDofTransOp(TwoDofTransOp),
    ThreeDofTransOp(ThreeDofTransOp),
}

#[derive(Clone)]
pub struct OperationChain {
    prev: usize, // nodeID
    op: Vec<SolveOp>,
}

#[derive(Clone)]
pub struct Node {
    current_pos: RigidTransform,
    previous: Vec<OperationChain>,
}

type NodeStore = Vec<Node>;

fn get_value(idx: Option<usize>, const_val: Option<f64>, x: &[Dual]) -> Dual {
    idx.map(|i| x[i]).or_else(|| const_val.map(Dual::constant)).unwrap_or(Dual::constant(0.0))
}

fn get_values_2(idx: Option<(usize, usize)>, const_val: Option<(f64, f64)>, x: &[Dual]) -> (Dual, Dual) {
    idx.map(|(i, j)| (x[i], x[j]))
        .or_else(|| const_val.map(|(a, b)| (Dual::constant(a), Dual::constant(b))))
        .unwrap_or((Dual::constant(0.0), Dual::constant(0.0)))
}

fn get_values_3(idx: Option<(usize, usize, usize)>, const_val: Option<(f64, f64, f64)>, x: &[Dual]) -> (Dual, Dual, Dual) {
    idx.map(|(i, j, k)| (x[i], x[j], x[k]))
        .or_else(|| const_val.map(|(a, b, c)| (Dual::constant(a), Dual::constant(b), Dual::constant(c))))
        .unwrap_or((Dual::constant(0.0), Dual::constant(0.0), Dual::constant(0.0)))
}

fn normalize(x: f64, y: f64, z: f64) -> (f64, f64, f64) {
    let n = (x * x + y * y + z * z).sqrt();
    if n < 1e-10 { (1.0, 0.0, 0.0) } else { (x / n, y / n, z / n) }
}

fn eval_op(op: &SolveOp, x: &[Dual]) -> RigidTransform {
    match op {
        SolveOp::OneDofRotOp(r) => {
            let mag = get_value(r.value_index, r.const_mag, x);
            let (nx, ny, nz) = normalize(r.x, r.y, r.z);
            RigidTransform::from_rotation(Quaternion::exp(&[
                Dual::constant(nx) * mag, Dual::constant(ny) * mag, Dual::constant(nz) * mag
            ]))
        }
        SolveOp::TwoDofRotOp(r) => {
            let (v1, v2) = get_values_2(r.value_index, r.const_mag, x);
            RigidTransform::from_rotation(Quaternion::exp(&[v1, v2, Dual::constant(0.0)]))
        }
        SolveOp::ThreeDofRotOp(r) => {
            let (v1, v2, v3) = get_values_3(r.value_index, r.const_mag, x);
            RigidTransform::from_rotation(Quaternion::exp(&[v1, v2, v3]))
        }
        SolveOp::OneDofTransOp(t) => {
            let mag = get_value(t.value_index, t.const_mag, x);
            let (nx, ny, nz) = normalize(t.x, t.y, t.z);
            RigidTransform::from_translation(DualTranslation::new(
                Dual::constant(nx) * mag, Dual::constant(ny) * mag, Dual::constant(nz) * mag
            ))
        }
        SolveOp::TwoDofTransOp(t) => {
            let (v1, v2) = get_values_2(t.value_index, t.const_mag, x);
            RigidTransform::from_translation(DualTranslation::new(v1, v2, Dual::constant(0.0)))
        }
        SolveOp::ThreeDofTransOp(t) => {
            let (v1, v2, v3) = get_values_3(t.value_index, t.const_mag, x);
            RigidTransform::from_translation(DualTranslation::new(v1, v2, v3))
        }
    }
}

fn forward_pass(chain: &OperationChain, node_store: &NodeStore, x: &[Dual]) -> RigidTransform {
    chain.op.iter().fold(node_store[chain.prev].current_pos, |acc, op| {
        acc.compose(&eval_op(op, x))
    })
}

fn make_residual_fn(node_store: &NodeStore) -> impl Fn(&[Dual]) -> Vec<Dual> + '_ {
    let node_store = node_store.clone();
    move |x: &[Dual]| -> Vec<Dual> {
        node_store.iter()
            .flat_map(|node| {
                let transforms: Vec<RigidTransform> = node.previous.iter()
                    .map(|chain| forward_pass(chain, &node_store, x))
                    .collect();
                if transforms.is_empty() {
                    return vec![];
                }
                let mean_transform = mean_rigid_transform(&transforms);
                transforms.into_iter()
                    .flat_map(|transform| error_between(&transform, &mean_transform))
                    .collect::<Vec<Dual>>()
            })
            .collect()
    }
} 
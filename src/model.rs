#![allow(dead_code)]

use std::collections::HashMap;
use std::sync::atomic::{AtomicUsize, Ordering};

use crate::gradient_solver::*;
use crate::loop_builder;
use crate::server;
use std::sync::Arc;
use tokio::sync::RwLock;

pub type ValueId = String;
pub type OperationId = String;
pub type PositionId = String;
pub type ConstraintId = String;

use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(tag = "type", content = "content")]
pub enum PreCompilationValueType {
    #[serde(rename = "Set")]
    Set(f64),
    #[serde(rename = "UnknownRange")]
    UnknownRange(f64, f64),
    #[serde(rename = "Unknown")]
    UnknownValue,
    #[serde(rename = "FreeRange")]
    FreeRange(f64, f64),
    #[serde(rename = "Free")]
    FreeValue,
}

#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(tag = "type", content = "content")]
pub enum RuntimeValueType {
    #[serde(rename = "Set")]
    Set(f64),
    #[serde(rename = "FreeRange")]
    FreeRange(f64, f64),
    #[serde(rename = "Free")]
    FreeValue,
}

#[derive(Clone, Debug, Deserialize)]
pub enum SolvedValueType {
    EstimatedValue(f64),
    ResolvedValue(f64),
    FixedValue(f64),
}

pub type ValueTag = String;

#[derive(Clone, Debug, Deserialize, Serialize)]
pub struct PreCompilationValue {
    pub tag: Option<ValueTag>,
    pub value: (PreCompilationValueType, RuntimeValueType),
}

#[derive(Clone, Debug)]
pub struct PostCompilationValue {
    pub tag: Option<ValueTag>,
    pub value: (SolvedValueType, RuntimeValueType),
}

#[derive(Clone, Debug)]
pub struct RuntimeValue {
    pub tag: Option<ValueTag>,
    pub value: (SolvedValueType, SolvedValueType),
}

pub type PhysicalValueStore = HashMap<ValueId, PreCompilationValue>;
pub type CompiledValueStore = HashMap<ValueId, PostCompilationValue>;
pub type RuntimeValueStore = HashMap<ValueId, RuntimeValue>;
// used for external solvers
pub type ExternalValueStore = HashMap<ValueId, SolvedValueType>;

#[derive(Clone, Debug, Deserialize, Serialize)]
pub struct Translation {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub mag: ValueId,
}

#[derive(Clone, Debug, Deserialize, Serialize)]
pub struct Rotation {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub mag: ValueId,
}

#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(tag = "type", content = "content")]
pub enum Operation {
    #[serde(rename = "Translation")]
    Translation(Translation),
    #[serde(rename = "Rotation")]
    Rotation(Rotation),
}

pub type OperationStore = HashMap<OperationId, Operation>;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum ConstraintType {
    Coincidence,
    Tangent,
}

#[derive(Clone, Debug, Deserialize, Serialize)]
pub struct Constraint {
    #[serde(rename = "type")]
    pub constraint_type: ConstraintType,
    #[serde(rename = "pos1")]
    pub pos1: PositionId,
    #[serde(rename = "pos2")]
    pub pos2: PositionId,
}

#[derive(Clone, Debug, Deserialize, Serialize)]
pub struct Pos {
    #[serde(rename = "Current")]
    pub current: Option<OperationId>,
    #[serde(rename = "Prev")]
    pub prev: Option<PositionId>,
}

pub type PosValueStore = HashMap<PositionId, Pos>;
pub type ConstraintStore = HashMap<ConstraintId, Constraint>;

#[derive(Clone, Debug)]
pub struct KinematicLoop {
    pub head_predecessor: Vec<PositionId>,
    pub other_predecessor: Vec<PositionId>,
    pub head_value_ids: Vec<ValueId>,
    pub other_value_ids: Vec<ValueId>,
    pub constraint_type: ConstraintType,
}

pub type ResidualFn = Box<dyn Fn(&[f64]) -> Vec<f64> + Send + Sync>;

pub struct KinematicLoopGroup {
    pub loops: Vec<KinematicLoop>,
    pub compile_residual_fn: ResidualFn,
    pub runtime_residual_fn: ResidualFn,
    pub value_id_to_index: HashMap<ValueId, usize>,
}

impl std::fmt::Debug for KinematicLoopGroup {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("KinematicLoopGroup")
            .field("loops", &self.loops)
            .field("compile_residual_fn", &"<function>")
            .field("runtime_residual_fn", &"<function>")
            .field("value_id_to_index", &self.value_id_to_index)
            .finish()
    }
}

pub type KinematicLoopGroupStore = Vec<KinematicLoopGroup>;

#[derive(Clone, Deserialize, Serialize)]
pub struct Model {
    #[serde(rename = "physicalValueStore")]
    pub physical_values: PhysicalValueStore,
    #[serde(rename = "operationStore")]
    pub operations: OperationStore,
    #[serde(rename = "posValueStore")]
    pub positions: PosValueStore,
    #[serde(rename = "constraintStore")]
    pub constraints: ConstraintStore,
}

// Static atomic counters for ID generation (not stored in Model)
static VALUE_ID_COUNTER: AtomicUsize = AtomicUsize::new(0);
static OPERATION_ID_COUNTER: AtomicUsize = AtomicUsize::new(0);
static POSITION_ID_COUNTER: AtomicUsize = AtomicUsize::new(0);
static CONSTRAINT_ID_COUNTER: AtomicUsize = AtomicUsize::new(0);

pub struct CompiledModel {
    pub compiled_values: CompiledValueStore,
    pub kinematic_loop_groups: KinematicLoopGroupStore,
}

impl std::fmt::Debug for CompiledModel {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("CompiledModel")
            .field("compiled_values", &self.compiled_values)
            .field("kinematic_loop_groups", &self.kinematic_loop_groups)
            .finish()
    }
}

pub struct RuntimeModel {
    pub runtime_values: RuntimeValueStore,
}

impl std::fmt::Debug for Model {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Model")
            .field("physical_values", &self.physical_values)
            .field("operations", &self.operations)
            .field("positions", &self.positions)
            .field("constraints", &self.constraints)
            .finish()
    }
}

impl Default for Model {
    fn default() -> Self {
        Self::new()
    }
}

impl Model {
    pub fn new() -> Self {
        let mut model = Self {
            physical_values: HashMap::new(),
            operations: HashMap::new(),
            positions: HashMap::new(),
            constraints: HashMap::new(),
        };
        model.initialize_model();
        model
    }

    fn next_value_id(&mut self) -> ValueId {
        let id = VALUE_ID_COUNTER.fetch_add(1, Ordering::Relaxed);
        format!("_val_{}", id)
    }

    fn next_operation_id(&mut self) -> OperationId {
        let id = OPERATION_ID_COUNTER.fetch_add(1, Ordering::Relaxed);
        format!("_op_{}", id)
    }

    fn next_position_id(&mut self) -> PositionId {
        let id = POSITION_ID_COUNTER.fetch_add(1, Ordering::Relaxed);
        format!("_pos_{}", id)
    }

    fn next_constraint_id(&mut self) -> ConstraintId {
        let id = CONSTRAINT_ID_COUNTER.fetch_add(1, Ordering::Relaxed);
        format!("_constraint_{}", id)
    }

    pub fn initialize_model(&mut self) {
        self.physical_values.clear();
        self.operations.clear();
        self.positions.clear();
        self.constraints.clear();

        let origin_value_id = "zero".to_string();
        self.physical_values.insert(
            origin_value_id.clone(),
            PreCompilationValue {
                tag: None,
                value: (
                    PreCompilationValueType::Set(0.0),
                    RuntimeValueType::Set(0.0),
                ),
            },
        );

        let origin_op_id = "identity".to_string();
        self.operations.insert(
            origin_op_id.clone(),
            Operation::Translation(Translation {
                x: 1.0,
                y: 0.0,
                z: 0.0,
                mag: origin_value_id.clone(),
            }),
        );

        let origin_pos_id = "origin".to_string();
        self.positions.insert(
            origin_pos_id,
            Pos {
                current: Some(origin_op_id),
                prev: None,
            },
        );
    }

    pub fn origin(&mut self) -> PositionId {
        let key = "origin".to_string();
        if !self.positions.contains_key(&key) {
            self.initialize_model();
        }
        key
    }

    pub fn get_value_id_by_tag(&self, tag: &ValueTag) -> Option<ValueId> {
        self.physical_values
            .iter()
            .find(|(_, value)| value.tag.as_ref() == Some(tag))
            .map(|(value_id, _)| value_id.clone())
    }

    pub fn fixed_value(&mut self, value: f64) -> ValueId {
        let id = self.next_value_id();
        self.physical_values.insert(
            id.clone(),
            PreCompilationValue {
                tag: None,
                value: (
                    PreCompilationValueType::Set(value),
                    RuntimeValueType::Set(value),
                ),
            },
        );
        id
    }

    pub fn unknown_value(&mut self) -> ValueId {
        let id = self.next_value_id();
        self.physical_values.insert(
            id.clone(),
            PreCompilationValue {
                tag: None,
                value: (
                    PreCompilationValueType::UnknownValue,
                    RuntimeValueType::FreeValue,
                ),
            },
        );
        id
    }

    pub fn unknown_free_value(&mut self) -> ValueId {
        self.unknown_value()
    }

    pub fn fixed_runtime_free(&mut self, compile_time_value: f64) -> ValueId {
        let id = self.next_value_id();
        self.physical_values.insert(
            id.clone(),
            PreCompilationValue {
                tag: None,
                value: (
                    PreCompilationValueType::Set(compile_time_value),
                    RuntimeValueType::FreeValue,
                ),
            },
        );
        id
    }

    pub fn free_range(&mut self, lower: f64, upper: f64) -> ValueId {
        let id = self.next_value_id();
        self.physical_values.insert(
            id.clone(),
            PreCompilationValue {
                tag: None,
                value: (
                    PreCompilationValueType::UnknownRange(lower, upper),
                    RuntimeValueType::FreeRange(lower, upper),
                ),
            },
        );
        id
    }

    pub fn unknown_range(&mut self, lower: f64, upper: f64) -> ValueId {
        let id = self.next_value_id();
        self.physical_values.insert(
            id.clone(),
            PreCompilationValue {
                tag: None,
                value: (
                    PreCompilationValueType::UnknownRange(lower, upper),
                    RuntimeValueType::FreeValue,
                ),
            },
        );
        id
    }

    pub fn fixed_free_range(
        &mut self,
        compile_time_value: f64,
        runtime_lower: f64,
        runtime_upper: f64,
    ) -> ValueId {
        let id = self.next_value_id();
        self.physical_values.insert(
            id.clone(),
            PreCompilationValue {
                tag: None,
                value: (
                    PreCompilationValueType::Set(compile_time_value),
                    RuntimeValueType::FreeRange(runtime_lower, runtime_upper),
                ),
            },
        );
        id
    }

    pub fn set_tag(&mut self, value_id: &ValueId, tag_value: &str) -> Result<ValueId, String> {
        match self.physical_values.get_mut(value_id) {
            Some(value) => {
                value.tag = Some(tag_value.to_owned());
                Ok(value_id.clone())
            }
            None => Err(format!("Value ID {value_id} not found")),
        }
    }

    pub fn tx(&mut self, mag: ValueId) -> OperationId {
        self.add_translation(1.0, 0.0, 0.0, mag)
    }

    pub fn ty(&mut self, mag: ValueId) -> OperationId {
        self.add_translation(0.0, 1.0, 0.0, mag)
    }

    pub fn tz(&mut self, mag: ValueId) -> OperationId {
        self.add_translation(0.0, 0.0, 1.0, mag)
    }

    fn add_translation(&mut self, x: f64, y: f64, z: f64, mag: ValueId) -> OperationId {
        let id = self.next_operation_id();
        self.operations.insert(
            id.clone(),
            Operation::Translation(Translation { x, y, z, mag }),
        );
        id
    }

    pub fn rx(&mut self, mag: ValueId) -> OperationId {
        self.add_rotation(1.0, 0.0, 0.0, mag)
    }

    pub fn ry(&mut self, mag: ValueId) -> OperationId {
        self.add_rotation(0.0, 1.0, 0.0, mag)
    }

    pub fn rz(&mut self, mag: ValueId) -> OperationId {
        self.add_rotation(0.0, 0.0, 1.0, mag)
    }

    fn add_rotation(&mut self, x: f64, y: f64, z: f64, mag: ValueId) -> OperationId {
        let id = self.next_operation_id();
        self.operations
            .insert(id.clone(), Operation::Rotation(Rotation { x, y, z, mag }));
        id
    }

    pub fn compose(&mut self, current_op: OperationId, prev_pos_id: &PositionId) -> PositionId {
        let pos_id = self.next_position_id();
        let pos = Pos {
            current: Some(current_op),
            prev: Some(prev_pos_id.clone()),
        };
        self.positions.insert(pos_id.clone(), pos);
        pos_id
    }

    pub fn collapse(
        &mut self,
        pos1: &PositionId,
        pos2: &PositionId,
    ) -> Result<ConstraintId, String> {
        self.add_constraint(pos1, pos2, ConstraintType::Tangent)
    }

    pub fn attach(
        &mut self,
        pos1: &PositionId,
        pos2: &PositionId,
    ) -> Result<ConstraintId, String> {
        self.add_constraint(pos1, pos2, ConstraintType::Coincidence)
    }

    fn add_constraint(
        &mut self,
        pos1: &PositionId,
        pos2: &PositionId,
        constraint_type: ConstraintType,
    ) -> Result<ConstraintId, String> {
        if !self.positions.contains_key(pos1) {
            return Err(format!("Position ID {} not found", pos1));
        }
        if !self.positions.contains_key(pos2) {
            return Err(format!("Position ID {} not found", pos2));
        }

        let constraint_id = self.next_constraint_id();
        self.constraints.insert(
            constraint_id.clone(),
            Constraint {
                constraint_type,
                pos1: pos1.clone(),
                pos2: pos2.clone(),
            },
        );
        Ok(constraint_id)
    }

    pub fn build_compiled_model(&self) -> Result<CompiledModel, String> {
        let loop_groups = self.get_kinematic_loops()?;
        let compiled_values = self.get_compiled_values(&loop_groups)?;
        Ok(CompiledModel {
            compiled_values,
            kinematic_loop_groups: loop_groups,
        })
    }

    fn get_kinematic_loops(&self) -> Result<KinematicLoopGroupStore, String> {
        let loops = loop_builder::build_loops(&self.positions, &self.operations, &self.constraints)?;
        Ok(loop_builder::build_loop_groups(&loops))
    }

    fn get_compiled_values(&self, loop_groups: &KinematicLoopGroupStore) -> Result<CompiledValueStore, String> {
        let mut value_id_to_result = HashMap::new();
        for loop_group in loop_groups {
            let (initial_values, solve_op_chain_pairs, index_to_value_id) =
                build_pairs_from_loop_group(loop_group, &self, SolverRun::Compile, None)
                    .map_err(|e| format!("Failed to build pairs from loop group: {}", e))?;

            let concrete_store =
                solve_loop_group_native((initial_values, solve_op_chain_pairs), None)
                    .map_err(|e| format!("Failed to solve loop group: {}", e))?;

            // build a value_id to result map
            for (index, value_id) in index_to_value_id {
                let index_str = index.to_string();
                if let Some(result) = concrete_store.get(&index_str) {
                    value_id_to_result.insert(value_id, result.clone());
                }
            }
        }

        let mut compiled_values = CompiledValueStore::new();
        for (value_id, pre_comp_value) in &self.physical_values {
            let solved_value_type = match &pre_comp_value.value.0 {
                PreCompilationValueType::Set(v) => {
                    // Fixed value - directly transpose to FixedValue
                    SolvedValueType::FixedValue(*v)
                }
                PreCompilationValueType::UnknownRange(_, _)
                | PreCompilationValueType::UnknownValue
                | PreCompilationValueType::FreeRange(_, _)
                | PreCompilationValueType::FreeValue => {
                    // Range or free value - look up in external store
                    match value_id_to_result.get(value_id) {
                        Some(solved_type) => solved_type.clone(),
                        None => {
                            // Not found - use EstimatedValue with zero
                            SolvedValueType::EstimatedValue(0.0)
                        }
                    }
                }
            };

            // Extract the runtime value type from the pre-compilation value
            let runtime_value_type = pre_comp_value.value.1.clone();

            // Create and insert the post-compilation value
            compiled_values.insert(
                value_id.clone(),
                PostCompilationValue {
                    tag: pre_comp_value.tag.clone(),
                    value: (solved_value_type, runtime_value_type),
                },
            );
        }
        Ok(compiled_values)
    }

    // For the sake of testing.
    pub fn define_simple_robot(&mut self) {
        self.initialize_model();
        let origin = self.origin();

        let rz1_mag = self.unknown_free_value();
        self.set_tag(&rz1_mag, "a1").expect("set tag rz1_mag");
        let tx1_mag = self.fixed_value(1.0);
        let rz1 = self.rz(rz1_mag);
        let tx1 = self.tx(tx1_mag);
        let rz2_mag = self.unknown_free_value();
        self.set_tag(&rz2_mag, "a2").expect("set tag rz2_mag");
        let tx2_mag = self.fixed_value(1.0);
        let rz2 = self.rz(rz2_mag);
        let tx2 = self.tx(tx2_mag);

        // Create intermediate positions for each operation
        let pos1_rz = self.compose(rz1, &origin);
        let pos1 = self.compose(tx1, &pos1_rz);
        let pos2_rz = self.compose(rz2, &pos1);
        let pos2 = self.compose(tx2, &pos2_rz);

        let tx_mag = self.fixed_runtime_free(0.5);
        self.set_tag(&tx_mag, "x").expect("set tag tx_mag");
        let tx_op = self.tx(tx_mag);
        let y_pos_tagged = self.fixed_runtime_free(0.5);
        self.set_tag(&y_pos_tagged, "y")
            .expect("set tag y_pos_tagged");
        let ty_op = self.ty(y_pos_tagged);
        let pos3_tx = self.compose(tx_op, &origin);
        let pos3 = self.compose(ty_op, &pos3_tx);
        self.attach(&pos2, &pos3).expect("attach pos1-pos2");
    }

    // For the sake of more testing.
    pub fn define_5_bar_linkage(&mut self) {
        self.initialize_model();

        let origin = self.origin();

        let a1 = self.fixed_runtime_free(1.5707963268);
        self.set_tag(&a1, "a1").expect("set tag a1");
        let a2 = self.fixed_runtime_free(1.5707963268);
        self.set_tag(&a2, "a2").expect("set tag a2");

        let rz1 = self.rz(a1);
        let tx1_mag = self.fixed_value(0.1);
        let tx1 = self.tx(tx1_mag);
        let rz2_mag = self.unknown_free_value();
        let rz2 = self.rz(rz2_mag);
        let tx2_mag = self.fixed_value(0.1);
        let tx2 = self.tx(tx2_mag);

        // Create intermediate positions for each operation
        let pos1_rz = self.compose(rz1, &origin);
        let pos1 = self.compose(tx1, &pos1_rz);
        let pos2_rz = self.compose(rz2, &pos1);
        let pos2 = self.compose(tx2, &pos2_rz);

        let translation_mag = self.fixed_value(0.1);
        let tx0 = self.tx(translation_mag);
        let rz3 = self.rz(a2);
        let tx3_mag = self.fixed_value(0.1);
        let tx3 = self.tx(tx3_mag);
        let rz4_mag = self.unknown_free_value();
        let rz4 = self.rz(rz4_mag);
        let tx4_mag = self.fixed_value(0.1);
        let tx4 = self.tx(tx4_mag);

        let pos0 = self.compose(tx0, &origin);
        let pos3_rz = self.compose(rz3, &pos0);
        let pos3 = self.compose(tx3, &pos3_rz);
        let pos4_rz = self.compose(rz4, &pos3);
        let pos4 = self.compose(tx4, &pos4_rz);

        self.attach(&pos2, &pos4).expect("attach pos2-pos4");
    }

    pub fn into_shared(self) -> Arc<RwLock<Model>> {
        Arc::new(RwLock::new(self))
    }

    /// Convenience helper to start the HTTP server using this model.
    pub async fn start_server(
        self,
        port: u16,
    ) -> Result<(), Box<dyn std::error::Error + Send + Sync>> {
        server::start_server(self.into_shared(), port).await
    }
}


use serde::Serialize;

#[derive(Clone, Debug, Serialize)]
#[serde(tag = "type")]
pub enum OutputSection {
    #[serde(rename = "text")]
    Text {
        content: String,
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        verbose: bool,
    },
    #[serde(rename = "3d")]
    Model {
        id: usize,
        nodes: Vec<ModelNode>,
        variables: Vec<ModelVariable>,
        controls: Vec<ModelVariable>,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        meshes: Vec<MeshAttachmentOutput>,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        geometries: Vec<InlineGeometryOutput>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        camera: Option<NodeTransform>,
    },
    #[serde(rename = "plot")]
    Plot {
        points: Vec<[f64; 2]>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        labels: Option<Vec<String>>,
    },
    #[serde(rename = "plot3d")]
    Plot3D {
        points: Vec<[f64; 3]>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        labels: Option<Vec<String>>,
    },
    #[serde(rename = "surface3d")]
    SurfacePlot3D {
        rows: Vec<Vec<[f64; 3]>>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        labels: Option<Vec<String>>,
    },
    #[serde(rename = "animation")]
    Animation { frames: Vec<AnimationFrame> },
    #[serde(rename = "warning")]
    Warning { content: String },
}

#[derive(Clone, Debug, Serialize)]
pub struct AnimationFrame {
    pub nodes: Vec<ModelNode>,
    pub meshes: Vec<MeshAttachmentOutput>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub camera: Option<NodeTransform>,
}

#[derive(Clone, Debug, Serialize)]
pub struct ModelNode {
    pub id: usize,
    pub name: Option<String>,
    pub node_type: String,
    pub previous: Option<usize>,
    pub transform: NodeTransform,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub spans: Vec<[usize; 2]>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub variables: Vec<NodeVariable>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub arc_points: Option<Vec<[f64; 3]>>,
}

#[derive(Clone, Debug, Serialize)]
pub struct NodeTransform {
    pub pos: [f64; 3],
    pub quat: [f64; 4], // [w, x, y, z] scalar-first
}

#[derive(Clone, Debug, Serialize)]
pub struct ModelVariable {
    pub id: usize,
    pub name: String,
    pub status: String,
    pub value: f64,
}

#[derive(Clone, Debug, Serialize)]
pub struct NodeVariable {
    pub var_id: usize,
    pub label: String,
    pub name: String,
    pub status: String,
    pub value: f64,
}

#[derive(Clone, Debug, Serialize)]
pub struct MeshAttachmentOutput {
    pub url: String,
    pub node_id: usize,
}

#[derive(Clone, Debug, Serialize)]
pub struct InlineGeometryOutput {
    pub vertices: Vec<[f32; 3]>,
    pub triangles: Vec<[u32; 3]>,
    pub node_id: usize,
}

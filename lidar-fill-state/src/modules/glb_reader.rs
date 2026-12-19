use core::{
    convert::{TryFrom, TryInto}, fmt::Display, option::Option, result::Result::{self, Err, Ok},
};

use alloc::{
    string::String,
    vec,
    vec::Vec,
};

use nojson::{JsonParseError, RawJson, RawJsonValue};

pub trait GlbReader {
    fn read(&mut self, buffer: &mut [u8]) -> Result<u32, ()>;
    fn seek(&mut self, position: u32) -> Result<(), ()>;
}

/// The Size of the GLB. After the header the chunks start.
const GLB_HEADER_SIZE: usize = 12;

/// The type of an chunk in the glb
#[repr(u32)]
pub enum GlbChunkType {
    /// The Chunk-Data has an unknown type
    Unknown = 0x0,
    /// The Chunk-Data is JSON
    Json = 0x4E4F534A,
    /// The Chunk-Data is Binary
    Binary = 0x004E4942
}

/// The errors that can happen while parsing the glb
#[derive(Debug)]
pub enum GlbParseError {
    /// The File is not a glb according to the magic number
    FileIsNotGlb,
    /// The file is to short to be a valid glb
    FileTooShort,
    /// The file has an unknown version (supported: [v2])
    UnknownVersion { found_version: u32 },
    /// The file has a chunk which type is unknown
    UnknownChunkType { chunk_type: u32 },
    /// The Json-Data in the file was not found
    JsonDataNotFound,
    /// Reading data from the file failed
    FileReadFailed,
    /// The JSON chunk is not valid UTF-8 or JSON
    InvalidJson { debug: u32 },
    /// The mesh that represents the main container was not found
    ContainerMeshNotFound,
    /// The camera that represents the lidar was not found
    LidarCameraNotFound
}

impl Display for GlbParseError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        return match self {
            GlbParseError::ContainerMeshNotFound => write!(f, "ContainerMeshNotFound"),
            GlbParseError::FileIsNotGlb => write!(f, "FileIsNotGlb"),
            GlbParseError::FileReadFailed => write!(f, "FileReadFailed"),
            GlbParseError::FileTooShort => write!(f, "FileTooShort"),
            GlbParseError::InvalidJson { debug} => write!(f, "InvalidJson ({})", debug),
            GlbParseError::JsonDataNotFound => write!(f, "JsonDataNotFound"),
            GlbParseError::LidarCameraNotFound => write!(f, "LidarCameraNotFound"),
            GlbParseError::UnknownVersion { found_version } => write!(f, "UnknownVersion (v{})", found_version),
            GlbParseError::UnknownChunkType { chunk_type } => write!(f, "UnknownChunkType ({})", chunk_type)
        }
    }
}

#[derive(Debug)]
pub enum ParseGlbBinPartError {
    LengthInvalid,
    ReadFailed,
    OutOfMemory,
}

/// Checks the magic_number if it is a glb
/// 
/// ### Parameters:
/// 
/// **file_buffer**: Buffer of the start of the file
pub fn is_glb_file(file_buffer: &[u8]) -> bool {
    file_buffer.starts_with(b"glTF")
}

pub fn parse_file_data<R: GlbReader>(
    file: &mut R,
    container_mesh_name: String,
    lidar_camera_name: String
) -> Result<GlbData, GlbParseError> {
    let header = match parse_glb_header(file) {
        Ok(header) => header,
        Err(error) => return Err(error)
    };

    let mut read_file_bytes: u32 = header.read_bytes;

    if header.data.version != 2 {
        return Err(GlbParseError::UnknownVersion { found_version: header.data.version });
    }

    let first_chunk = match parse_glb_chunk(file) {
        Ok(first_chunk) => first_chunk,
        Err(error) => return Err(error)
    };
    read_file_bytes += first_chunk.read_bytes;

    if first_chunk.data.chunk_type != GlbChunkType::Json as u32 {
        return Err(GlbParseError::JsonDataNotFound);
    }

    let json_length = first_chunk.data.length as usize;
    let mut json_bytes = vec![0; json_length];
    let bytes_read = file
        .read(&mut json_bytes)
        .map_err(|_| GlbParseError::FileReadFailed)?;
    read_file_bytes += bytes_read;

    if bytes_read != first_chunk.data.length {
        return Err(GlbParseError::FileTooShort);
    }

    let json_text = core::str::from_utf8(&json_bytes)
        .map_err(|_| GlbParseError::InvalidJson { debug: 10})?;
    let raw_json = RawJson::parse(json_text)
        .map_err(|_| GlbParseError::InvalidJson { debug: 11})?;
    let json = GlbJsonChunk::try_from(raw_json.value())
        .map_err(|_| GlbParseError::InvalidJson { debug: 12})?;

    // Names select instances in the active scene. Resource names may differ.
    let (main_node, main_world) = json.find_instance(&container_mesh_name, false)?;
    let (sensor, sensor_world) = json.find_instance(&lidar_camera_name, true)?;
    let container_json_mesh = main_node.mesh.and_then(|i| json.meshes.get(i as usize))
        .ok_or(GlbParseError::ContainerMeshNotFound)?;
    let perspective = sensor.camera.and_then(|i| json.cameras.get(i as usize))
        .and_then(|c| c.perspective.as_ref())
        .ok_or(GlbParseError::LidarCameraNotFound)?;
    let lidar_camera = GlbCamera {
        aspect_ratio: perspective.aspect_ratio,
        fov_radian: Some(perspective.yfov),
        rotation: sensor.rotation,
        translation: sensor.translation,
        scale: sensor.scale,
        matrix: sensor.matrix,
        world: sensor_world,
    };
    // Never silently compute only part of a multi-material container.
    if container_json_mesh.primitives.len() != 1
        || container_json_mesh.primitives[0].mode != 4
    {
        return Err(GlbParseError::InvalidJson { debug: 14 });
    }

    // Read BIN chunk header
    let bin_chunk = parse_glb_chunk(file)
        .map_err(|_| GlbParseError::FileReadFailed)?;
    read_file_bytes += bin_chunk.read_bytes;

    // The reader is now positioned at the beginning of BIN data.
    let glb_bin_chunk_data_start = read_file_bytes;

    if bin_chunk.data.chunk_type != GlbChunkType::Binary as u32
        || glb_bin_chunk_data_start.checked_add(bin_chunk.data.length)
            .filter(|&end| end <= header.data.file_length).is_none()
    {
        return Err(GlbParseError::FileTooShort);
    }

    let primitive = &container_json_mesh.primitives[0];
    let attributes = primitive.attributes.as_ref()
        .ok_or(GlbParseError::InvalidJson { debug: 2 })?;
    let resolve = |index, kind, component| {
        resolve_accessor(
            &json.accessors, &json.buffer_views, index, kind, component,
            glb_bin_chunk_data_start, bin_chunk.data.length,
        )
    };
    let container_mesh = GlbMesh {
        vertecies: resolve(attributes.position, AccessorType::VEC3, ComponentType::F32)?,
        normals: attributes.normal
            .map(|i| resolve(i, AccessorType::VEC3, ComponentType::F32))
            .transpose()?,
        indicies: primitive.indices
            .map(|i| resolve(i, AccessorType::SCALAR, ComponentType::U16))
            .transpose()?,
        rotation: main_node.rotation,
        translation: main_node.translation,
        scale: main_node.scale,
        matrix: main_node.matrix,
        world: main_world,
    };

    Ok(GlbData {
        header: header.data,
        container_mesh,
        lidar_camera,
    })
}

// Resolve only the accessors used by the selected primitive.
fn resolve_accessor(
    accessors: &[GlbJsonAccessor],
    views: &[GlbJsonBufferView],
    index: u32,
    kind: AccessorType,
    component: ComponentType,
    bin_start: u32,
    bin_length: u32,
) -> Result<GlbChunkData, GlbParseError> {
    let invalid = || GlbParseError::InvalidJson { debug: 13 };
    let accessor = accessors.get(index as usize).ok_or_else(invalid)?;
    let view = views.get(accessor.buffer_view as usize).ok_or_else(invalid)?;
    if accessor.r#type != kind || accessor.component_type != component
        || accessor.count == 0 || view.buffer != 0
        || view.byte_offset.checked_add(view.byte_length).ok_or_else(invalid)? > bin_length
    {
        return Err(invalid());
    }

    let width = match (kind, component) {
        (AccessorType::VEC3, ComponentType::F32) => 12,
        (AccessorType::SCALAR, ComponentType::U16) if view.byte_stride.is_none() => 2,
        _ => return Err(invalid()),
    };
    let stride = view.byte_stride.unwrap_or(width);
    if stride < width || stride > 252 || (width == 12 && stride % 4 != 0) {
        return Err(invalid());
    }

    // Only the final element's own bytes must fit after its starting offset.
    let end = (accessor.count - 1).checked_mul(stride)
        .and_then(|n| n.checked_add(accessor.byte_offset))
        .and_then(|n| n.checked_add(width))
        .ok_or_else(invalid)?;
    if end > view.byte_length {
        return Err(invalid());
    }
    let byte_offset = bin_start.checked_add(view.byte_offset)
        .and_then(|n| n.checked_add(accessor.byte_offset))
        .ok_or_else(invalid)?;
    Ok(GlbChunkData {
        byte_offset,
        byte_length: accessor.count.checked_mul(width).ok_or_else(invalid)?,
        byte_stride: stride,
        accessor_type: kind,
        component_type: component,
    })
}

fn read_elements<R: GlbReader, T>(
    reader: &mut R,
    data: &GlbChunkData,
    width: usize,
    decode: impl Fn(&[u8]) -> T,
) -> Result<Vec<T>, ParseGlbBinPartError> {
    use self::ParseGlbBinPartError::{LengthInvalid, OutOfMemory, ReadFailed};

    let length = data.byte_length as usize;
    let stride = data.byte_stride as usize;
    let mut buffer = [0u8; 504];
    if length == 0 || length % width != 0 || stride < width || stride > buffer.len() {
        return Err(LengthInvalid);
    }

    let count = length / width;
    reader.seek(data.byte_offset).map_err(|_| ReadFailed)?;
    let mut values = Vec::new();
    values.try_reserve_exact(count).map_err(|_| OutOfMemory)?;
    while values.len() < count {
        let remaining = count - values.len();
        let batch = remaining.min(buffer.len() / stride);
        let size = if batch == remaining {
            (batch - 1) * stride + width
        } else {
            batch * stride
        };
        let mut filled = 0;
        while filled < size {
            let n = reader.read(&mut buffer[filled..size]).map_err(|_| ReadFailed)? as usize;
            if n == 0 || n > size - filled {
                return Err(ReadFailed);
            }
            filled += n;
        }
        for element in buffer[..size].chunks(stride) {
            values.push(decode(&element[..width]));
        }
    }
    Ok(values)
}

pub fn get_vec3_f32_from_reader<R: GlbReader>(
    reader: &mut R,
    data: &GlbChunkData,
) -> Result<Vec<[f32; 3]>, ParseGlbBinPartError> {
    read_elements(reader, data, 12, |b| [
        f32::from_le_bytes([b[0], b[1], b[2], b[3]]),
        f32::from_le_bytes([b[4], b[5], b[6], b[7]]),
        f32::from_le_bytes([b[8], b[9], b[10], b[11]]),
    ])
}

pub fn get_scalar_u16_from_reader<R: GlbReader>(
    reader: &mut R,
    data: &GlbChunkData,
) -> Result<Vec<u16>, ParseGlbBinPartError> {
    read_elements(reader, data, 2, |b| u16::from_le_bytes([b[0], b[1]]))
}

/// Parses the header from the glb file
/// 
/// Must be at the start of the file where the header is.
/// 
/// ### Parameters
/// - **file**: The file to parse
fn parse_glb_header<R: GlbReader>(
    file: &mut R,
) -> Result<PraseResult<GlbHeader>, GlbParseError> {
    let mut header_bytes: [u8; GLB_HEADER_SIZE] = [0;GLB_HEADER_SIZE];
    
    let bytes_read = file.read(&mut header_bytes).unwrap(); //TODO: No Unwrap

    if bytes_read < GLB_HEADER_SIZE as u32 {
        return Err(GlbParseError::FileTooShort);
    }
    if is_glb_file(&header_bytes[0..4]) == false {
        return Err(GlbParseError::FileIsNotGlb);
    }

    let version = u32::from_le_bytes(header_bytes[4..8].try_into().unwrap());

    let total_length = u32::from_le_bytes(header_bytes[8..12].try_into().unwrap());
    
    return Ok(
        PraseResult {
            read_bytes: bytes_read,
            data: GlbHeader {
                version: version,
                file_length: total_length
            }
        }
    )
}

/// Parses the header of a chunk in the glb file
/// 
/// ### Parameters
/// - **file**: The file to parse
fn parse_glb_chunk<R: GlbReader>(file: &mut R) -> Result<PraseResult<GlbChunk>, GlbParseError> {
    let mut chunk_header_bytes: [u8; 8] = [0;8];

    let bytes_read = file.read(&mut chunk_header_bytes).unwrap(); //TODO: No Unwrap

    if bytes_read < 8 {
        return Err(GlbParseError::FileTooShort);
    }

    let chunk_length = u32::from_le_bytes(chunk_header_bytes[0..4].try_into().unwrap());
    let chunk_type = u32::from_le_bytes(chunk_header_bytes[4..8].try_into().unwrap());

    return Ok(
        PraseResult {
            read_bytes: bytes_read,
            data: GlbChunk {
                length: chunk_length,
                chunk_type
            }
        }
    );
}

/// The result of a parse
pub struct PraseResult<TData> {
    /// The amount of bytes that were consumed
    pub read_bytes: u32,
    /// The data that was parsed
    pub data: TData
}

/// The Header of an GLB file
pub struct GlbHeader {
    /// The Version of the file
    pub version: u32,

    /// The total lengths of the file including header
    pub file_length: u32
}

/// A chunk of data inside the glb
pub struct GlbChunk {
    /// The length of the data in the chunk
    length: u32,
    /// The type of the chunk
    chunk_type: u32
}

struct GlbScene {
    nodes: Vec<u32>,
}

impl<'text, 'raw> TryFrom<RawJsonValue<'text, 'raw>> for GlbScene {
    type Error = JsonParseError;

    fn try_from(value: RawJsonValue<'text, 'raw>) -> Result<Self, Self::Error> {
        Ok(Self { nodes: array_member(value, "nodes")? })
    }
}

/// Column-major glTF affine transform, including all ancestors.
#[derive(Clone, Copy)]
pub struct World([f32; 16]);

impl World {
    fn local(node: &GlbJsonNode) -> Result<Self, GlbParseError> {
        if let Some(matrix) = node.matrix {
            return Ok(Self(matrix));
        }
        let [tx, ty, tz] = node.translation.unwrap_or([0.0; 3]);
        let [sx, sy, sz] = node.scale.unwrap_or([1.0; 3]);
        let [x, y, z, w] = node.rotation.unwrap_or([0.0, 0.0, 0.0, 1.0]);
        let norm = x*x + y*y + z*z + w*w;
        if !norm.is_finite() || norm <= 0.0 {
            return Err(GlbParseError::InvalidJson { debug: 15 });
        }
        let k = 2.0 / norm;
        Ok(Self([
            sx*(1.0-k*(y*y+z*z)), sx*k*(x*y+z*w), sx*k*(x*z-y*w), 0.0,
            sy*k*(x*y-z*w), sy*(1.0-k*(x*x+z*z)), sy*k*(y*z+x*w), 0.0,
            sz*k*(x*z+y*w), sz*k*(y*z-x*w), sz*(1.0-k*(x*x+y*y)), 0.0,
            tx, ty, tz, 1.0,
        ]))
    }

    fn compose(self, child: Self) -> Self {
        let mut out = [0.0; 16];
        for col in 0..4 {
            for row in 0..4 {
                for k in 0..4 {
                    out[4*col+row] += self.0[4*k+row] * child.0[4*col+k];
                }
            }
        }
        Self(out)
    }

    pub fn point(self, [x, y, z]: [f32; 3]) -> [f32; 3] {
        let m = self.0;
        core::array::from_fn(|i| m[i]*x + m[4+i]*y + m[8+i]*z + m[12+i])
    }

    pub fn determinant(self) -> f32 {
        let m = self.0;
        m[0]*(m[5]*m[10]-m[6]*m[9]) - m[4]*(m[1]*m[10]-m[2]*m[9])
            + m[8]*(m[1]*m[6]-m[2]*m[5])
    }
}

impl GlbJsonChunk {
    fn find_instance(&self, name: &str, camera: bool)
        -> Result<(&GlbJsonNode, World), GlbParseError>
    {
        let invalid = || GlbParseError::InvalidJson { debug: 16 };
        let scene = if self.scenes.is_empty() && self.scene.is_none() {
            None
        } else {
            Some(self.scenes.get(self.scene.unwrap_or(0) as usize).ok_or_else(invalid)?)
        };
        let mut found = None;
        for (i, node) in self.nodes.iter().enumerate() {
            if node.name.as_deref() != Some(name)
                || (camera && node.camera.is_none()) || (!camera && node.mesh.is_none())
            {
                continue;
            }
            // Walk upwards without recursion or a full matrix table on the ESP.
            let mut index = i as u32;
            let mut world = World::local(node)?;
            let mut hops = 0;
            loop {
                if scene.is_some_and(|s| s.nodes.contains(&index)) {
                    break;
                }
                let mut parents = self.nodes.iter().enumerate()
                    .filter(|(_, n)| n.children.contains(&index));
                let Some((parent, p)) = parents.next() else { break };
                hops += 1;
                if hops >= self.nodes.len() || parents.next().is_some() {
                    return Err(invalid());
                }
                world = World::local(p)?.compose(world);
                index = parent as u32;
            }
            if scene.is_some_and(|s| !s.nodes.contains(&index)) {
                continue;
            }
            if found.is_some() || !world.0.iter().all(|v| v.is_finite())
                || !world.determinant().is_finite() || world.determinant() == 0.0
            {
                return Err(invalid());
            }
            found = Some((node, world));
        }
        found.ok_or(if camera {
            GlbParseError::LidarCameraNotFound
        } else {
            GlbParseError::ContainerMeshNotFound
        })
    }
}

pub struct GlbJsonChunk {
    scene: Option<u32>,
    scenes: Vec<GlbScene>,
    pub generated_by: Option<String>,
    pub meshes: Vec<GlbJsonMesh>,
    pub cameras: Vec<GlbJsonCamera>,
    pub accessors: Vec<GlbJsonAccessor>,
    pub buffer_views: Vec<GlbJsonBufferView>,
    pub nodes: Vec<GlbJsonNode>,
}

pub struct GlbJsonNode {
    children: Vec<u32>,
    pub mesh: Option<u32>,
    pub camera: Option<u32>,
    pub name: Option<String>,
    pub rotation: Option<[f32; 4]>,
    pub translation: Option<[f32; 3]>,
    pub scale: Option<[f32; 3]>,
    pub matrix: Option<[f32; 16]>,
}

pub struct GlbJsonCamera {
    pub name: Option<String>,
    pub perspective: Option<GlbJsonCameraPerspective>,
}

pub struct GlbJsonCameraPerspective {
    pub aspect_ratio: Option<f32>,
    pub yfov: f32,
}

pub struct GlbJsonMesh {
    pub name: Option<String>,
    pub primitives: Vec<GlbJsonPrimitive>,
}

pub struct GlbJsonPrimitive {
    mode: u32,
    pub indices: Option<u32>,
    pub attributes: Option<GlbJsonAttribute>
}

pub struct GlbJsonAttribute {
    pub position: u32,
    pub normal: Option<u32>
}

#[derive(Copy, Clone, Debug, PartialEq)]
pub enum ComponentType {
    I8 = 5120,
    U8 = 5121,
    I16 = 5122,
    U16 = 5123,
    U32 = 5125,
    F32 = 5126
}
impl TryFrom<u32> for ComponentType {
    type Error = ();

    fn try_from(value: u32) -> Result<Self, Self::Error> {
        return match value {
            5120 => Ok(Self::I8),
            5121 => Ok(Self::U8),
            5122 => Ok(Self::I16),
            5123 => Ok(Self::U16),
            5125 => Ok(Self::U32),
            5126 => Ok(Self::F32),
            _ => Err(())
        }
    }
}

#[derive(Copy, Clone, Debug, PartialEq)]
pub enum AccessorType {
    /// Number of Components = 1
    SCALAR,

    /// Number of Components = 2
    VEC2,

    /// Number of Components = 3
    VEC3,

    /// Number of Components = 4
    VEC4,

    /// Number of Components = 4
    MAT2,

    /// Number of Components = 9
    MAT3,

    /// Number of Components = 16
    MAT4
}
impl TryFrom<&str> for AccessorType {
    type Error = ();

    fn try_from(value: &str) -> Result<Self, Self::Error> {
        return match value {
            "SCALAR" => Ok(Self::SCALAR),
            "VEC2" => Ok(Self::VEC2),
            "VEC3" => Ok(Self::VEC3),
            "VEC4" => Ok(Self::VEC4),
            "MAT2" => Ok(Self::MAT2),
            "MAT3" => Ok(Self::MAT3),
            "MAT4" => Ok(Self::MAT4),
            _ => Err(())
        }
    }
}

pub struct GlbJsonAccessor {
    pub buffer_view: u32,
    pub byte_offset: u32,
    pub component_type: ComponentType,
    pub count: u32,
    pub r#type: AccessorType
}

pub struct GlbJsonBufferView {
    pub buffer: u32,
    pub byte_stride: Option<u32>,
    pub byte_offset: u32,
    pub byte_length: u32,
}

fn optional_member<'text, 'raw, T>(
    value: RawJsonValue<'text, 'raw>,
    name: &str,
) -> Result<Option<T>, JsonParseError>
where
    T: TryFrom<RawJsonValue<'text, 'raw>, Error = JsonParseError>,
{
    value
        .to_member(name)?
        .optional()
        .map(T::try_from)
        .transpose()
}

fn array_member<'text, 'raw, T>(
    value: RawJsonValue<'text, 'raw>,
    name: &str,
) -> Result<Vec<T>, JsonParseError>
where
    T: TryFrom<RawJsonValue<'text, 'raw>, Error = JsonParseError>,
{
    optional_member(value, name).map(|items| items.unwrap_or_default())
}

impl<'text, 'raw> TryFrom<RawJsonValue<'text, 'raw>> for GlbJsonChunk {
    type Error = JsonParseError;

    fn try_from(value: RawJsonValue<'text, 'raw>) -> Result<Self, Self::Error> {
        let asset = value.to_member("asset")?.required()?;

        Ok(Self {
            scene: optional_member(value, "scene")?,
            scenes: array_member(value, "scenes")?,
            generated_by: optional_member(asset, "generator")?,
            meshes: array_member(value, "meshes")?,
            cameras: array_member(value, "cameras")?,
            accessors: array_member(value, "accessors")?,
            buffer_views: array_member(value, "bufferViews")?,
            nodes: array_member(value, "nodes")?,
        })
    }
}

impl<'text, 'raw> TryFrom<RawJsonValue<'text, 'raw>> for GlbJsonNode {
    type Error = JsonParseError;

    fn try_from(value: RawJsonValue<'text, 'raw>) -> Result<Self, Self::Error> {
        Ok(Self {
            children: array_member(value, "children")?,
            mesh: optional_member(value, "mesh")?,
            camera: optional_member(value, "camera")?,
            name: optional_member(value, "name")?,
            rotation: optional_member(value, "rotation")?,
            translation: optional_member(value, "translation")?,
            scale: optional_member(value, "scale")?,
            matrix: optional_member(value, "matrix")?
        })
    }
}

impl<'text, 'raw> TryFrom<RawJsonValue<'text, 'raw>> for GlbJsonCamera {
    type Error = JsonParseError;

    fn try_from(value: RawJsonValue<'text, 'raw>) -> Result<Self, Self::Error> {
        Ok(Self {
            name: optional_member(value, "name")?,
            perspective: optional_member(value, "perspective")?,
        })
    }
}

impl<'text, 'raw> TryFrom<RawJsonValue<'text, 'raw>> for GlbJsonCameraPerspective {
    type Error = JsonParseError;

    fn try_from(value: RawJsonValue<'text, 'raw>) -> Result<Self, Self::Error> {
        Ok(Self {
            aspect_ratio: optional_member(value, "aspectRatio")?,
            yfov: value.to_member("yfov")?.required()?.try_into()?,
        })
    }
}

impl<'text, 'raw> TryFrom<RawJsonValue<'text, 'raw>> for GlbJsonMesh {
    type Error = JsonParseError;

    fn try_from(value: RawJsonValue<'text, 'raw>) -> Result<Self, Self::Error> {
        Ok(Self {
            name: optional_member(value, "name")?,
            primitives: value.to_member("primitives")?.required()?.try_into()?,
        })
    }
}

impl<'text, 'raw> TryFrom<RawJsonValue<'text, 'raw>> for GlbJsonPrimitive {
    type Error = JsonParseError;

    fn try_from(value: RawJsonValue<'text, 'raw>) -> Result<Self, Self::Error> {
        Ok(Self {
            mode: optional_member(value, "mode")?.unwrap_or(4),
            indices: optional_member(value, "indices")?,
            attributes: optional_member(value,"attributes")?
        })
    }
}

impl<'text, 'raw> TryFrom<RawJsonValue<'text, 'raw>> for GlbJsonAttribute {
    type Error = JsonParseError;

    fn try_from(value: RawJsonValue<'text, 'raw>) -> Result<Self, Self::Error> {
        Ok(Self {
            normal: optional_member(value, "NORMAL")?,
            position: value.to_member( "POSITION")?.required()?.try_into()?,
        })
    }
}

impl<'text, 'raw> TryFrom<RawJsonValue<'text, 'raw>> for GlbJsonAccessor {
    type Error = JsonParseError;

    fn try_from(value: RawJsonValue<'text, 'raw>) -> Result<Self, Self::Error> {
        let type_string: &str = value.to_member("type")?.required()?.try_into().unwrap();
        let component_type_string: u32 = value.to_member("componentType")?.required()?.try_into().unwrap();
        
        Ok(Self {
            byte_offset: optional_member(value, "byteOffset")?.unwrap_or(0),
            buffer_view: value.to_member("bufferView")?.required()?.try_into()?,
            count: value.to_member("count")?.required()?.try_into()?,
            r#type: type_string.try_into().unwrap(),
            component_type: component_type_string.try_into().unwrap()
        })
    }
}

impl<'text, 'raw> TryFrom<RawJsonValue<'text, 'raw>> for GlbJsonBufferView {
    type Error = JsonParseError;

    fn try_from(value: RawJsonValue<'text, 'raw>) -> Result<Self, Self::Error> {
        Ok(Self {
            byte_offset: optional_member(value, "byteOffset")?.unwrap_or(0),
            buffer: value.to_member("buffer")?.required()?.try_into()?,
            byte_stride: optional_member(value, "byteStride")?,
            byte_length: value.to_member("byteLength")?.required()?.try_into()?,
        })
    }
}

/// The Data of the Glb file
pub struct GlbData {
    /// The Header of the GLB file
    pub header: GlbHeader,
    /// The mesh that is the container for the fill measurment
    pub container_mesh: GlbMesh,
    pub lidar_camera: GlbCamera
}

pub struct GlbChunkData {
    // The offset relative to the start of the glb file where this chunk starts
    pub byte_offset: u32,
    /// Packed data length, excluding interleaved attributes.
    pub byte_length: u32,
    /// Distance between consecutive elements in the file.
    pub byte_stride: u32,
    /// The structure of the values in the chunk
    pub accessor_type: AccessorType,
    /// The type of the values in the structure in the chunk
    pub component_type: ComponentType
}

pub struct GlbMesh {
    pub world: World,
    /// The Data of the Vertecies of the Mesh
    pub vertecies: GlbChunkData,
    /// The Data of the Indecies of the Mesh
    pub indicies: Option<GlbChunkData>,
    /// The Data of the Normals of the Mesh
    pub normals: Option<GlbChunkData>,
    pub rotation: Option<[f32; 4]>,
    pub translation: Option<[f32; 3]>,
    pub scale: Option<[f32; 3]>,
    pub matrix: Option<[f32; 16]>,
}

pub struct GlbCamera {
    pub world: World,
    /// The aspec ratio of the camera (width / height)
    pub aspect_ratio: Option<f32>,
    /// The fov of the camara in radians
    pub fov_radian: Option<f32>,
    pub rotation: Option<[f32; 4]>,
    pub translation: Option<[f32; 3]>,
    pub scale: Option<[f32; 3]>,
    pub matrix: Option<[f32; 16]>,
}

#[cfg(test)]
mod reader_tests {
    use super::*;

    #[test]
    fn nested_camera_uses_active_scene_and_parent_matrix() {
        let text = r#"{
            "asset":{"version":"2.0"}, "scene":1,
            "scenes":[{"nodes":[0]},{"nodes":[1]}],
            "nodes":[
                {"name":"Sensor","camera":1},
                {"children":[2],"matrix":[1,0,0,0,0,1,0,0,0,0,1,0,3,4,5,1]},
                {"name":"Sensor","camera":0,"translation":[0,2,0],
                 "rotation":[-0.70710678,0,0,0.70710678]},
                {"name":"Tank","mesh":0}
            ]
        }"#;
        let raw = RawJson::parse(text).unwrap();
        let scene = GlbJsonChunk::try_from(raw.value()).unwrap();
        let (node, world) = scene.find_instance("Sensor", true).unwrap();
        assert_eq!(node.camera, Some(0));
        assert_eq!(world.point([0.0; 3]), [3.0, 6.0, 5.0]);
        let forward = world.point([0.0, 0.0, -1.0]);
        for (x, expected) in forward.into_iter().zip([3.0, 5.0, 5.0]) {
            assert!((x - expected).abs() < 1e-5);
        }
        assert!(scene.find_instance("Tank", false).is_err());
    }

    struct ShortReader<'a>(&'a [u8], usize);

    impl GlbReader for ShortReader<'_> {
        fn seek(&mut self, position: u32) -> Result<(), ()> {
            self.1 = position as usize;
            Ok(())
        }

        fn read(&mut self, buffer: &mut [u8]) -> Result<u32, ()> {
            let bytes = self.0.get(self.1..).ok_or(())?;
            let n = bytes.len().min(buffer.len()).min(3);
            buffer[..n].copy_from_slice(&bytes[..n]);
            self.1 += n;
            Ok(n as u32)
        }
    }

    #[test]
    fn interleaved_positions_use_referenced_view_and_both_offsets() {
        let accessors = [GlbJsonAccessor {
            buffer_view: 1, byte_offset: 4, component_type: ComponentType::F32,
            count: 33, r#type: AccessorType::VEC3,
        }];
        let views = [
            GlbJsonBufferView { buffer: 0, byte_offset: 0, byte_length: 247538, byte_stride: None },
            GlbJsonBufferView { buffer: 0, byte_offset: 8, byte_length: 528, byte_stride: Some(16) },
        ];
        let data = resolve_accessor(&accessors, &views, 0, AccessorType::VEC3,
            ComponentType::F32, 12, 536).unwrap();
        let mut bytes = vec![0u8; 20];
        for i in 0..33 {
            for x in [-1.0, i as f32, 2.0, 3.0] {
                bytes.extend_from_slice(&x.to_le_bytes());
            }
        }
        let result = get_vec3_f32_from_reader(&mut ShortReader(&bytes, 0), &data).unwrap();
        assert_eq!(result.len(), 33);
        assert_eq!(result[32], [32.0, 2.0, 3.0]);
    }

    #[test]
    fn indices_handle_short_reads_and_truncation() {
        let data = GlbChunkData {
            byte_offset: 0, byte_length: 4, byte_stride: 2,
            accessor_type: AccessorType::SCALAR, component_type: ComponentType::U16,
        };
        let mut reader = ShortReader(&[1, 0, 2, 1], 0);
        assert_eq!(get_scalar_u16_from_reader(&mut reader, &data).unwrap(), vec![1, 258]);
        let mut truncated = ShortReader(&[1, 0, 2], 0);
        assert!(matches!(get_scalar_u16_from_reader(&mut truncated, &data),
            Err(ParseGlbBinPartError::ReadFailed)));
    }
}

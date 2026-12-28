use alloc::string::ToString;
use log::{error, warn, info, debug, trace};
use embedded_io_async::{
    Read, 
    Write
};
use edge_http::{
    io::{
        server::{
            Connection
        }
    }
};
use littlefs_rust::{
    Error, Filesystem, OpenFlags, Storage
};
use mesh_cut::{
    CutError,
    CutMesh,
    Mesh,
    Triangle,
    Vec3,
    Workspace,
    cut_with_workspace,
    mesh::MeshStorage
};
use crate::modules::{
    file_manager::GLB_FILE_PATH, glb_reader::{
        GlbParseError,
        GlbReader, 
        get_scalar_u16_from_reader, 
        get_vec3_f32_from_reader, 
        parse_file_data
    }, 
    http_handler::{
        LidarJsonResponseBuffer, 
        setup_424_code_failed_dependency, 
        setup_500_general
    }, 
    http_settings_handlers::{
        Settings, SettingsError, 
        load_settings_from_flash
    }, 
    little_fs_storage::LittleFsStorage, mesh::{
        LidarMesh, 
        create_lidar_mesh
    }, 
    vl53l8cx_lidar_service::LidarReadingWatch
};
use core::fmt::Write as CoreFmtWrite;
use embassy_sync::{
    blocking_mutex::raw::NoopRawMutex,
    mutex::Mutex
};

// region: handle_get_api_data_full
/// Returns the latest LIDAR data as JSON
/// 
/// ## Returns codes
/// - 200: The reading was successfully received
pub async fn handle_get_api_data_full<T, const N: usize>(
    reading_watch: &'static LidarReadingWatch,
    json_response_buffer: &'static LidarJsonResponseBuffer,
    conn: &mut Connection<'_, T, N>,
) -> Result<(), edge_http::io::Error<T::Error>>
where
    T: Read + Write,
{
    info!("handle_get_api_data_full > Was called...");

    debug!("handle_get_api_data_full > Getting the latest lidar reading...");
    let mut receiver = reading_watch.receiver().unwrap();
    let lidar_reading = receiver.get().await;
    trace!("handle_get_api_data_full > Lidar reading was received.");

    debug!("handle_get_api_data_full > Parsing the lidar reading to json...");
    let json = nojson::json(|f| {
        f.object(|f| {
            f.member("silicon_temp_degc", lidar_reading.silicon_temp_degc)?;
            f.member(
                "last_read_timestamp",
                lidar_reading.last_read_timestamp.to_string(),
            )?;
            f.member("zones", nojson::json(|f| {
                f.array(|f| {
                    for zone in &lidar_reading.zones {
                        f.element(nojson::json(|f| {
                            f.object(|f| {
                                f.member("ambient_per_spad", zone.ambient_per_spad)?;
                                f.member("nb_target_detected", zone.nb_target_detected)?;
                                f.member("nb_spads_enabled", zone.nb_spads_enabled)?;
                                f.member("signal_per_spad", zone.signal_per_spad)?;
                                f.member("range_sigma_mm", zone.range_sigma_mm)?;
                                f.member("distance_mm", zone.distance_mm)?;
                                f.member("reflectance", zone.reflectance)?;
                                f.member("target_status", zone.target_status)
                            })
                        }))?;
                    }
                    Ok(())
                })
            }))
        })
    });
    trace!("handle_get_api_data_full > Parsing to json done.");

    debug!("handle_get_api_data_full > Initialising the response...");
    match conn.initiate_response(
        200,
        Some("OK"),
        &[
            ("Content-Type", "application/json"),
            ("Access-Control-Allow-Origin", "*")
        ],
    ).await {
        Ok(()) => {},
        Err(error) => {
            error!("handle_get_api_data_full > Error while initializing the response: {}", error);
            return Err(error);
        }
    };
    trace!("handle_get_api_data_full > Response was initialized.");

    debug!("handle_get_api_data_full > Writing the json to the response...");
    let mut response = json_response_buffer.lock().await;
    response.clear();
    write!(response, "{}", json).unwrap();
    match conn.write_all(response.as_bytes()).await {
        Ok(()) => {},
        Err(error) => {
            error!("handle_post_settings > Error while writing the response body: {}", error);
            return Err(error);
        }
    };
    trace!("handle_get_api_data_full > Text was written. Request completed.");

    return Ok(())
}
// endregion

// region: handle_get_api_data
/// Get the latest compact LIDAR reading
/// 
/// ## Returns codes
/// - 200: The reading was successfully received
pub async fn handle_get_api_data<T, const N: usize>(
    reading_watch: &'static LidarReadingWatch,
    json_response_buffer: &'static LidarJsonResponseBuffer,
    conn: &mut Connection<'_, T, N>,
) -> Result<(), edge_http::io::Error<T::Error>>
where
    T: Read + Write,
{
    info!("handle_get_api_data > Was called...");

    debug!("handle_get_api_data > Getting the latest lidar reading...");
    let mut receiver = match reading_watch.receiver() {
        Some(receiver) => receiver,
        None => {
            error!("LIDAR reading receiver is not available");
            // Return an appropriate error for your handler here.
            return Err(edge_http::io::Error::InvalidBody);
        }
    };
    let lidar_reading = receiver.get().await;
    trace!("handle_get_api_data > Lidar reading was received.");

    let mut distances: [i16; 64] = [0; 64];

    for i in 0..64 {
        distances[i] = lidar_reading.zones[i].distance_mm;
    }

    debug!("handle_get_api_data > Parsing the lidar reading to json...");
    let json = nojson::json(|f| {
        f.object(|f| {
            f.member("silicon_temp_degc", lidar_reading.silicon_temp_degc)?;
            f.member(
                "last_read_timestamp",
                lidar_reading.last_read_timestamp.to_string(),
            )?;
            f.member("distance_mm", distances)
        })
    });
    trace!("handle_get_api_data > Parsing to json done.");

    debug!("handle_get_api_data > Initialising the response...");
    match conn.initiate_response(
        200,
        Some("OK"),
        &[
            ("Content-Type", "application/json"),
            ("Access-Control-Allow-Origin", "*")
        ],
    ).await {
        Ok(()) => {},
        Err(error) => {
            error!("handle_get_api_data > Error while initializing the response: {}", error);
            return Err(error);
        }
    };
    trace!("handle_get_api_data > Response was initialized.");

    debug!("handle_get_api_data > Writing the json to the response...");
    let mut response = json_response_buffer.lock().await;
    response.clear();
    write!(response, "{}", json).unwrap();
    match conn.write_all(response.as_bytes()).await {
        Ok(()) => {},
        Err(error) => {
            error!("handle_get_api_data > Error while writing the response body: {}", error);
            return Err(error);
        }
    };
    trace!("handle_get_api_data > Text was written. Request completed.");

    return Ok(());
}
// endregion

// region: handle_get_fillstate
/// Returns the latest LIDAR data as JSON
/// 
/// ## Returns codes
/// - 200: The reading was successfully received
pub async fn handle_get_fillstate<T, const N: usize>(
    reading_watch: &'static LidarReadingWatch,
    filesystem: &'static Mutex<
        NoopRawMutex,
        Filesystem<LittleFsStorage<'static>>,
    >,
    json_response_buffer: &'static LidarJsonResponseBuffer,
    conn: &mut Connection<'_, T, N>,
) -> Result<(), edge_http::io::Error<T::Error>>
where
    T: Read + Write,
{
    info!("handle_get_fillstate > Was called...");

    let settings = match load_settings_from_flash(filesystem).await {
        Ok(value) => value,
        Err(error) => match error {
            SettingsError::IoError { error } => {
                match error {
                    Error::NoEntry => return setup_424_code_failed_dependency(
                        conn, 
                        "{\"settings-file.exists\":\"The settings-file wasn't found. Is it not setup yet?\"}"
                    ).await,
                    _ => {                            
                        error!("handle_get_fillstate > Error while loading the settings: IoError {}", error);
                        return setup_500_general(conn).await;
                    }
                }
            },
            SettingsError::InvalidJsonError => {
                error!("handle_get_fillstate > Error while loading the settings: InvalidJsonError");
                return setup_500_general(conn).await;
            },
            SettingsError::JsonParseError { error } => {
                error!("handle_get_fillstate > Error while loading the settings: JsonParseError {}", error);
                return setup_500_general(conn).await;
            }
        }
    };

    let mesh_data = match get_container_mesh_data(filesystem, reading_watch, &settings).await {
        Ok(value) => value,
        Err(error) => match error {
            CalculateMeshDataError::IoError { error } => {
                match error {
                    Error::NoEntry => return setup_424_code_failed_dependency(
                        conn, 
                        "{\"settings-file.exists\":\"The settings-file wasn't found. Is it not setup yet?\"}"
                    ).await,
                    _ => {                            
                        error!("handle_get_fillstate > Error while loading the mesh data from the 3dmodel: IoError {}", error);
                        return setup_500_general(conn).await;
                    }
                }
            },
            CalculateMeshDataError::ReaderMutexFull => {
                error!("handle_get_fillstate > Error while loading the mesh data from the 3dmodel: ReaderMutexFull");
                return setup_500_general(conn).await;
            },
            CalculateMeshDataError::GlbParseError { error } => {
                error!("handle_get_fillstate > Error while loading the mesh data from the 3dmodel: GlbParseError {}", error);
                return setup_500_general(conn).await;
            },
            CalculateMeshDataError::ContainerMissingIndecies => {
                error!("handle_get_fillstate > Error while loading the mesh data from the 3dmodel: ContainerMissingIndecies");
                return setup_500_general(conn).await;
            },
            CalculateMeshDataError::MeshCutError => {
                error!("handle_get_fillstate > Error while loading the mesh data from the 3dmodel: MeshCutError");
                return setup_500_general(conn).await;
            }
        }
    };

    let json = nojson::json(|f| {
        f.object(|f| {
            // Preserve the original volume key for existing clients.
            f.member("volume_m3", mesh_data.volume_m3)?;
            f.member("container_volume_m3", mesh_data.container_volume_m3 * settings.max_percentage_of_container_to_consider_full)?;
            f.member("weight_kg", mesh_data.volume_m3 * settings.weight_of_cubic_meter_of_material_in_kg)?;
            f.member("distance_to_ceiling_m", mesh_data.distance_to_ceiling_m)?;
            f.member("distance_to_floor_m", mesh_data.distance_to_floor_m)
        })
    });

    debug!("handle_get_fillstate > Initialising the response...");
    match conn.initiate_response(
        200,
        Some("OK"),
        &[
            ("Content-Type", "application/json"),
            ("Access-Control-Allow-Origin", "*")
        ],
    ).await {
        Ok(()) => {},
        Err(error) => {
            error!("handle_get_fillstate > Error while initializing the response: {}", error);
            return Err(error);
        }
    };
    trace!("handle_get_fillstate > Response was initialized.");

    debug!("handle_get_fillstate > Writing the json to the response...");
    let mut response = json_response_buffer.lock().await;
    response.clear();
    write!(response, "{}", json).unwrap();
    match conn.write_all(response.as_bytes()).await {
        Ok(()) => {},
        Err(error) => {
            error!("handle_get_fillstate > Error while writing the response body: {}", error);
            return Err(error);
        }
    };
    trace!("handle_get_fillstate > Text was written. Request completed.");

    return Ok(());
}
// endregion

// region: get_container_mesh_data
/// Calculates the fill measurments with the lidar-reading
/// and the 3d model from the storage
pub async fn get_container_mesh_data(
    filesystem: &'static Mutex<
        NoopRawMutex,
        Filesystem<LittleFsStorage<'static>>,
    >,
    reading_watch: &'static LidarReadingWatch,
    settings: &Settings,
) -> Result<FillMeasurement, CalculateMeshDataError> {
    debug!("get_container_mesh_data > Waiting for a lock on the file system...");
    let fs = filesystem.lock().await;
    trace!("get_container_mesh_data > Filesystem lock was acquired.");

    debug!("Opening GLB file: {}", GLB_FILE_PATH);

    debug!("get_container_mesh_data > Opening the 3d model file...");
    let file = match fs.open(GLB_FILE_PATH, OpenFlags::READ) {
        Ok(file) => file,
        Err(error) => {
            return Err(CalculateMeshDataError::IoError { error });
        }
    };
    trace!("get_container_mesh_data > File openend.");

    let mut file: StdFileReader<'_, LittleFsStorage<'static>> =
        StdFileReader { file };

    debug!("get_container_mesh_data > Parsing the 3d model...");
    let glb_data = match parse_file_data(
        &mut file,
        settings.main_mesh_name.clone(),
        settings.lidar_camera_name.clone(),
    ) {
        Ok(value) => value,
        Err(error) => {
            return Err(CalculateMeshDataError::GlbParseError { error });
        }
    };
    trace!("get_container_mesh_data > 3d model parsed.");

    // Get latest LiDAR reading.
    debug!("get_container_mesh_data > Getting latest LiDAR reading...");
    let distances = {
        let mut receiver = match reading_watch.receiver() {
            Some(value) => value,
            None => {
                return Err(CalculateMeshDataError::ReaderMutexFull);
            }
        };

        let lidar_reading = receiver.get().await;

        let mut distances = [0i16; 64];

        for i in 0..64 {
            distances[i] = lidar_reading.zones[i].distance_mm;
        }

        distances
    };
    trace!("get_container_mesh_data > Lidar reading received.");

    let camera = &glb_data.lidar_camera;
    let vertical_fov_radians = camera.fov_radian.ok_or(CalculateMeshDataError::MeshCutError)?;
    // Use the square 8 x 8 viewport when aspectRatio is absent.
    let aspect = camera.aspect_ratio.unwrap_or(1.0);
    if !(vertical_fov_radians > 0.0 && vertical_fov_radians < core::f32::consts::PI
        && aspect.is_finite() && aspect > 0.0)
    {
        error!("Invalid LiDAR camera projection");
        return Err(CalculateMeshDataError::MeshCutError);
    }
    let horizontal_fov_radians = 2.0 * libm::atanf(
        aspect * libm::tanf(0.5 * vertical_fov_radians)
    );
    debug!("LiDAR FOV radians (x,y): {}, {}", horizontal_fov_radians, vertical_fov_radians);
    debug!("LiDAR origin / 1m forward: {:?} / {:?}",
        camera.world.point([0.0; 3]), camera.world.point([0.0, 0.0, -1.0]));

    debug!("get_container_mesh_data > Creating the lidar mesh from the distance measurments...");
    if let Some(zone) = distances.iter().position(|&d| d <= 0) {
        warn!("LiDAR zone {} has a nonpositive range of {} mm", zone, distances[zone]);
    }
    let lidar_mesh = create_lidar_mesh(
        &distances,
        vertical_fov_radians,
        horizontal_fov_radians,
        20.0, // Radial extension in metres, preserving measured depth.
    );
    trace!("get_container_mesh_data > Lidar mesh created.");

    // Read container vertices.
    debug!("get_container_mesh_data > Reading the vertecies from the main container in the glb...");
    let positions = &glb_data.container_mesh.vertecies;
    debug!("GLB positions: offset={}, packed bytes={}, stride={}",
        positions.byte_offset, positions.byte_length, positions.byte_stride);
    let vertecies = get_vec3_f32_from_reader(&mut file, positions)
        .map_err(|err| {
            error!("GLB position read failed: {:?}", err);
            CalculateMeshDataError::MeshCutError
        })?;
    trace!("get_container_mesh_data > Vertecies from the main container received.");

    // Read container indices.
    debug!("get_container_mesh_data > Reading the indicie positions from the main container in the glb...");
    let indicies_data = match glb_data.container_mesh.indicies {
        Some(value) => value,
        None => {
            return Err(
                CalculateMeshDataError::ContainerMissingIndecies
            );
        }
    };
    trace!("get_container_mesh_data > Indicie positions from the main container received.");

    debug!("get_container_mesh_data > Reading the indicies with the Indicie positions from glb...");
    let indicies = get_scalar_u16_from_reader(&mut file, &indicies_data)
        .map_err(|err| {
            error!("GLB index read failed: {:?}", err);
            CalculateMeshDataError::MeshCutError
        })?;

    debug!("GLB read complete: {} vertices, {} indices", vertecies.len(), indicies.len());

    // --------------------------------------------------
    // Cut container using LiDAR mesh
    // --------------------------------------------------

    // Convert container GLB mesh.
    let mut solid: Mesh = create_mesh_from_glb(
        &vertecies,
        &indicies,
    )
    .map_err(|err| {
        error!("create_mesh_from_glb failed: {:?}", err);
        CalculateMeshDataError::MeshCutError
    })?;

    // The solid now owns its copy of the geometry.
    drop(vertecies);
    drop(indicies);

    // Convert LiDAR mesh.
    let mut surface: Mesh = create_mesh_from_lidar(
        &lidar_mesh,
    )
    .map_err(|err| {
        error!("create_mesh_from_lidar failed: {:?}", err);
        CalculateMeshDataError::MeshCutError
    })?;

    // Weld in local coordinates first. Transform each active vertex once.
    for (input, world) in [
        (&mut solid, glb_data.container_mesh.world),
        (&mut surface, camera.world),
    ] {
        for v in &mut input.vertices[..input.vertex_count] {
            let [x, y, z] = world.point([v.x, v.y, v.z]);
            *v = Vec3 { x, y, z };
        }
        // Preserve the discard side under a reflected transform.
        if world.determinant() < 0.0 {
            for face in &mut input.triangles[..input.triangle_count] {
                face.indices.swap(1, 2);
            }
        }
    }

    // Match the website: center in sensor space first, then transform.
    let origin = camera.world.point(measurement_center(&lidar_mesh));
    let (distance_to_ceiling_m, distance_to_floor_m) = vertical_distances(&solid, origin);
    debug!("Fill origin {:?}, ceiling {:?} m, floor {:?} m",
        origin, distance_to_ceiling_m, distance_to_floor_m);

    // Cut container using LiDAR mesh.
    let mut result = CutMesh::new();
    let mut workspace = Workspace::new();

    // Compare both meshes in the coordinates actually passed to the cutter.
    for (name, input) in [("GLB", &solid), ("LiDAR", &surface)] {
        let mut lo = [f32::INFINITY; 3];
        let mut hi = [f32::NEG_INFINITY; 3];
        for v in &input.vertices[..input.vertex_count] {
            for (i, val) in [v.x, v.y, v.z].iter().copied().enumerate() {
                lo[i] = lo[i].min(val);
                hi[i] = hi[i].max(val);
            }
        }
        debug!("{} bounds (m): min={:?}, max={:?}", name, lo, hi);
    }

    cut_with_workspace(
        &solid,
        &surface,
        &mut result,
        &mut workspace,
    )
    .map_err(|err| {
        error!("cut_with_workspace failed: {:?}", err);
        CalculateMeshDataError::MeshCutError
    })?;

    // --------------------------------------------------
    // Validate result
    // --------------------------------------------------

    result
        .validate_watertight()
        .map_err(|err| {
            error!("validate_watertight failed: {:?}", err);
            CalculateMeshDataError::MeshCutError
        })?;

    // --------------------------------------------------
    // Calculate volume
    // --------------------------------------------------

    let total_volume_m3 = calculate_mesh_volume(&solid);

    // Volume calculated from the LiDAR cut.
    let fill_volume_m3 = calculate_mesh_volume(&result);

    debug!(
        "Total container volume: {} m³",
        total_volume_m3
    );

    debug!(
        "Calculated fill volume: {} m³",
        fill_volume_m3
    );

    Ok(FillMeasurement {
        container_volume_m3: total_volume_m3,
        volume_m3: fill_volume_m3,
        distance_to_ceiling_m,
        distance_to_floor_m,
    })
}
// endregion

// region: calculate_mesh_volume
/// Calculate the volume of the mesh
fn calculate_mesh_volume<const V: usize, const T: usize>(
    mesh: &MeshStorage<V, T>,
) -> f64 {
    let mut volume = 0.0f64;

    for triangle in &mesh.triangles[..mesh.triangle_count] {
        let a = mesh.vertices[triangle.indices[0] as usize];
        let b = mesh.vertices[triangle.indices[1] as usize];
        let c = mesh.vertices[triangle.indices[2] as usize];

        let ax = a.x as f64;
        let ay = a.y as f64;
        let az = a.z as f64;

        let bx = b.x as f64;
        let by = b.y as f64;
        let bz = b.z as f64;

        let cx = c.x as f64;
        let cy = c.y as f64;
        let cz = c.z as f64;

        volume +=
            ax * (by * cz - bz * cy)
            + ay * (bz * cx - bx * cz)
            + az * (bx * cy - by * cx);
    }

    volume.abs() / 6.0
}
// endregion

// region: measurement_center
// Only the first 8 x 8 positions are measurements. Reproduce the website's
// 0.1 mm measurement border and extrusion without building another mesh.
fn measurement_center(mesh: &LidarMesh) -> [f32; 3] {
    const SIDE: usize = 8;
    const BORDER: f32 = 0.0001;
    let grid = &mesh.positions[..SIDE * SIDE];
    let mut lo = [f32::INFINITY; 3];
    let mut hi = [f32::NEG_INFINITY; 3];
    for p in grid {
        for k in 0..3 {
            lo[k] = lo[k].min(p[k]);
            hi[k] = hi[k].max(p[k]);
        }
    }
    let cx = (lo[0] + hi[0]) * 0.5;
    let cy = (lo[1] + hi[1]) * 0.5;
    for (i, p) in grid.iter().enumerate() {
        let row = i / SIDE;
        let col = i % SIDE;
        if row != 0 && row != SIDE - 1 && col != 0 && col != SIDE - 1 {
            continue;
        }
        let dx = p[0] - cx;
        let dy = p[1] - cy;
        let len = libm::sqrtf(dx * dx + dy * dy);
        if len > 1e-8 {
            let x = p[0] + BORDER * dx / len;
            let y = p[1] + BORDER * dy / len;
            lo[0] = lo[0].min(x);
            hi[0] = hi[0].max(x);
            lo[1] = lo[1].min(y);
            hi[1] = hi[1].max(y);
        }
    }
    lo[2] -= BORDER;
    core::array::from_fn(|k| (lo[k] + hi[k]) * 0.5)
}
// endregion

// region: vertical_distances
// Project onto XZ and interpolate the Y of every hit. Both windings count.
// The nearest nonnegative distance in each direction wins independently.
fn vertical_distances(solid: &Mesh, origin: [f32; 3]) -> (Option<f32>, Option<f32>) {
    let mut up = f32::INFINITY;
    let mut down = f32::INFINITY;
    for face in &solid.triangles[..solid.triangle_count] {
        let [a, b, c] = face.indices.map(|id| &solid.vertices[id as usize]);
        let Some(dy) = vertical_hit(origin, a, b, c) else { continue };
        if dy >= 0.0 { up = up.min(dy); }
        if dy <= 0.0 { down = down.min(-dy); }
    }
    (up.is_finite().then_some(up), down.is_finite().then_some(down))
}
// endregion

// region: vertical_hit
fn vertical_hit(origin: [f32; 3], a: &Vec3, b: &Vec3, c: &Vec3) -> Option<f32> {
    let edge = |p: &Vec3, q: &Vec3| {
        let px = p.x as f64 - origin[0] as f64;
        let pz = p.z as f64 - origin[2] as f64;
        let qx = q.x as f64 - origin[0] as f64;
        let qz = q.z as f64 - origin[2] as f64;
        px * qz - pz * qx
    };
    let wa = edge(b, c);
    let wb = edge(c, a);
    let wc = edge(a, b);
    if (wa < 0.0 || wb < 0.0 || wc < 0.0) && (wa > 0.0 || wb > 0.0 || wc > 0.0) {
        return None;
    }
    let area = wa + wb + wc;
    if area == 0.0 { return None; }
    let y = origin[1] as f64;
    let dy = (wa * (a.y as f64 - y) + wb * (b.y as f64 - y)
        + wc * (c.y as f64 - y)) / area;
    Some(dy as f32)
}
// endregion

// region: create_mesh_from_glb
fn create_mesh_from_glb<const V: usize, const T: usize>(
    positions: &[[f32; 3]],
    indices: &[u16],
) -> Result<MeshStorage<V, T>, CutError> {
    let mut mesh = MeshStorage::new();

    if positions.len() > V || indices.len() / 3 > T {
        error!("GLB capacity exceeded: vertices {}/{}, triangles {}/{}", positions.len(), V, indices.len() / 3, T);
        return Err(CutError::CapacityExceeded);
    }

    if indices.len() % 3 != 0 {
        error!("GLB index count {} is not divisible by 3", indices.len());
        return Err(CutError::InvalidMesh);
    }

    for (i, position) in positions.iter().enumerate() {
        mesh.vertices[i] = Vec3 {
            x: position[0],
            y: position[1],
            z: position[2],
        };
    }

    mesh.vertex_count = positions.len();

    for (i, triangle_indices) in indices.chunks_exact(3).enumerate() {
        let a = triangle_indices[0] as usize;
        let b = triangle_indices[1] as usize;
        let c = triangle_indices[2] as usize;

        if a >= positions.len() || b >= positions.len() || c >= positions.len() {
            error!("GLB triangle {} has indices [{}, {}, {}] for {} vertices", i, a, b, c, positions.len());
            return Err(CutError::InvalidMesh);
        }

        mesh.triangles[i] = Triangle {
            indices: [a as u16, b as u16, c as u16],
        };
    }

    mesh.triangle_count = indices.len() / 3;

    if glb_edges_paired(&mesh.triangles[..mesh.triangle_count]) {
        debug!("GLB edge check passed with original indices");
        return Ok(mesh);
    }

    // An export can split a position at a UV or normal seam. Only the
    // geometry is used for cutting. Never snap nearby, distinct positions.
    let mut remap = [0u16; V];
    mesh.vertex_count = 0;
    for (i, &p) in positions.iter().enumerate() {
        if let Some(first) = positions[..i].iter().position(|q| *q == p) {
            remap[i] = remap[first];
        } else {
            if mesh.vertex_count > u16::MAX as usize {
                return Err(CutError::CapacityExceeded);
            }
            remap[i] = mesh.vertex_count as u16;
            mesh.vertices[mesh.vertex_count] = Vec3 { x: p[0], y: p[1], z: p[2] };
            mesh.vertex_count += 1;
        }
    }
    debug!("GLB exact weld: {} -> {} vertices", positions.len(), mesh.vertex_count);
    for (face, tri) in mesh.triangles[..mesh.triangle_count].iter_mut().enumerate() {
        for id in &mut tri.indices {
            *id = remap[*id as usize];
        }
        let [a, b, c] = tri.indices;
        if a == b || b == c || c == a {
            error!("GLB face {} collapses after welding", face);
            return Err(CutError::InvalidMesh);
        }
    }
    if !glb_edges_paired(&mesh.triangles[..mesh.triangle_count]) {
        error!("GLB still has unpaired or non-manifold edges after exact weld");
        return Err(CutError::InvalidMesh);
    }
    debug!("GLB edge check passed after exact weld");
    Ok(mesh)
}
// endregion

// region: glb_edges_paired
fn glb_edges_paired(faces: &[Triangle]) -> bool {
    for (face, tri) in faces.iter().enumerate() {
        for k in 0..3 {
            let a = tri.indices[k];
            let b = tri.indices[(k + 1) % 3];
            let mut forward = 0usize;
            let mut reverse = 0usize;
            for other in faces {
                for j in 0..3 {
                    let edge = (other.indices[j], other.indices[(j + 1) % 3]);
                    if edge == (a, b) { forward += 1; }
                    if edge == (b, a) { reverse += 1; }
                }
            }
            if a == b || forward != 1 || reverse != 1 {
                warn!("GLB edge mismatch at face {}: {} -> {}, forward={}, reverse={}",
                    face, a, b, forward, reverse);
                return false;
            }
        }
    }
    true
}
// endregion

// region: create_mesh_from_lidar
fn create_mesh_from_lidar<const V: usize, const T: usize>(
    lidar: &LidarMesh,
) -> Result<MeshStorage<V, T>, CutError> {
    let mut mesh = MeshStorage::new();

    let triangle_count = lidar.index_count / 3;

    if lidar.vertex_count > V || triangle_count > T {
        error!("LiDAR capacity exceeded: vertices {}/{}, triangles {}/{}", lidar.vertex_count, V, triangle_count, T);
        return Err(CutError::CapacityExceeded);
    }

    if lidar.index_count % 3 != 0 {
        error!("LiDAR index count {} is not divisible by 3", lidar.index_count);
        return Err(CutError::InvalidMesh);
    }

    for i in 0..lidar.vertex_count {
        let p = lidar.positions[i];

        mesh.vertices[i] = Vec3 {
            x: p[0],
            y: p[1],
            z: p[2],
        };
    }

    mesh.vertex_count = lidar.vertex_count;

    for i in 0..triangle_count {
        let offset = i * 3;

        let a = lidar.indices[offset] as usize;
        let b = lidar.indices[offset + 1] as usize;
        let c = lidar.indices[offset + 2] as usize;

        if a >= lidar.vertex_count
            || b >= lidar.vertex_count
            || c >= lidar.vertex_count
        {
            error!("LiDAR triangle {} has indices [{}, {}, {}] for {} vertices", i, a, b, c, lidar.vertex_count);
            return Err(CutError::InvalidMesh);
        }

        mesh.triangles[i] = Triangle {
            indices: [a as u16, b as u16, c as u16],
        };
    }

    mesh.triangle_count = triangle_count;

    Ok(mesh)
}
// endregion

pub enum CalculateMeshDataError {
    IoError { error: littlefs_rust::Error },
    GlbParseError { error: GlbParseError },
    ReaderMutexFull,
    ContainerMissingIndecies,
    MeshCutError
}

pub struct FillMeasurement {
    pub volume_m3: f64,
    pub container_volume_m3: f64,
    pub distance_to_ceiling_m: Option<f32>,
    pub distance_to_floor_m: Option<f32>,
}

struct StdFileReader<'a, S: Storage> {
    file: littlefs_rust::File<'a, S>,
}

impl<'a, S: Storage> GlbReader for StdFileReader<'a, S> {
    fn read(&mut self, buffer: &mut [u8]) -> Result<u32, ()> {
        self.file
            .read(buffer)
            .map(|n| n as u32)
            .map_err(|_| ())
    }

    fn seek(&mut self, position: u32) -> Result<(), ()> {
        self.file
            .seek(littlefs_rust::SeekFrom::Start(position as u32))
            .map(|_| ())
            .map_err(|_| ())
    }
}

#[cfg(test)]
mod fill_distance_tests {
    use super::*;

    #[test]
    fn slope_edges_and_winding() {
        let a = Vec3 { x: 0.0, y: 1.0, z: 0.0 };
        let b = Vec3 { x: 2.0, y: 3.0, z: 0.0 };
        let c = Vec3 { x: 0.0, y: 1.0, z: 2.0 };
        assert_eq!(vertical_hit([0.5, 1.0, 0.5], &a, &b, &c), Some(0.5));
        assert_eq!(vertical_hit([1.0, 3.0, 1.0], &c, &b, &a), Some(-1.0));
        assert_eq!(vertical_hit([2.0, 1.0, 2.0], &a, &b, &c), None);
        assert_eq!(vertical_hit([0.0; 3], &a, &a, &c), None);
    }
}
use core::fmt::{Debug, Display, Write as FmtWrite};
use alloc::{string::{String, ToString}, vec};
use edge_http::{
    io::{
        server::{
            Connection,
            Handler,
        }
    },
    Method,
};
use esp_sync::RawMutex;
use heapless::CapacityError;
use log::{debug, error, info, trace, warn};
use embedded_io_async::{Read, Write};
use esp_println as _;
use littlefs_rust::{
    Error, Filesystem, OpenFlags, Storage
};
use embassy_sync::{
    blocking_mutex::raw::{CriticalSectionRawMutex, NoopRawMutex}, mutex::{Mutex, MutexGuard}
};
use embassy_time::{Duration, with_timeout};
use gzip_bytes::gzip_bytes;
use nojson::{RawJson, RawJsonValue};

use crate::modules::{
    file_manager::FileManager, glb_reader::{
        GlbParseError,
        GlbReader,
        get_scalar_u16_from_reader,
        get_vec3_f32_from_reader,
        parse_file_data
    }, html_form::Form, led_state_manager::LedStateManager, little_fs_storage::LittleFsStorage, mesh::{
        LidarMesh, create_lidar_mesh
    }, vl53l8cx_lidar_service::LidarReadingWatch
};

use mesh_cut::{
    CutError, CutMesh, Mesh, Triangle, Vec3, Workspace, cut_with_workspace, mesh::MeshStorage
};

pub enum WriteFileFromRequestError<E> {
    Fs(Error),
    Http(edge_http::io::Error<E>),
}

#[derive(Debug)]
pub enum SettingsError {
    IoError { error: Error },
    JsonParseError { error: JsonParseError },
    InvalidJsonError
}

impl<E> From<Error> for WriteFileFromRequestError<E> {
    fn from(error: Error) -> Self {
        Self::Fs(error)
    }
}

impl<E> From<edge_http::io::Error<E>> for WriteFileFromRequestError<E> {
    fn from(error: edge_http::io::Error<E>) -> Self {
        Self::Http(error)
    }
}

struct FillMeasurement {
    volume_m3: f64,
    distance_to_ceiling_m: Option<f32>,
    distance_to_floor_m: Option<f32>,
}

enum CalculateMeshDataError {
    IoError { error: littlefs_rust::Error },
    GlbParseError { error: GlbParseError },
    ReaderMutexFull,
    ContainerMissingIndecies,
    MeshCutError
}

/// The html of the index page of the webserver
const HTTP_INDEX_HTML: &'static [u8] = gzip_bytes!("../web/index.html");
/// The js of the index page of the webserver
const HTTP_INDEX_JS: &'static [u8] = gzip_bytes!("../web/dist/index.js");
/// The map for the js of the index page of the webserver
const HTTP_INDEX_JS_MAP: &'static [u8] = gzip_bytes!("../web/dist/index.js.map");
/// The html of the settings page of the webserver
const HTTP_SETTINGS_HTML: &'static [u8] = gzip_bytes!("../web/settings.html");
/// The base css of the web pages of the webserver
const HTTP_BASE_STYLE_CSS: &'static [u8] = gzip_bytes!("../web/assets/base_style.css");
/// The base css of the web pages of the webserver
const HTTP_COG_ICON: &'static [u8] = gzip_bytes!("../web/assets/cog_icon.svg");
/// The Fav-Icon of the website
const HTTP_FAV_ICON: &'static [u8] = gzip_bytes!("../web/favicon.ico");
/// The html of the swagger page
const HTTP_SWAGGER_HTML: &'static [u8] = gzip_bytes!("../web/swagger/index.html");
/// The openapi json for the this api
const HTTP_OPENAPI_JSON: &'static [u8] = gzip_bytes!("../web/swagger/openapi.json");
/// The html of the settings saved page
const HTTP_SETTINGS_SAVE_SUCCESS_HTML: &'static [u8] = gzip_bytes!("../web/settings_success.html");
/// The SVG of the FavIcon
const HTTP_FAV_SVG: &'static [u8] = gzip_bytes!("../FavIcon.svg");
/// The Webmanifest of the web site
const HTTP_WEBMANIFEST: &'static [u8] = gzip_bytes!("../web/manifest.webmanifest");
/// The Path of the 3D-Model in the filesystem
const GLB_FILE_PATH: &str = "Model.glb";
/// The Path of the Settings-File in the filesystem
const SETTINGS_JSON_FILE_PATH: &str = "Settings.json";
/// The size of a storage block
const STORAGE_BLOCK_SIZE: u32 = 4 * 1_024; // TODO: Mit main.rs const verbinden
/// The amount of blocks in the storage
const STORAGE_BLOCK_COUNT: u32 = 528; // TODO: Mit main.rs const verbinden
/// The size of the http-connection buffer
const HTTP_CONNECTION_BUFFER_SIZE: usize = 1024;
/// The maximum size of a json response
const HTTP_JSON_REQUEST_MAX_SIZE: usize = 1024;

pub type LidarJsonResponseBuffer =
    Mutex<CriticalSectionRawMutex, heapless::String<16_384>>;

pub struct HttpHandler<const ACTIVITY_COUNT: usize> {
    pub filesystem: &'static Mutex<
        NoopRawMutex,
        Filesystem<LittleFsStorage<'static>>,
    >,
    pub file_manager: &'static Mutex<
        NoopRawMutex,
        FileManager,
    >,
    pub reading_watch: &'static LidarReadingWatch,
    pub json_response_buffer: &'static LidarJsonResponseBuffer,
    pub led_state_manager: &'static Mutex<RawMutex, LedStateManager<ACTIVITY_COUNT>>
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

impl<const ACTIVITY_COUNT: usize> HttpHandler<ACTIVITY_COUNT> {
    // region: handle_post_settings
    /// Saves the Settings in the file system
    /// 
    /// ## Return codes
    /// - 200: The Settings was saved
    async fn handle_post_settings<T, const N: usize>(
        &self,
        conn: &mut Connection<'_, T, N>,
    ) -> Result<(), edge_http::io::Error<T::Error>>
    where
        T: Read + Write,
    {
        info!("handle_post_settings > Was called...");

        debug!("handle_post_settings > calling save_settings_from_connection");
        match self.save_settings_from_connection(conn).await {
            Ok(()) => {},
            Err(error) => return self.handle_save_settings_error(conn, error).await
        }
        debug!("handle_post_settings > Settings were saved.");

        debug!("handle_post_settings > Initialising the response...");
        match conn.initiate_response(
            303,
            Some("See Other"),
            &[
                ("Location", "/success"),
                ("Access-Control-Allow-Origin", "*")
            ],
        ).await {
            Ok(()) => {},
            Err(error) => {
                error!("handle_post_settings > Error while initializing the response: {}", error);
                return Err(error);
            }
        };
        trace!("handle_post_settings > Response was initialized. Request completed.");

        return Ok(())
    }
    // endregion

    // region: handle_get_model3d
    /// Get the active 3D-Model file.
    /// 
    /// ## Return codes
    /// - 200: The file was found and returned
    /// - 404: The file was not found
    async fn handle_get_model3d<T, const N: usize>(
        &self,
        conn: &mut Connection<'_, T, N>,
    ) -> Result<(), edge_http::io::Error<T::Error>>
    where
        T: Read + Write,
    {
        info!("handle_get_model3d > Was called...");

        debug!("handle_get_model3d > Waiting for the file system lock...");
        let filemanager = self.file_manager.lock().await;
        trace!("handle_get_model3d > File system lock was aquired.");

        debug!("handle_get_model3d > Getting the size of the 3d-model...");
        let size = match filemanager.get_3dmodel_size::<HTTP_CONNECTION_BUFFER_SIZE>().await {
            Ok(size) => size,
            Err(error) => {
                match error {
                    Error::NoEntry => {
                        info!("handle_get_model3d > Model not found in the file system. Returing 404...");
                        return self.setup_474_element_not_found(conn).await;
                    }
                    _ => {
                        error!("handle_get_model3d > Error while getting the file size: {}", error);
                        return self.setup_500_code_on_connection(conn, None).await;
                    }
                }
            }
        };
        trace!("handle_get_model3d > File size was received ({}).", size);

        debug!("handle_get_model3d > Checking for \"If-None-Match\" Header...");
        let if_none_match_header: Option<heapless::String<64>> = {
            let header = match conn.headers() {
                Err(error) => return Err(error),
                Ok(header) => header
            };
            
            header.headers.get("If-None-Match").and_then(|value| {
                let mut owned = heapless::String::new();
                owned.push_str(value).ok()?;
                Some(owned)
            })
        };

        let mut etag = heapless::String::<10>::new();
        write!(etag, "W/\"{}\"", size).unwrap();

        match if_none_match_header {
            None => {},
            Some(value) => {
                if value.as_str() == etag.as_str()
                {
                    debug!("handle_get_model3d > \"If-None-Match\"-Header matched. Returing 304 Not Modified...");
                    return match conn.initiate_response(
                        304,
                        Some("Not Modified"),
                        &[
                            ("Access-Control-Allow-Origin", "*")
                        ],
                    ).await {
                        Ok(()) => Ok(()),
                        Err(error) => {
                            error!("handle_get_model3d > Error while initializing the response: {}", error);
                            return Err(error);
                        }
                    };
                }
                else
                {
                    debug!("handle_get_model3d > \"If-None-Match\"-Header didn't match. Continuing normally...");    
                }
            }
        }

        let mut content_length = heapless::String::<10>::new();
        write!(content_length, "{}", size).unwrap();

        let mut content_disposition = heapless::String::<64>::new();
        write!(content_disposition, "attachment; filename=\"{}\"", GLB_FILE_PATH).unwrap();

        debug!("handle_get_model3d > Initialising the response...");
        match conn.initiate_response(
            200,
            Some("OK"),
            &[
                ("Content-Type", "model/gltf-binary"),
                ("Content-Length", content_length.as_str()),
                ("Content-Disposition", content_disposition.as_str()),
                ("ETag", etag.as_str()),
                ("Access-Control-Allow-Origin", "*")
            ],
        ).await {
            Ok(()) => {},
            Err(error) => {
                error!("handle_get_model3d > Error while initializing the response: {}", error);
                return Err(error);
            }
        };
        trace!("handle_get_model3d > Response was initialized.");

        debug!("handle_get_model3d > Loading the 3d-model from the file system...");
        match filemanager.load_3dmodel::<_, HTTP_CONNECTION_BUFFER_SIZE>(conn).await {
            Ok(()) => {},
            Err(error) => {
                match error {
                    crate::modules::file_manager::FileManagerError::Fs(error) => {
                        error!("handle_get_model3d > Error while loading the 3d-model file: {}", error);
                        return self.setup_500_code_on_connection(conn, None).await;
                    },
                    crate::modules::file_manager::FileManagerError::Generic(error) => {
                        error!("handle_get_model3d > Error while loading the 3d-model file: {}", error);
                        return Err(error);
                    }
                }
            }
        };
        trace!("handle_get_model3d > 3d-model was loaded. Request completed.");

        return Ok(());
    }
    // endregion

    // region: handle_put_model3d
    /// Sets the active 3D-Model file
    /// 
    /// ## Parameters
    /// - Body: The glb file that should be set
    /// 
    /// ## Return codes
    /// - 204: The file was saved
    async fn handle_put_model3d<T, const N: usize>(
        &self,
        conn: &mut Connection<'_, T, N>,
    ) -> Result<(), edge_http::io::Error<T::Error>>
    where
        T: Read + Write,
    {
        info!("handle_put_model3d > Was called...");

        debug!("handle_get_model3d > Waiting for the file system lock...");
        let filemanager = self.file_manager.lock().await;
        trace!("handle_get_model3d > File system lock was aquired.");

        debug!("handle_put_model3d > Calling save_3dmodel...");
        match filemanager.save_3dmodel::<_, HTTP_CONNECTION_BUFFER_SIZE>(conn).await {
            Ok(()) => {},
            Err(error) => {
                match error {
                    crate::modules::file_manager::FileManagerError::Fs(error) => {
                        error!("Could not open file {} for writing: {:?}", GLB_FILE_PATH, error);
                    }
                    crate::modules::file_manager::FileManagerError::Generic(error) => {
                        error!("Could not read from the request: {:?}", error);
                    }
                }

                return self.setup_500_code_on_connection(conn, None).await;
            }
        };
        trace!("handle_put_model3d > Completed save_3dmodel.");

        debug!("handle_put_model3d > Initialising the response...");
        match conn.initiate_response(
            204,
            Some("No Content"),
            &[
                ("Access-Control-Allow-Origin", "*")
            ],
        ).await {
            Ok(()) => {},
            Err(error) => {
                error!("handle_put_model3d > Error while initializing the response: {}", error);
                return Err(error);
            }
        };
        trace!("handle_put_model3d > Response was initialized. Request completed.");

        return Ok(())
    }
    // endregion

    // region: handle_api_get_settings
    /// Get the settings
    /// 
    /// ## Return codes
    /// - 200: The settings were received
    /// - 404: Settings not found
    async fn handle_api_get_settings<T, const N: usize>(
        &self,
        conn: &mut Connection<'_, T, N>,
    ) -> Result<(), edge_http::io::Error<T::Error>>
    where
        T: Read + Write,
    {
        info!("handle_api_get_settings > Was called...");

        debug!("handle_api_get_settings > Waitung for the file system lock...");
        let filemanager = self.file_manager.lock().await;
        trace!("handle_api_get_settings > File system lock was aquired.");

        let mut content_disposition = heapless::String::<64>::new();
        write!(content_disposition, "attachment; filename=\"{}\"", SETTINGS_JSON_FILE_PATH).unwrap();

        debug!("handle_api_get_settings > Initialising the response...");
        match conn.initiate_response(
            200,
            Some("OK"),
            &[
                ("Content-Type", "application/json"),
                ("Content-Disposition", content_disposition.as_str()),
                ("Access-Control-Allow-Origin", "*")
            ],
        ).await {
            Ok(()) => {},
            Err(error) => {
                error!("handle_api_get_settings > Error while initializing the response: {}", error);
                return Err(error);
            }
        };
        trace!("handle_api_get_settings > Response was initialized.");

        debug!("handle_api_get_settings > Loads the settings from the fs...");
        match filemanager.load_settings::<_, HTTP_CONNECTION_BUFFER_SIZE>(conn).await {
            Ok(()) => {},
            Err(error) => {
                match error {
                    crate::modules::file_manager::FileManagerError::Fs(error) => {
                        // TODO: Hier muss 404 extra zurück gegeben
                        error!("handle_api_get_settings > Error while loading the settings file: {}", error);
                        return self.setup_500_code_on_connection(conn, None).await;
                    },
                    crate::modules::file_manager::FileManagerError::Generic(error) => {
                        error!("handle_api_get_settings > Error while loading the settings file: {}", error);
                        return Err(error);
                    }
                }
            }
        };
        trace!("handle_api_get_settings > File was loaded. Request completed.");

        return Ok(());
    }
    // endregion

    // region: handle_put_settings
    /// Saves the settings in the fs
    /// 
    /// ## Return codes
    /// - 204: The settings were saved
    /// - 400: The Request-Parametrs were invalid
    async fn handle_put_settings<T, const N: usize>(
        &self,
        conn: &mut Connection<'_, T, N>,
    ) -> Result<(), edge_http::io::Error<T::Error>>
    where
        T: Read + Write,
    {
        info!("handle_put_settings > Was called...");

        debug!("handle_put_settings > calling save_settings_from_connection");
        match self.save_settings_from_connection(conn).await {
            Ok(()) => {},
            Err(error) => return self.handle_save_settings_error(conn, error).await
        }
        debug!("handle_put_settings > Settings were saved. Reqeust completed.");

        debug!("handle_put_settings > Initialising the response...");
        match conn.initiate_response(
            204,
            Some("No Content"),
            &[
                ("Access-Control-Allow-Origin", "*")
            ],
        ).await {
            Ok(()) => {},
            Err(error) => {
                error!("handle_put_settings > Error while initializing the response: {}", error);
                return Err(error);
            }
        };
        trace!("handle_put_settings > Response was initialized. Request completed.");

        return Ok(());
    }
    // endregion

    // region: handle_get_api_data_full
    /// Returns the latest LIDAR data as JSON
    /// 
    /// ## Returns codes
    /// - 200: The reading was successfully received
    async fn handle_get_api_data_full<T, const N: usize>(
        &self,
        conn: &mut Connection<'_, T, N>,
    ) -> Result<(), edge_http::io::Error<T::Error>>
    where
        T: Read + Write,
    {
        info!("handle_get_api_data_full > Was called...");

        debug!("handle_get_api_data_full > Getting the latest lidar reading...");
        let mut receiver = self.reading_watch.receiver().unwrap();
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
        let mut response = self.json_response_buffer.lock().await;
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
    async fn handle_get_api_data<T, const N: usize>(
        &self,
        conn: &mut Connection<'_, T, N>,
    ) -> Result<(), edge_http::io::Error<T::Error>>
    where
        T: Read + Write,
    {
        info!("handle_get_api_data > Was called...");

        debug!("handle_get_api_data > Getting the latest lidar reading...");
        let mut receiver = match self.reading_watch.receiver() {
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
        let mut response = self.json_response_buffer.lock().await;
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
    ///⚠️ Returns the latest LIDAR data as JSON
    /// 
    /// ## Returns codes
    /// - 200: The reading was successfully received
    async fn handle_get_fillstate<T, const N: usize>(
        &self,
        conn: &mut Connection<'_, T, N>,
    ) -> Result<(), edge_http::io::Error<T::Error>>
    where
        T: Read + Write,
    {
        info!("handle_get_fillstate > Was called...");

        let settings = match self.load_settings_from_flash().await {
            Ok(value) => value,
            Err(error) => match error {
                SettingsError::IoError { error } => {
                    match error {
                        Error::NoEntry => return self.setup_424_code_failed_dependency(
                            conn, 
                            "{\"settings-file.exists\":\"The settings-file wasn't found. Is it not setup yet?\"}"
                        ).await,
                        _ => {                            
                            error!("handle_get_fillstate > Error while loading the settings: IoError {}", error);
                            return self.setup_500_general(conn).await;
                        }
                    }
                },
                SettingsError::InvalidJsonError => {
                    error!("handle_get_fillstate > Error while loading the settings: InvalidJsonError");
                    return self.setup_500_general(conn).await;
                },
                SettingsError::JsonParseError { error } => {
                    error!("handle_get_fillstate > Error while loading the settings: JsonParseError {}", error);
                    return self.setup_500_general(conn).await;
                }
            }
        };

        let mesh_data = match self.get_container_mesh_data(&settings).await {
            Ok(value) => value,
            Err(error) => match error {
                CalculateMeshDataError::IoError { error } => {
                    match error {
                        Error::NoEntry => return self.setup_424_code_failed_dependency(
                            conn, 
                            "{\"settings-file.exists\":\"The settings-file wasn't found. Is it not setup yet?\"}"
                        ).await,
                        _ => {                            
                            error!("handle_get_fillstate > Error while loading the mesh data from the 3dmodel: IoError {}", error);
                            return self.setup_500_general(conn).await;
                        }
                    }
                },
                CalculateMeshDataError::ReaderMutexFull => {
                    error!("handle_get_fillstate > Error while loading the mesh data from the 3dmodel: ReaderMutexFull");
                    return self.setup_500_general(conn).await;
                },
                CalculateMeshDataError::GlbParseError { error } => {
                    error!("handle_get_fillstate > Error while loading the mesh data from the 3dmodel: GlbParseError {}", error);
                    return self.setup_500_general(conn).await;
                },
                CalculateMeshDataError::ContainerMissingIndecies => {
                    error!("handle_get_fillstate > Error while loading the mesh data from the 3dmodel: ContainerMissingIndecies");
                    return self.setup_500_general(conn).await;
                },
                CalculateMeshDataError::MeshCutError => {
                    error!("handle_get_fillstate > Error while loading the mesh data from the 3dmodel: MeshCutError");
                    return self.setup_500_general(conn).await;
                }
            }
        };

        let json = nojson::json(|f| {
            f.object(|f| {
                // Preserve the original volume key for existing clients.
                f.member("volume_m3", mesh_data.volume_m3)?;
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
        let mut response = self.json_response_buffer.lock().await;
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

    async fn get_container_mesh_data(
        &self,
        settings: &Settings,
    ) -> Result<FillMeasurement, CalculateMeshDataError> {
        debug!("get_container_mesh_data > Waiting for a lock on the file system...");
        let fs = self.filesystem.lock().await;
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
            let mut receiver = match self.reading_watch.receiver() {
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

        let mut volume = 0.0f64;

        for triangle in &result.triangles[..result.triangle_count] {
            let a = result.vertices[triangle.indices[0] as usize];
            let b = result.vertices[triangle.indices[1] as usize];
            let c = result.vertices[triangle.indices[2] as usize];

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

        let volume_m3 = volume.abs() / 6.0;

        debug!(
            "Calculated container volume: {} m³",
            volume_m3
        );

        Ok(FillMeasurement {
            volume_m3: volume_m3,
            distance_to_ceiling_m,
            distance_to_floor_m,
        })
    }


    // region: load_settings_from_flash
    /// Loads the Settings form the flash storage
    /// 
    /// ## Returns
    /// Returns the flash settings from the flash storage
    pub async fn load_settings_from_flash(&self) -> Result<Settings, SettingsError> {
        debug!("load_settings_from_flash > Waiting for a lock on the file system...");
        let fs = self.filesystem.lock().await;
        trace!("load_settings_from_flash > Filesystem lock was aquired.");

        debug!("load_settings_from_flash > Trying to open the file \"{}\" ...", SETTINGS_JSON_FILE_PATH);
        let file = match fs.open(SETTINGS_JSON_FILE_PATH, OpenFlags::READ) {
            Ok(file) => file,
            Err(error) => return Err(SettingsError::IoError { error: error })
        };
        trace!("load_settings_from_flash > File was successfully opend.");

        let file_size = file.size() as usize;

        let mut json_bytes = vec![0; file_size];
        let bytes_read = file
            .read(&mut json_bytes)
            .map_err(|error| SettingsError::IoError { error: error })?;

        if bytes_read != file_size as u32
        {
            return Err(SettingsError::InvalidJsonError);
        }

        let json_text = core::str::from_utf8(&json_bytes)
            .map_err(|_| SettingsError::InvalidJsonError)?;
        let raw_json = RawJson::parse(json_text)
            .map_err(|_| SettingsError::InvalidJsonError)?;
        let json = Settings::try_from(raw_json.value())
            .map_err(|_| SettingsError::InvalidJsonError)?;

        trace!("load_settings_from_flash > The settings were parsed.");

        return Ok(json);
    }
    // endregion

    // region: handle_get_api_storage_info
    /// Get the stats of the storage of the esp32
    /// 
    /// ## Return codes
    /// - 200: Returns the stats of the file system
    async fn handle_get_api_storage_info<T, const N: usize>(
        &self,
        conn: &mut Connection<'_, T, N>,
    ) -> Result<(), edge_http::io::Error<T::Error>>
    where
        T: Read + Write,
    {
        info!("handle_get_api_storage_info > Was called...");

        debug!("handle_get_api_storage_info > Waiting for a lock on the file system...");
        let fs = self.filesystem.lock().await;
        trace!("handle_get_api_storage_info > Filesystem lock was aquired.");

        debug!("handle_get_api_storage_info > Calling get_fs_stat...");
        let file_system_stat = match get_fs_stat(fs) {
            Ok(stat) => stat,
            Err(error) => {
                error!("handle_get_api_storage_info > Error while getting the fs stats: {:?}.", error);
                return self.setup_500_code_on_connection(conn, None).await;
            }
        };
        trace!("handle_get_api_storage_info > Completed get_fs_stat.");

        debug!("handle_get_api_storage_info > Parsing the json for the response...");
        let json = nojson::json(|f| {
            f.object(|f| {
                f.member("total_bytes", file_system_stat.total_bytes)?;
                f.member("used_bytes", file_system_stat.used_bytes)?;
                f.member("free_bytes", file_system_stat.free_bytes)
            })
        });
        trace!("handle_get_api_storage_info > Json parse is complete.");

        debug!("handle_get_api_storage_info > Initialising the response...");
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
                error!("handle_get_api_storage_info > Error while initializing the response: {}", error);
                return Err(error);
            }
        };
        trace!("handle_get_api_storage_info > Response was initialized.");

        let mut response = self.json_response_buffer.lock().await;
        response.clear();
        write!(response, "{}", json).unwrap();

        debug!("handle_get_api_storage_info > Writing the json to the response...");
        match conn.write_all(response.as_bytes()).await {
            Ok(()) => {},
            Err(error) => {
                error!("handle_get_api_storage_info > Error while writing the response body: {}", error);
                return Err(error);
            }
        };
        trace!("handle_get_api_storage_info > Json was written. Request completed.");

        return Ok(())
    }
    // endregion

    // region: handle_put_led_brightness
    /// Sets the brightness of the led
    /// 
    /// ## Querry-Parameters
    /// - brightness: The new brightness of the led
    /// 
    /// ## Return codes
    /// - 204: Brightness was set
    async fn handle_put_led_brightness<T, const N: usize>(
        &self,
        conn: &mut Connection<'_, T, N>,
    ) -> Result<(), edge_http::io::Error<T::Error>>
    where
        T: Read + Write,
    {
        info!("handle_put_led_brightness > Was called...");

        let headers = conn.headers()?;
        let path = headers.path;

        let (_route, query) = path.split_once('?').unwrap_or((path, ""));

        let brightness = match get_query_param(query, "brightness") {
            None => {
                warn!("handle_put_led_brightness > Query-Parameter \"brightness\" is missing. Returning 400...");
                return self.setup_400_code_wrong_content_type(
                    conn,
                    "",
                    Some("")
                ).await;
            },
            Some(value) => match value.parse::<u8>() {
                Err(error) => {
                    warn!("handle_put_led_brightness > Query-Parameter \"brightness\" couldn't be parsed to u8 ({}). Returning 400...", error);
                    return self.setup_400_code_wrong_content_type(
                        conn,
                        "",
                        Some("")
                    ).await;
                },
                Ok(value) => value
            }
        };

        self.led_state_manager.lock().await.brightness = brightness;

        debug!("handle_put_led_brightness > Initialising the response...");
        match conn.initiate_response(
            204,
            Some("No Content"),
            &[
                ("Access-Control-Allow-Origin", "*")
            ],
        ).await {
            Ok(()) => {},
            Err(error) => {
                error!("handle_put_led_brightness > Error while initializing the response: {}", error);
                return Err(error);
            }
        };
        trace!("handle_put_led_brightness > Response was initialized. Request completed.");

        return Ok(())
    }
    // endregion

    // region: save_settings_from_connection
    /// Saves the settings json from the connection in the fs
    async fn save_settings_from_connection<T, const N: usize>(
        &self,
        conn: &mut Connection<'_, T, N>,
    ) -> Result<(), SaveSettingsError<T>>
    where
        T: Read + Write,
    {
        info!("save_settings_from_connection > Was called...");

        debug!("save_settings_from_connection > Validating the \"Content-Type\" Header...");
        let content_type_header: Option<heapless::String<64>> = {
            let header = match conn.headers() {
                Err(error) => return Err(SaveSettingsError::HttpError { error }),
                Ok(header) => header
            };
            
            header.headers.get("Content-Type").and_then(|value| {
                let mut owned = heapless::String::new();
                owned.push_str(value).ok()?;
                Some(owned)
            })
        };

        let content_type_header = content_type_header.as_deref();

        let settings: Settings;

        if content_type_header == Some("application/json") {
            debug!("save_settings_from_connection > Parsing the json from the request...");
            let parse_result = parse_json_from_reader::<HTTP_JSON_REQUEST_MAX_SIZE, _, _, _>(
                conn,
                parse_settings_from_json,
            ).await;

            settings = match parse_result {
                Ok(settings) => settings,
                Err(JsonParseError::BodyTooLong) => {
                    return Err(SaveSettingsError::BodyTooLong { max_length: HTTP_JSON_REQUEST_MAX_SIZE })
                }
                Err(error) => {
                    return Err(SaveSettingsError::JsonParseError { error })
                }
            };
            trace!("save_settings_from_connection > The settings were parsed.");
        }
        else if content_type_header == Some("application/x-www-form-urlencoded") {
            let parse_result = parse_www_form_urlencoded_from_reader::<HTTP_JSON_REQUEST_MAX_SIZE, _, _, _>(
                conn,
                parse_settings_from_www_form,
            ).await;

            settings = match parse_result {
                Ok(settings) => settings,
                Err(WwwFormParseError::BodyTooLong) => {
                    return Err(SaveSettingsError::BodyTooLong { max_length: HTTP_JSON_REQUEST_MAX_SIZE })
                }
                Err(WwwFormParseError::ReaderReadFailed) => {
                    return Err(SaveSettingsError::JsonParseError { error: JsonParseError::ReaderReadFailed })
                }
                Err(WwwFormParseError::Utf8ConvertError { error }) => {
                    return Err(SaveSettingsError::JsonParseError { error: JsonParseError::Utf8ConvertError { error } })
                }
                Err(WwwFormParseError::JsonParseError { error }) => {
                    return Err(SaveSettingsError::JsonParseError { error: JsonParseError::JsonParseError { error } })
                }
            };
            trace!("save_settings_from_connection > The settings were parsed from the form body.");
        }
        else {
            let mut expected_type = heapless::String::new();
            match expected_type.push_str("application/json") {
                Err(error) => return Err(SaveSettingsError::ContentCapacityError { error }),
                Ok(()) => {}
            };

            let mut acutal_type = heapless::String::new();
            match acutal_type.push_str(content_type_header.unwrap_or("<Not-Found>")) {
                Err(error) => return Err(SaveSettingsError::ContentCapacityError { error }),
                Ok(()) => {}
            };

            return Err(
                SaveSettingsError::ContentTypeWrong {
                    expected_type: expected_type,
                    acutal_type: acutal_type
                }
            );
        }
        trace!("save_settings_from_connection > The \"Content-Type\" Header was correct.");

        debug!("save_settings_from_connection > Parsing settings to json...");
        let json = nojson::json(|f| {
            f.object(|f| {
                f.member("main_mesh_name", settings.main_mesh_name.as_str())?;
                f.member("lidar_camera_name", settings.lidar_camera_name.as_str())?;
                f.member("wifi_ssid", settings.wifi_ssid.as_str())?;
                f.member("wifi_password", settings.wifi_password.as_str())?;

                Ok(())
            })
        });
        trace!("save_settings_from_connection > Parsing to json done.");

        debug!("save_settings_from_connection > Waiting for a lock on the file system...");
        let fs = self.filesystem.lock().await;
        trace!("save_settings_from_connection > Filesystem lock was aquired.");

        debug!("save_settings_from_connection > Trying to open the file \"{}\" ...", SETTINGS_JSON_FILE_PATH);
        let file: littlefs_rust::File<'_, LittleFsStorage<'static>> = match fs.open(SETTINGS_JSON_FILE_PATH, OpenFlags::WRITE | OpenFlags::CREATE | OpenFlags::TRUNC) {
            Ok(file) => file,
            Err(error) => {
                return Err(SaveSettingsError::OpenFileError { error })
            }
        };
        trace!("save_settings_from_connection > File was successfully opend.");

        debug!("save_settings_from_connection > Writing the json to the file \"{}\" ...", SETTINGS_JSON_FILE_PATH);
        match file.write(json.to_string().as_bytes()) {
            Ok(_) => {},
            Err(error) => {
                return Err(SaveSettingsError::WriteFileError { error })
            }
        };
        trace!("save_settings_from_connection > Writing is done.");

        return Ok(());
    }
    // endregion

    // region: handle_not_found
    /// Returns the error-page, when an unknown path was requested
    /// 
    /// ## Returns codes
    /// - 404: Will always be returned
    async fn handle_not_found<T, const N: usize>(
        &self,
        conn: &mut Connection<'_, T, N>,
    ) -> Result<(), edge_http::io::Error<T::Error>>
    where
        T: Read + Write,
    {
        info!("handle_not_found > Was called...");

        debug!("handle_not_found > Initialising the response...");
        match conn.initiate_response(
            404,
            Some("Not Found"),
            &[
                ("Content-Type", "text/plain"),
                ("Access-Control-Allow-Origin", "*")
            ],
        ).await {
            Ok(()) => {},
            Err(error) => {
                error!("handle_not_found > Error while initializing the response: {}", error);
                return Err(error);
            }
        };
        trace!("handle_not_found > Response was initialized.");

        debug!("handle_not_found > Writing the text to the response...");
        match conn.write_all(b"404 Not Found\n").await {
            Ok(()) => {},
            Err(error) => {
                error!("handle_not_found > Error while writing the response body: {}", error);
                return Err(error);
            }
        };
        trace!("handle_not_found > Text was written. Request completed.");

        return Ok(())
    }
    // endregion

    // region: serve_static_content
    /// Serves the static content
    /// 
    /// ## Return codes
    /// - 200: The static content was found and returned
    async fn serve_static_content<T, const N: usize>(
        &self,
        conn: &mut Connection<'_, T, N>,
        mime_type: &str,
        content_bytes: &[u8]
    ) -> Result<(), edge_http::io::Error<T::Error>>
    where
        T: Read + Write,
    {
        info!("serve_static_content > Was called...");

        debug!("serve_static_content > Checking for \"If-None-Match\" Header...");
        let if_none_match_header: Option<heapless::String<64>> = {
            let header = match conn.headers() {
                Err(error) => return Err(error),
                Ok(header) => header
            };
            
            header.headers.get("If-None-Match").and_then(|value| {
                let mut owned = heapless::String::new();
                owned.push_str(value).ok()?;
                Some(owned)
            })
        };

        let mut content_length = heapless::String::<10>::new();
        write!(content_length, "{}", content_bytes.len()).unwrap();

        let mut etag = heapless::String::<10>::new();
        write!(etag, "W/\"{}\"", content_bytes.len()).unwrap();

        match if_none_match_header {
            None => {},
            Some(value) => {
                if value.as_str() == etag.as_str()
                {
                    debug!("serve_static_content > \"If-None-Match\"-Header matched. Returing 304 Not Modified...");
                    return match conn.initiate_response(
                        304,
                        Some("Not Modified"),
                        &[
                            ("Access-Control-Allow-Origin", "*")
                        ],
                    ).await {
                        Ok(()) => Ok(()),
                        Err(error) => {
                            error!("serve_static_content > Error while initializing the response: {}", error);
                            return Err(error);
                        }
                    };
                }
                else
                {
                    debug!("serve_static_content > \"If-None-Match\"-Header didn't match. Continuing normally...");    
                }
            }
        }

        debug!("serve_static_content > Initialising the response (200; {})...", mime_type);
        match conn.initiate_response(
            200,
            Some("OK"),
            &[
                ("Content-Type", mime_type),
                ("Content-Length", content_length.as_str()),
                ("Content-Encoding", "gzip"),
                ("ETag", etag.as_str()),
                ("Access-Control-Allow-Origin", "*")
            ],
        ).await {
            Ok(()) => {},
            Err(error) => {
                error!("serve_static_content > Error while initializing the response: {}", error);
                return Err(error);
            }
        };
        trace!("serve_static_content > Response was initialized.");

        debug!("serve_static_content > Writing the bytes ({}) to the response...", content_bytes.len());
        match conn.write_all(content_bytes).await {
            Ok(()) => {},
            Err(error) => {
                error!("serve_static_content > Error while writing the response body: {}", error);
                return Err(error);
            }
        };
        trace!("serve_static_content > Bytes was written. Request completed.");

        return Ok(());
    }
    // endregion

    // region: handle_save_settings_error
    /// Logs and returns the appropriete Error to the web client
    /// 
    /// ## Parameters
    /// - conn: The connection of the request
    /// - save_error: The error that should be handled
    /// 
    /// ## Return codes
    /// - 400: The settigs was invalid
    async fn handle_save_settings_error<T, const N: usize>(
        &self,
        conn: &mut Connection<'_, T, N>,
        save_error: SaveSettingsError<T>
    ) -> Result<(), edge_http::io::Error<T::Error>>
    where
        T: Read + Write,
    {
        debug!("handle_save_settings_error > Was called...");

        match save_error {
            SaveSettingsError::HttpError { error } => {
                error!("handle_put_settings > Unkown Error while getting the headers of the request: {}", error);
                return Err(error)
            },
            SaveSettingsError::ContentCapacityError { error } => {
                error!("handle_put_settings > The Content-Type header couldn't be parsed because it was to long: {}", error);
                return self.setup_500_code_on_connection(conn, None).await;
            },
            SaveSettingsError::ContentTypeWrong { expected_type, acutal_type } => {
                error!(
                    "handle_put_settings > Error while saving the settings. The received Content-Type was unexpeted (actual: {}; received: {}). Sending 400 back...",
                    acutal_type,
                    expected_type
                );
                return self.setup_400_code_wrong_content_type(
                    conn,
                    expected_type.as_str(),
                    Some(acutal_type.as_str())
                ).await;
            },
            SaveSettingsError::BodyTooLong { max_length } => {
                error!(
                    "handle_put_settings > Error while saving the settings. The received body was longer than the max length ({}). Sending 400 back...",
                    max_length
                );
                return self.setup_400_code_body_too_long(
                    conn, 
                    HTTP_JSON_REQUEST_MAX_SIZE
                ).await;
            },
            SaveSettingsError::JsonParseError { error } => match error {
                JsonParseError::BodyTooLong => {
                    error!("handle_put_settings > Error while parsing the json to save (BodyTooLong).");
                    return self.setup_400_code_json_inavalid(conn).await;
                },
                JsonParseError::ReaderReadFailed => {
                    error!("handle_put_settings > Error while parsing the json to save (ReaderReadFailed).");
                    return self.setup_500_code_on_connection(conn, None).await;
                },
                JsonParseError::Utf8ConvertError { error } => {
                    error!("handle_put_settings > Error while parsing the json to save (Utf8ConvertError).{}", error);
                    return self.setup_500_code_on_connection(conn, None).await;
                },
                JsonParseError::JsonParseError { error } => {
                    error!("handle_put_settings > Error while parsing the json to save (JsonParseError): {}", error);
                    return self.setup_500_code_on_connection(conn, None).await;
                }
            },
            SaveSettingsError::OpenFileError { error } => {
                error!("handle_put_settings > Error while opening the file to save the settings to: {}", error);
                return self.setup_500_code_on_connection(conn, None).await;
            },
            SaveSettingsError::WriteFileError { error } => {
                error!("handle_put_settings > Error while writing the settings to the file: {}", error);
                return self.setup_500_code_on_connection(conn, None).await;
            }
        }
    }
    // endregion

    // region: setup_500_code_on_connection
    /// Sets the http code 500 on the connection
    /// 
    /// ## Parameters
    /// - conn: The connection to write the code to
    /// - body_text: The text that should be written to the body
    async fn setup_500_code_on_connection<T, const N: usize>(
        &self,
        conn: &mut Connection<'_, T, N>,
        body_text: Option<&str>,
    ) -> Result<(), edge_http::io::Error<T::Error>>
    where
        T: Read + Write,
    {
        debug!("setup_500_code_on_connection > Was called...");

        debug!("setup_500_code_on_connection > Initialising the response...");
        match conn.initiate_response(
            500,
            Some("Internal Server Error"),
            &[
                ("Content-Type", "text/plain"),
                ("Access-Control-Allow-Origin", "*")
            ],
        ).await {
            Ok(()) => {},
            Err(error) => {
                error!("setup_500_code_on_connection > Error while initializing the response: {}", error);
                return Err(error);
            }
        };
        trace!("setup_500_code_on_connection > Response was initialized.");

        match body_text {
            None => {},
            Some(body_text) => {
                debug!("setup_500_code_on_connection > Writing the text to the response...");
                match conn.write_all(body_text.as_bytes()).await {
                    Ok(()) => {},
                    Err(error) => {
                        error!("setup_500_code_on_connection > Error while writing the response body: {}", error);
                        return Err(error);
                    }
                };
            }
        }

        trace!("setup_500_code_on_connection > Is Done.");

        return Ok(());
    }
    // endregion

    // region: setup_400_code_wrong_content_type
    /// Setts the http code 400 on the connection and a description
    /// for the wrong content-type
    /// 
    /// ## Parameters 
    /// - conn: The connection to write the code to
    /// - expected_content_type_header: The expected content type
    /// - actual_content_type_header: The actual content type
    async fn setup_400_code_wrong_content_type<T, const N: usize>(
        &self,
        conn: &mut Connection<'_, T, N>,
        expected_content_type_header: &str,
        actual_content_type_header: Option<&str>,
    ) -> Result<(), edge_http::io::Error<T::Error>>
    where
        T: Read + Write,
    {
        debug!("setup_400_code_wrong_content_type > Was called...");

        debug!("setup_400_code_wrong_content_type > \"Content-Type\" Header is wrong. Initialising 400...");
        match conn.initiate_response(
            400,
            Some("Bad Request"),
            &[
                ("Content-Type", "application/json"),
                ("Access-Control-Allow-Origin", "*")
            ],
        ).await {
            Ok(()) => {},
            Err(error) => {
                error!("setup_400_code_wrong_content_type > Error while initializing the response: {}", error);
                return Err(error);
            }
        };
        trace!("setup_400_code_wrong_content_type > Response was initialized.");

        debug!("setup_400_code_wrong_content_type > Writing the json to the response...");
        let mut response = self.json_response_buffer.lock().await;
        response.clear();
        write!(
            response,
            "{{ header.content-type: \"Content-Type was unexpected (expected: \\\"{}\\\"; actual: \\\"{}\\\"\" }}",
            expected_content_type_header,
            actual_content_type_header.unwrap_or("<Missing>")
        ).unwrap();
        match conn.write_all(response.as_bytes()).await {
            Ok(()) => {},
            Err(error) => {
                error!("setup_400_code_wrong_content_type > Error while writing the response body: {}", error);
                return Err(error);
            }
        };
        trace!("setup_400_code_wrong_content_type > Text was written. Request completed.");

        return Ok(());
    }
    // endregion

    // region: setup_400_code_body_too_long
    /// Setts the http code 400 on the connection and a description
    /// for the body that is too long
    /// 
    /// ## Parameters 
    /// - conn: The connection to write the code to
    /// - max_length: The max length for the body
    async fn setup_400_code_body_too_long<T, const N: usize>(
        &self,
        conn: &mut Connection<'_, T, N>,
        max_length: usize,
    ) -> Result<(), edge_http::io::Error<T::Error>>
    where
        T: Read + Write,
    {
        debug!("setup_400_code_body_too_long > Was called...");

        debug!("setup_400_code_body_too_long > Body is too long. Initialising 400...");
        match conn.initiate_response(
            400,
            Some("Bad Request"),
            &[
                ("Content-Type", "application/json"),
                ("Access-Control-Allow-Origin", "*")
            ],
        ).await {
            Ok(()) => {},
            Err(error) => {
                error!("setup_400_code_body_too_long > Error while initializing the response: {}", error);
                return Err(error);
            }
        };
        trace!("setup_400_code_body_too_long > Response was initialized.");

        debug!("setup_400_code_body_too_long > Writing the json to the response...");
        let mut response = self.json_response_buffer.lock().await;
        response.clear();
        write!(
            response,
            "{{ body.too_long: \"The body is longer then {}\" }}",
            max_length
        ).unwrap();
        match conn.write_all(response.as_bytes()).await {
            Ok(()) => {},
            Err(error) => {
                error!("setup_400_code_body_too_long > Error while writing the response body: {}", error);
                return Err(error);
            }
        };
        trace!("setup_400_code_body_too_long > Text was written. Request completed.");

        return Ok(());
    }
    // endregion

    // region: setup_400_code_json_inavalid
    /// Setts the http code 400 on the connection and a description
    /// for the body that the json was wrong
    /// 
    /// ## Parameters 
    /// - conn: The connection to write the code to
    async fn setup_400_code_json_inavalid<T, const N: usize>(
        &self,
        conn: &mut Connection<'_, T, N>,
    ) -> Result<(), edge_http::io::Error<T::Error>>
    where
        T: Read + Write,
    {
        debug!("setup_400_code_json_inavalid > Was called...");

        debug!("setup_400_code_json_inavalid > Body is too long. Initialising 400...");
        match conn.initiate_response(
            400,
            Some("Bad Request"),
            &[
                ("Content-Type", "application/json"),
                ("Access-Control-Allow-Origin", "*")
            ],
        ).await {
            Ok(()) => {},
            Err(error) => {
                error!("setup_400_code_json_inavalid > Error while initializing the response: {}", error);
                return Err(error);
            }
        };
        trace!("setup_400_code_json_inavalid > Response was initialized.");

        debug!("setup_400_code_json_inavalid > Writing the json to the response...");
        let mut response = self.json_response_buffer.lock().await;
        response.clear();
        write!(
            response,
            "{{ body.json_invalid: \"The json in the body is invalid.\" }}"
        ).unwrap();
        match conn.write_all(response.as_bytes()).await {
            Ok(()) => {},
            Err(error) => {
                error!("setup_400_code_json_inavalid > Error while writing the response body: {}", error);
                return Err(error);
            }
        };
        trace!("setup_400_code_json_inavalid > Text was written. Request completed.");

        return Ok(());
    }
    // endregion

    // region: setup_424_code_failed_dependency
    /// Setts the http code 424 on the connection and the description for the body
    /// 
    /// ## Parameters 
    /// - conn: The connection to write the code to
    /// - description: The Description that should be written to the body
    async fn setup_424_code_failed_dependency<T, const N: usize>(
        &self,
        conn: &mut Connection<'_, T, N>,
        description: &str
    ) -> Result<(), edge_http::io::Error<T::Error>>
    where
        T: Read + Write,
    {
        debug!("setup_424_code_failed_dependency > Was called...");

        debug!("setup_424_code_failed_dependency > A dependency failed. Initialising 400...");
        match conn.initiate_response(
            424,
            Some("Failed Dependency"),
            &[
                ("Content-Type", "application/json"),
                ("Access-Control-Allow-Origin", "*")
            ],
        ).await {
            Ok(()) => {},
            Err(error) => {
                error!("setup_424_code_failed_dependency > Error while initializing the response: {}", error);
                return Err(error);
            }
        };
        trace!("setup_424_code_failed_dependency > Response was initialized.");

        debug!("setup_424_code_failed_dependency > Writing the json to the response...");
        match conn.write_all(description.as_bytes()).await {
            Ok(()) => {},
            Err(error) => {
                error!("setup_424_code_failed_dependency > Error while writing the response body: {}", error);
                return Err(error);
            }
        };
        trace!("setup_424_code_failed_dependency > Text was written. Request completed.");

        return Ok(());
    }
    // endregion

    // region: setup_474_element_not_found
    /// Setts the http code 474 on the connection
    /// 
    /// ## Parameters 
    /// - conn: The connection to write the code to
    async fn setup_474_element_not_found<T, const N: usize>(
        &self,
        conn: &mut Connection<'_, T, N>,
    ) -> Result<(), edge_http::io::Error<T::Error>>
    where
        T: Read + Write,
    {
        debug!("setup_474_element_not_found > Was called...");

        debug!("setup_474_element_not_found > Element not found. Initialising 474...");
        match conn.initiate_response(
            474,
            Some("Element Not Found"),
            &[
                ("Access-Control-Allow-Origin", "*")
            ],
        ).await {
            Ok(()) => {},
            Err(error) => {
                error!("setup_474_element_not_found > Error while initializing the response: {}", error);
                return Err(error);
            }
        };
        trace!("setup_474_element_not_found > Response was initialized.");

        return Ok(());
    }
    // endregion

    // region: setup_504_request_timeout
    /// Setts the http code 500 on the connection and log that
    /// a timeout happend
    /// 
    /// ## Parameters 
    /// - conn: The connection to write the code to
    async fn setup_500_request_timeout<T, const N: usize>(
        &self,
        conn: &mut Connection<'_, T, N>,
        method_type: &str,
        path: &str,
    ) -> Result<(), edge_http::io::Error<T::Error>>
    where
        T: Read + Write,
    {
        debug!("setup_500_request_timeout > Was called...");

        warn!("setup_500_request_timeout > Request \"{} {}\" timed out. Returning HTTP 504...", method_type, path);
        conn.initiate_response(
            504,
            Some("Gateway Timeout"),
            &[
                ("Content-Type", "text/plain; charset=utf-8"),
                ("Content-Length", "18"),
                ("Access-Control-Allow-Origin", "*")
            ],
        ).await?;
        conn.write_all(b"Request timed out\n").await?;
        trace!("setup_500_request_timeout > Timeout response was sent.");

        return Ok(());
    }
    // endregion

    // region: setup_500_general
    /// Setts the http code 500 on the connection
    /// 
    /// ## Parameters 
    /// - conn: The connection to write the code to
    async fn setup_500_general<T, const N: usize>(
        &self,
        conn: &mut Connection<'_, T, N>,
    ) -> Result<(), edge_http::io::Error<T::Error>>
    where
        T: Read + Write,
    {
        debug!("setup_500_general > Was called...");

        warn!("setup_500_general > Request unknown error. Returning HTTP 500...");
        conn.initiate_response(
            500,
            Some("Internal Server Error"),
            &[
                ("Content-Type", "text/plain; charset=utf-8"),
                ("Content-Length", "18"),
                ("Access-Control-Allow-Origin", "*")
            ],
        ).await?;
        conn.write_all(b"Internal Server Error\n").await?;
        trace!("setup_500_general > Response was sent.");

        return Ok(());
    }
    // endregion
}

impl<const ACTIVITY_COUNT: usize> Handler for HttpHandler<ACTIVITY_COUNT> {
    type Error<E>
        = edge_http::io::Error<E>
    where
        E: Debug;

    // region: handle
    async fn handle<T, const N: usize>(
        &self,
        _task_id: impl Display + Copy,
        conn: &mut Connection<'_, T, N>,
    ) -> Result<(), Self::Error<T::Error>>
    where
        T: Read + Write,
    {
        // Copy the routing information out of the borrowed headers.
        let (method, path) = {
            let headers = conn.headers()?;

            let method = headers.method;
            let path_without_query = headers.path
                .split_once('?')
                .map_or(headers.path, |(path, _)| path);

            let mut path: heapless::String<128> = heapless::String::new();
            path.push_str(path_without_query).unwrap();

            (method, path)
        };

        trace!("Received web request: {:?} {}", method, path);

        let future = with_timeout(
            Duration::from_secs(60),
            async {
                match (method, path.as_str()) {
                    (Method::Get, "/") => self.serve_static_content(
                        conn,
                        "text/html; charset=utf-8",
                        HTTP_INDEX_HTML
                    ).await,
                    (Method::Get, "/index.js") => self.serve_static_content(
                        conn,
                        "application/javascript; charset=utf-8",
                        HTTP_INDEX_JS
                    ).await,
                    (Method::Get, "/index.js.map") => self.serve_static_content(
                        conn,
                        "application/json; charset=utf-8",
                        HTTP_INDEX_JS_MAP
                    ).await,
                    (Method::Get, "/settings") => self.serve_static_content(
                        conn,
                        "text/html; charset=utf-8",
                        HTTP_SETTINGS_HTML
                    ).await,
                    (Method::Post, "/settings") => self.handle_post_settings(conn).await,
                    (Method::Get, "/success") => self.serve_static_content(
                        conn,
                        "text/html; charset=utf-8",
                        HTTP_SETTINGS_SAVE_SUCCESS_HTML
                    ).await,
                    (Method::Get, "/api/settings") => self.handle_api_get_settings(conn).await,
                    (Method::Put, "/api/settings") => self.handle_put_settings(conn).await,
                    (Method::Get, "/api/model3d") => self.handle_get_model3d(conn).await,
                    (Method::Put, "/api/model3d") => self.handle_put_model3d(conn).await,
                    (Method::Put, "/api/led-brightness") => self.handle_put_led_brightness(conn).await,
                    (Method::Get, "/api/fill-state") => self.handle_get_fillstate(conn).await,
                    (Method::Get, "/swagger") => self.serve_static_content(
                        conn,
                        "text/html; charset=utf-8",
                        HTTP_SWAGGER_HTML
                    ).await,
                    (Method::Get, "/openapi.json") => self.serve_static_content(
                        conn,
                        "application/json; charset=utf-8",
                        HTTP_OPENAPI_JSON
                    ).await,
                    (Method::Get, "/assets/base_style.css") => self.serve_static_content(
                        conn,
                        "text/css",
                        HTTP_BASE_STYLE_CSS
                    ).await,
                    (Method::Get, "/assets/cog_icon.svg") => self.serve_static_content(
                        conn,
                        "image/svg+xml",
                        HTTP_COG_ICON
                    ).await,
                    (Method::Get, "/favicon.ico") => self.serve_static_content(
                        conn,
                        "image/x-icon",
                        HTTP_FAV_ICON
                    ).await,
                    (Method::Get, "/assets/favicon.svg") => self.serve_static_content(
                        conn,
                        "image/svg+xml",
                        HTTP_FAV_SVG
                    ).await,
                    (Method::Get, "/manifest.webmanifest") => self.serve_static_content(
                        conn,
                        "application/manifest+json",
                        HTTP_WEBMANIFEST
                    ).await,
                    (Method::Get, "/api/datafull") => self.handle_get_api_data_full(conn).await,
                    (Method::Get, "/api/data") => self.handle_get_api_data(conn).await,
                    (Method::Get, "/api/file-system-stats") => self.handle_get_api_storage_info(conn).await,
                    _ => self.handle_not_found(conn).await,
                }
            }
        );

        let method_string = match method {
            Method::Get => "GET",
            Method::Put => "PUT",
            Method::Post => "POST",
            Method::Delete => "DELETE",
            Method::Patch => "PATCH",
            _ => "other"
        };

        let result = match future.await {
            Ok(value) => value,
            Err(_error) => self.setup_500_request_timeout(conn, method_string, &path).await
        };

        match self.led_state_manager.lock().await.add_activity(crate::modules::led_state_manager::Activity::WebRequest, Some(200)) {
            Ok(()) => (),
            Err(_error) => warn!("Error while adding activity to the led_state")
        }

        return result;
    }
    // endregion
}

/// Get the stats for the file system
fn get_fs_stat(
    fs: MutexGuard<'_, NoopRawMutex, Filesystem<LittleFsStorage<'static>>>
) -> Result<FileSystemStat, Error> {
    let total_bytes = STORAGE_BLOCK_SIZE * STORAGE_BLOCK_COUNT;
    let used_bytes = match fs.fs_size() {
        Ok(used_blocks) => used_blocks * STORAGE_BLOCK_SIZE,
        Err(error) => return Err(error)
    };

    return Ok(
        FileSystemStat {
            total_bytes: total_bytes,
            used_bytes: used_bytes,
            free_bytes: total_bytes - used_bytes
        }
    );
}

/// Stats from the file system
struct FileSystemStat {
    /// The total size of the filesytem
    pub total_bytes: u32,
    /// The used bytes of the filesystem
    pub used_bytes: u32,
    /// The free bytes on the filesystem
    pub free_bytes: u32
}

/// The settings from the application
pub struct Settings {
    main_mesh_name: String,
    lidar_camera_name: String,
    wifi_ssid: String,
    wifi_password: String,
}

impl<'text, 'raw> TryFrom<RawJsonValue<'text, 'raw>> for Settings {
    type Error = nojson::JsonParseError;

    fn try_from(value: RawJsonValue<'text, 'raw>) -> Result<Self, Self::Error> {
        return parse_settings_from_json(value);
    }
}

/// Parses the settings from json
/// 
/// ## Parameters
/// - value: The json to parse
fn parse_settings_from_json<'text, 'raw>(
    value: nojson::RawJsonValue<'text, 'raw>,
) -> Result<Settings, nojson::JsonParseError> {
    let main_mesh_name: &str = value.to_member("main_mesh_name")?.required()?.try_into()?;
    let lidar_camera_name: &str = value.to_member("lidar_camera_name")?.required()?.try_into()?;
    let wifi_ssid: &str = value.to_member("wifi_ssid")?.required()?.try_into()?;
    let wifi_password: &str = value.to_member("wifi_password")?.required()?.try_into()?;

    Ok(Settings {
        main_mesh_name: main_mesh_name.to_string(),
        lidar_camera_name: lidar_camera_name.to_string(),
        wifi_ssid: wifi_ssid.to_string(),
        wifi_password: wifi_password.to_string(),
    })
}

/// Parses the settings from the www-form
/// 
/// ## Parameters
/// - value: The json to parse
fn parse_settings_from_www_form(
    form: Form,
) -> Result<Settings, WwwFormParseError> {
    let mut main_mesh_name: Option<String> = None;
    let mut lidar_camera_name: Option<String> = None;
    let mut wifi_ssid: Option<String> = None;
    let mut wifi_password: Option<String> = None;

    for (key, value) in form {
        let mut key_string = heapless::String::<64>::new();
        let mut value_string = heapless::String::<128>::new();

        for byte in key {
            key_string.push(char::from(byte)).unwrap();
        }

        for byte in value {
            value_string.push(char::from(byte)).unwrap();
        }

        match key_string.as_str() {
            "main_mesh_name" => main_mesh_name = Some(value_string.to_string()),
            "lidar_camera_name" => lidar_camera_name = Some(value_string.to_string()),
            "wifi_ssid" => wifi_ssid = Some(value_string.to_string()),
            "wifi_password" => wifi_password = Some(value_string.to_string()),
            _ => {}
        }
    }

    Ok(Settings {
        main_mesh_name: main_mesh_name.unwrap_or_default(),
        lidar_camera_name: lidar_camera_name.unwrap_or_default(),
        wifi_ssid: wifi_ssid.unwrap_or_default(),
        wifi_password: wifi_password.unwrap_or_default(),
    })
}

fn get_query_param<'a>(query: &'a str, name: &str) -> Option<&'a str> {
    query.split('&').find_map(|parameter| {
        let (key, value) = parameter.split_once('=').unwrap_or((parameter, ""));

        if key == name {
            Some(value)
        } else {
            None
        }
    })
}

#[derive(Debug)]
pub enum JsonParseError {
    BodyTooLong,
    ReaderReadFailed,
    Utf8ConvertError { error: core::str::Utf8Error },
    JsonParseError { error: nojson::JsonParseError }
}

impl core::fmt::Display for JsonParseError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Utf8ConvertError { error: _ } => write!(f, "Utf8ConvertError"),
            Self::BodyTooLong => write!(f, "BodyTooLong"),
            Self::ReaderReadFailed => write!(f, "ReaderReadFailed"),
            Self::JsonParseError { error: _ } => write!(f, "JsonParseError")
        }
    }
}

#[derive(Debug)]
enum WwwFormParseError {
    BodyTooLong,
    ReaderReadFailed,
    Utf8ConvertError { error: core::str::Utf8Error },
    JsonParseError { error: nojson::JsonParseError }
}

/// Parses the json from the async reader into the target object
/// 
/// ## Parameters
/// - reader: The async reader to read from
/// - callback: The Function for parsing the RawJsonValue to the targetobject
async fn parse_json_from_reader<const BUFFER_SIZE: usize, R, TResult, B>(
    reader: &mut R,
    callback: B,
) -> Result<TResult, JsonParseError>
where
    R: Read,
    B: for<'text, 'raw> FnOnce(
        nojson::RawJsonValue<'text, 'raw>,
    ) -> Result<TResult, nojson::JsonParseError>,
{
    debug!("parse_json_from_reader > Was called...");

    let mut buffer = [0u8; BUFFER_SIZE];
    let mut len = 0;

    trace!("parse_json_from_reader > Reading the reader async...");
    while len < buffer.len() {
        let read_bytes = reader.read(&mut buffer[len..]).await
            .map_err(|_| JsonParseError::ReaderReadFailed)?;

        if read_bytes == 0 {
            break;
        }
        len += read_bytes;
    }
    trace!("parse_json_from_reader > Reading done.");

    if len == BUFFER_SIZE {
        let mut extra_byte = [0u8; 1];
        if reader.read(&mut extra_byte).await
            .map_err(|_| JsonParseError::ReaderReadFailed)? > 0
        {
            return Err(JsonParseError::BodyTooLong);
        }
    }

    trace!("parse_json_from_reader > Creating the string from the bytes...");
    let json_string = match core::str::from_utf8(&buffer[..len]) {
        Err(error) => {
            error!("handle_put_settings > Error while converting the body bytes to utf8 string: {:?}", error);
            return Err(JsonParseError::Utf8ConvertError { error });
        }
        Ok(string) => string
    };
    trace!("parse_json_from_reader > String created.");

    trace!("parse_json_from_reader > Parsing the string into raw json...");
    let raw = match nojson::RawJson::parse(json_string) {
        Ok(value) => value,
        Err(error) => {
            error!("handle_put_settings > Error while parsing the json: {:?}", error);
            return Err(JsonParseError::JsonParseError { error });
        }
    };
    trace!("parse_json_from_reader > String was parsed to json.");

    trace!("parse_json_from_reader > Parsing the raw json to the traget object...");
    let parsed_object = match callback(raw.value()) {
        Ok(value) => value,
        Err(error) => {
            error!("handle_put_settings > Error while parsing the json: {:?}", error);
            return Err(JsonParseError::JsonParseError { error });
        }
    };
    trace!("parse_json_from_reader > Parsing to the target object done.");

    return Ok(parsed_object);
}

/// Parses the www-form-urlencoded from the async reader into the target object
/// 
/// ## Parameters
/// - reader: The async reader to read from
/// - callback: The Function for parsing the www-form-urlencoded to the targetobject
async fn parse_www_form_urlencoded_from_reader<const BUFFER_SIZE: usize, R, TResult, B>(
    reader: &mut R,
    callback: B,
) -> Result<TResult, WwwFormParseError>
where
    R: Read,
    B: FnOnce(
        Form,
    ) -> Result<TResult, WwwFormParseError>,
{
    debug!("parse_www__form_urlencoded_from_reader > Was called...");

    let mut buffer = [0u8; BUFFER_SIZE];
    let mut len = 0;

    trace!("parse_www__form_urlencoded_from_reader > Reading the reader async...");
    while len < buffer.len() {
        let read_bytes = reader.read(&mut buffer[len..]).await
            .map_err(|_| WwwFormParseError::ReaderReadFailed)?;

        if read_bytes == 0 {
            break;
        }
        len += read_bytes;
    }
    trace!("parse_www__form_urlencoded_from_reader > Reading done.");

    if len == BUFFER_SIZE {
        let mut extra_byte = [0u8; 1];
        if reader.read(&mut extra_byte).await
            .map_err(|_| WwwFormParseError::ReaderReadFailed)? > 0
        {
            return Err(WwwFormParseError::BodyTooLong);
        }
    }

    trace!("parse_www__form_urlencoded_from_reader > Creating the string from the bytes...");
    let body_string = match core::str::from_utf8(&buffer[..len]) {
        Err(error) => {
            error!("parse_www__form_urlencoded_from_reader > Error while converting the body bytes to utf8 string: {:?}", error);
            return Err(WwwFormParseError::Utf8ConvertError { error });
        }
        Ok(string) => string
    };
    trace!("parse_www__form_urlencoded_from_reader > String created.");

    trace!("parse_www__form_urlencoded_from_reader > Parsing the from in the body...");
    let parsed_object = match callback(Form::new(body_string)) {
        Ok(value) => value,
        Err(error) => return Err(error)
    };
    trace!("parse_www__form_urlencoded_from_reader > Body was parsed.");

    return Ok(parsed_object);
}

enum SaveSettingsError<T>
where
    T: Read + Write
{
    ContentTypeWrong {
        expected_type: heapless::String<32>,
        acutal_type: heapless::String<32>
    },
    ContentCapacityError { error: CapacityError },
    HttpError { error: edge_http::io::Error<T::Error> },
    BodyTooLong { max_length: usize },
    JsonParseError { error: JsonParseError },
    OpenFileError { error: littlefs_rust::Error },
    WriteFileError { error: littlefs_rust::Error }
}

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

pub fn create_mesh_from_glb<const V: usize, const T: usize>(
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

pub fn create_mesh_from_lidar<const V: usize, const T: usize>(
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
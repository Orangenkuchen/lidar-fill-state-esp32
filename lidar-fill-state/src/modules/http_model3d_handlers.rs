use edge_http::io::server::Connection;
use log::{debug, error, info, trace};
use embedded_io_async::{Read, Write};
use esp_println as _;
use embassy_sync::{blocking_mutex::raw::NoopRawMutex, mutex::Mutex};
use core::fmt::Write as CoreFmtWrite;
use crate::modules::{
    file_manager::FileManager, http_handler::{
        ETagType,
        HTTP_CONNECTION_BUFFER_SIZE,
        Respond304OrCreateETagResult,
        answer_client_304_if_not_modified_or_crate_etag,
        setup_474_element_not_found,
        setup_500_code_on_connection,
        setup_500_general
    }
};
use littlefs_rust::Error;

/// The Path of the 3D-Model in the filesystem
const GLB_FILE_PATH: &str = "Model.glb";

// region: handle_get_model3d
/// Get the active 3D-Model file.
/// 
/// ## Return codes
/// - 200: The file was found and returned
/// - 404: The file was not found
pub async fn handle_get_model3d<T, const N: usize>(
    file_manager: &'static Mutex<
        NoopRawMutex,
        FileManager,
    >,
    conn: &mut Connection<'_, T, N>,
) -> Result<(), edge_http::io::Error<T::Error>>
where
    T: Read + Write,
{
    info!("handle_get_model3d > Was called...");

    debug!("handle_get_model3d > Waiting for the file system lock...");
    let filemanager = file_manager.lock().await;
    trace!("handle_get_model3d > File system lock was aquired.");

    debug!("handle_get_model3d > Getting the size of the 3d-model...");
    let size = match filemanager.get_3dmodel_size::<HTTP_CONNECTION_BUFFER_SIZE>().await {
        Ok(size) => size,
        Err(error) => {
            match error {
                Error::NoEntry => {
                    info!("handle_get_model3d > Model not found in the file system. Returing 404...");
                    return setup_474_element_not_found(conn).await;
                }
                _ => {
                    error!("handle_get_model3d > Error while getting the file size: {}", error);
                    return setup_500_code_on_connection(conn, None).await;
                }
            }
        }
    };
    trace!("handle_get_model3d > File size was received ({}).", size);

    debug!("handle_get_model3d > Checking for \"If-None-Match\" Header...");
    let mut content_length = heapless::String::<10>::new();
    write!(content_length, "{}", size).unwrap();

    let etag = match answer_client_304_if_not_modified_or_crate_etag(conn, content_length.as_str(), ETagType::Weak).await {
        Ok(result) => match result {
            Respond304OrCreateETagResult::Responded304 => return Ok(()),
            Respond304OrCreateETagResult::CreatedEtag { etag } => etag
        },
        Err(error) => {
            error!("Error while trying to check \"If-Not-Modified\": {}", error);
            return setup_500_general(conn).await
        }
    };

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
                    return setup_500_code_on_connection(conn, None).await;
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
pub async fn handle_put_model3d<T, const N: usize>(
    file_manager: &'static Mutex<
        NoopRawMutex,
        FileManager,
    >,
    conn: &mut Connection<'_, T, N>,
) -> Result<(), edge_http::io::Error<T::Error>>
where
    T: Read + Write,
{
    info!("handle_put_model3d > Was called...");

    debug!("handle_get_model3d > Waiting for the file system lock...");
    let filemanager = file_manager.lock().await;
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

            return setup_500_code_on_connection(conn, None).await;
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

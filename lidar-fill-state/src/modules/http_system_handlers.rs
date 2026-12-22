use edge_http::io::server::Connection;
use log::{debug, error, info, trace};
use embedded_io_async::{Read, Write};
use esp_println as _;
use littlefs_rust::{
    Error, Filesystem
};
use embassy_sync::{
    blocking_mutex::raw::NoopRawMutex, mutex::{Mutex, MutexGuard}
};
use core::fmt::Write as CoreFmtWrite;
use crate::modules::{http_handler::{LidarJsonResponseBuffer, setup_500_code_on_connection}, little_fs_storage::LittleFsStorage};

/// The size of a storage block
const STORAGE_BLOCK_SIZE: u32 = 4 * 1_024; // TODO: Mit main.rs const verbinden
/// The amount of blocks in the storage
const STORAGE_BLOCK_COUNT: u32 = 528; // TODO: Mit main.rs const verbinden

// region: handle_get_api_storage_info
/// Get the stats of the storage of the esp32
/// 
/// ## Return codes
/// - 200: Returns the stats of the file system
pub async fn handle_get_api_storage_info<T, const N: usize>(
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
    info!("handle_get_api_storage_info > Was called...");

    debug!("handle_get_api_storage_info > Waiting for a lock on the file system...");
    let fs = filesystem.lock().await;
    trace!("handle_get_api_storage_info > Filesystem lock was aquired.");

    debug!("handle_get_api_storage_info > Calling get_fs_stat...");
    let file_system_stat = match get_fs_stat(fs) {
        Ok(stat) => stat,
        Err(error) => {
            error!("handle_get_api_storage_info > Error while getting the fs stats: {:?}.", error);
            return setup_500_code_on_connection(conn, None).await;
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

    let mut response = json_response_buffer.lock().await;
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
pub struct FileSystemStat {
    /// The total size of the filesytem
    pub total_bytes: u32,
    /// The used bytes of the filesystem
    pub used_bytes: u32,
    /// The free bytes on the filesystem
    pub free_bytes: u32
}
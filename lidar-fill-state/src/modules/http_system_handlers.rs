use alloc::format;
use edge_http::io::server::Connection;
use embassy_time::Timer;
use esp_radio::wifi::{AuthenticationMethod, WifiError};
use log::{debug, error, info, trace, warn};
use embedded_io_async::{Read, Write};
use esp_println as _;
use littlefs_rust::{
    Error, Filesystem
};
use embassy_sync::{
    blocking_mutex::raw::NoopRawMutex, mutex::{Mutex, MutexGuard}
};
use core::fmt::Write as CoreFmtWrite;
use crate::{WIFI_SCAN_REQUEST, WIFI_SCAN_RESULTS, modules::{
    http_handler::{
        LidarJsonResponseBuffer,
        setup_500_code_on_connection
    }, 
    little_fs_storage::LittleFsStorage
}};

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

// region: handle_get_api_storage_info
/// Get a liste of the the wifis that are visible
/// 
/// ## Return codes
/// - 200: Returns the list of visible wifis
pub async fn hande_get_visible_wifis<T, const N: usize>(
    json_response_buffer: &'static LidarJsonResponseBuffer,
    conn: &mut Connection<'_, T, N>,
) -> Result<(), edge_http::io::Error<T::Error>>
where
    T: Read + Write,
{
    info!("hande_get_visible_wifis > Was called...");

    debug!("hande_get_visible_wifis > Getting the visible wifis...");
    WIFI_SCAN_REQUEST.signal(());

    // Wait for scan results
    let mut results = WIFI_SCAN_RESULTS.lock().await;

    // Wait until results are available
    while results.is_none() {
        drop(results);
        Timer::after_millis(50).await;
        results = WIFI_SCAN_RESULTS.lock().await;
    }

    let wifis = results.take().unwrap();
    trace!("hande_get_visible_wifis > Wifis received.");

    debug!("hande_get_visible_wifis > Parsing the json for the response...");
    let json = nojson::json(|f| {
        f.array(|f| {
            for wifi_info in &wifis {
                f.element(nojson::json(|f| {
                    f.object(|f| {
                        f.member("ssid", format!("{:?}", wifi_info.ssid))?;
                        f.member("bssid", wifi_info.bssid)?;
                        f.member("signal_strength", wifi_info.signal_strength)?;
                        f.member("channel", wifi_info.channel)?;
                        f.member(
                            "secondary_channel",
                            format!("{:?}", wifi_info.secondary_channel),
                        )?;
                        f.member("auth_method", authenticationmethod_to_str(wifi_info.auth_method))?;

                        Ok(())
                    })
                }))?;
            }

            Ok(())
        })
    });
    trace!("hande_get_visible_wifis > Json parse is complete.");

    debug!("hande_get_visible_wifis > Initialising the response...");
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
            error!("hande_get_visible_wifis > Error while initializing the response: {}", error);
            return Err(error);
        }
    };
    trace!("hande_get_visible_wifis > Response was initialized.");

    let mut response = json_response_buffer.lock().await;
    response.clear();
    write!(response, "{}", json).unwrap();

    debug!("hande_get_visible_wifis > Writing the json to the response...");
    match conn.write_all(response.as_bytes()).await {
        Ok(()) => {},
        Err(error) => {
            error!("hande_get_visible_wifis > Error while writing the response body: {}", error);
            return Err(error);
        }
    };
    trace!("hande_get_visible_wifis > Json was written. Request completed.");

    return Ok(())
}
// endregion

// region: handle_get_system_mode
/// Gets the current mode of the system
/// 
/// ## Return codes
/// - 200: The sytem mode was retruned
pub async fn handle_get_system_mode<T, const N: usize>(
    in_access_mode: bool,
    json_response_buffer: &'static LidarJsonResponseBuffer,
    conn: &mut Connection<'_, T, N>,
) -> Result<(), edge_http::io::Error<T::Error>>
where
    T: Read + Write,
{
    info!("handle_get_system_mode > Was called...");

    debug!("handle_get_system_mode > Initialising the response...");
    match conn.initiate_response(
        200,
        Some("OK"),
        &[
            ("Content-Type", "plain/text"),
            ("Access-Control-Allow-Origin", "*")
        ],
    ).await {
        Ok(()) => {},
        Err(error) => {
            error!("handle_get_system_mode > Error while initializing the response: {}", error);
            return Err(error);
        }
    };
    trace!("handle_get_system_mode > Response was initialized.");

    debug!("handle_get_system_mode > Writing the json to the response...");
    let mut response = json_response_buffer.lock().await;
    response.clear();
    if in_access_mode {
        write!(response, "{}", "AcessPointMode").unwrap();
    }
    else {
        write!(response, "{}", "Normal").unwrap();
    }
    match conn.write_all(response.as_bytes()).await {
        Ok(()) => {},
        Err(error) => {
            error!("handle_get_system_mode > Error while writing the response body: {}", error);
            return Err(error);
        }
    };
    trace!("handle_get_system_mode > Text was written. Request completed.");

    return Ok(());
}
// endregion

// region: handle_put_restart_system
/// Restart the sytem
/// 
/// ## Return codes
/// - 204: The system will restart shortly
pub async fn handle_put_restart_system<T, const N: usize>(
    conn: &mut Connection<'_, T, N>,
) -> Result<(), edge_http::io::Error<T::Error>>
where
    T: Read + Write,
{
    info!("handle_put_restart_system > Was called...");

    debug!("handle_put_restart_system > Initialising the response...");
    match conn.initiate_response(
        204,
        Some("No Content"),
        &[
            ("Content-Type", "plain/text"),
            ("Access-Control-Allow-Origin", "*")
        ],
    ).await {
        Ok(()) => {},
        Err(error) => {
            error!("handle_put_restart_system > Error while initializing the response: {}", error);
            return Err(error);
        }
    };
    trace!("handle_put_restart_system > Response was initialized.");
    trace!("handle_put_restart_system > No body. Request completed.");

    esp_hal::system::software_reset();
}
// endregion

// region: get_fs_stat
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
// endregion

// region: authenticationmethod_to_str
/// Converts the authenticationMethod to a string
fn authenticationmethod_to_str(authentication_method: Option<AuthenticationMethod>) -> &'static str {
    match authentication_method {
        None => "No_Authentication",
        Some(value) => match value {
            AuthenticationMethod::None => "None",
            AuthenticationMethod::Dpp => "Dpp",
            AuthenticationMethod::Owe => "Owe",
            AuthenticationMethod::WapiPersonal => "WapiPersonal",
            AuthenticationMethod::Wep => "Wep",
            AuthenticationMethod::Wpa => "Wpa",
            AuthenticationMethod::Wpa2Enterprise => "Wpa2Enterprise",
            AuthenticationMethod::Wpa2Personal => "Wpa2Personal",
            AuthenticationMethod::Wpa2Wpa3Enterprise => "Wpa2Wpa3Enterprise",
            AuthenticationMethod::Wpa2Wpa3Personal => "Wpa2Wpa3Personal",
            AuthenticationMethod::Wpa3EntSuiteB192Bit => "Wpa3EntSuiteB192Bit",
            AuthenticationMethod::Wpa3ExtPsk => "Wpa3ExtPsk",
            AuthenticationMethod::Wpa3ExtPskMixed => "Wpa3ExtPskMixed",
            AuthenticationMethod::WpaEnterprise => "WpaEnterprise",
            AuthenticationMethod::WpaWpa2Personal => "WpaWpa2Personal",
            _ => "Unknown"
        }
    }
}
// endregion

// region: setup_500_wifi
/// Setts the http code 500 on the connection
/// 
/// ## Parameters 
/// - conn: The connection to write the code to
pub async fn setup_500_wifi<T, const N: usize>(
    conn: &mut Connection<'_, T, N>,
    json_response_buffer: &'static LidarJsonResponseBuffer,
    error: esp_radio::wifi::WifiError
) -> Result<(), edge_http::io::Error<T::Error>>
where
    T: Read + Write,
{
    debug!("setup_500_wifi > Was called...");

    warn!("setup_500_wifi > Request unknown error. Returning HTTP 500...");
    conn.initiate_response(
        500,
        Some("Internal Server Error"),
        &[
            ("Content-Type", "text/plain; charset=utf-8"),
            ("Content-Length", "18"),
            ("Access-Control-Allow-Origin", "*")
        ],
    ).await?;

    let error_string = match error {
        WifiError::InvalidArguments => "InvalidArguments",
        WifiError::InvalidSsid => "InvalidSsid",
        WifiError::InvalidPassword => "InvalidPassword",
        WifiError::NotConnected => "NotConnected",
        WifiError::Other => "Other",
        WifiError::OutOfMemory => "OutOfMemory",
        WifiError::Unsupported => "Unsupported",
        _ => "Unknown"
    };

    let mut response = json_response_buffer.lock().await;
    response.clear();
    write!(response, "Internal Server Error: {}", error_string).unwrap();

    conn.write_all(response.as_bytes()).await?;
    trace!("setup_500_wifi > Response was sent.");

    return Ok(());
}
// endregion


/// Stats from the file system
pub struct FileSystemStat {
    /// The total size of the filesytem
    pub total_bytes: u32,
    /// The used bytes of the filesystem
    pub used_bytes: u32,
    /// The free bytes on the filesystem
    pub free_bytes: u32
}
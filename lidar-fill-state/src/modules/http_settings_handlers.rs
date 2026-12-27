use alloc::{string::{
        String,
        ToString
    }, vec};
use heapless::CapacityError;
use log::{error, info, debug, trace};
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
    Error,
    Filesystem, 
    OpenFlags
};
use nojson::{DisplayJson, RawJson, RawJsonValue};
use crate::modules::{
    html_form::Form, http_handler::{
        HTTP_JSON_REQUEST_MAX_SIZE,
        JsonParseError,
        LidarJsonResponseBuffer,
        WwwFormParseError,
        parse_json_from_reader,
        parse_www_form_urlencoded_from_reader,
        setup_400_code_body_too_long,
        setup_400_code_json_inavalid,
        setup_400_code_wrong_content_type,
        setup_500_code_on_connection,
        setup_500_general
    }, little_fs_storage::LittleFsStorage, 
};
use core::fmt::{Display, Write as CoreFmtWrite};
use embassy_sync::{
    blocking_mutex::raw::NoopRawMutex,
    mutex::Mutex
};

/// The Path of the Settings-File in the filesystem
const SETTINGS_JSON_FILE_PATH: &str = "Settings.json";

// region: handle_post_settings
/// Saves the Settings in the file system
/// 
/// ## Return codes
/// - 200: The Settings was saved
pub async fn handle_post_settings<T, const N: usize>(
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
    info!("handle_post_settings > Was called...");

    debug!("handle_post_settings > calling save_settings_from_connection");
    match save_settings_from_connection(filesystem, conn).await {
        Ok(()) => {},
        Err(error) => return handle_save_settings_error(json_response_buffer, conn, error).await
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

// region: handle_api_get_settings
/// Get the settings
/// 
/// ## Return codes
/// - 200: The settings were received
/// - 404: Settings not found
pub async fn handle_api_get_settings<T, const N: usize>(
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
    info!("handle_api_get_settings > Was called...");

    debug!("handle_api_get_settings > Loading the settings from the flash...");
    let mut settings = match load_settings_from_flash(filesystem).await {
        Ok(value) => value,
        Err(_error) => return setup_500_general(conn).await
    };
    trace!("handle_api_get_settings > Settings loaded.");

    debug!("handle_api_get_settings > Clearing the wifi password because it shouldn't leave the device...");
    settings.wifi_password = alloc::string::String::new();
    trace!("handle_api_get_settings > Password cleared.");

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
    
    debug!("handle_api_get_settings > ...");
    let json = match parse_settings_to_json(settings) {
        Ok(value) => value,
        Err(_) => return setup_500_general(conn).await
    };
    trace!("handle_api_get_settings > File was loaded. Request completed.");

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

// region: handle_put_settings
/// Saves the settings in the fs
/// 
/// ## Return codes
/// - 204: The settings were saved
/// - 400: The Request-Parametrs were invalid
pub async fn handle_put_settings<T, const N: usize>(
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
    info!("handle_put_settings > Was called...");

    debug!("handle_put_settings > calling save_settings_from_connection");
    match save_settings_from_connection(filesystem, conn).await {
        Ok(()) => {},
        Err(error) => return handle_save_settings_error(json_response_buffer, conn, error).await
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

// region: save_settings_from_connection
/// Saves the settings json from the connection in the fs
async fn save_settings_from_connection<T, const N: usize>(
    filesystem: &'static Mutex<
        NoopRawMutex,
        Filesystem<LittleFsStorage<'static>>,
    >,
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
            f.member("wifi_auth_type", settings.wifi_auth_type.as_str())?;
            f.member("max_percentage_of_container_to_consider_full", settings.max_percentage_of_container_to_consider_full)?;
            f.member("weight_of_cubic_meter_of_material_in_kg", settings.weight_of_cubic_meter_of_material_in_kg)?;
            f.member("content_mesh_material_name", settings.content_mesh_material_name.as_str())?;

            Ok(())
        })
    });
    trace!("save_settings_from_connection > Parsing to json done.");

    debug!("save_settings_from_connection > Waiting for a lock on the file system...");
    let fs = filesystem.lock().await;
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
    json_response_buffer: &'static LidarJsonResponseBuffer,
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
            return setup_500_code_on_connection(conn, None).await;
        },
        SaveSettingsError::ContentTypeWrong { expected_type, acutal_type } => {
            error!(
                "handle_put_settings > Error while saving the settings. The received Content-Type was unexpeted (actual: {}; received: {}). Sending 400 back...",
                acutal_type,
                expected_type
            );
            return setup_400_code_wrong_content_type(
                conn,
                json_response_buffer,
                expected_type.as_str(),
                Some(acutal_type.as_str())
            ).await;
        },
        SaveSettingsError::BodyTooLong { max_length } => {
            error!(
                "handle_put_settings > Error while saving the settings. The received body was longer than the max length ({}). Sending 400 back...",
                max_length
            );
            return setup_400_code_body_too_long(
                json_response_buffer,
                conn, 
                HTTP_JSON_REQUEST_MAX_SIZE
            ).await;
        },
        SaveSettingsError::JsonParseError { error } => match error {
            JsonParseError::BodyTooLong => {
                error!("handle_put_settings > Error while parsing the json to save (BodyTooLong).");
                return setup_400_code_json_inavalid(json_response_buffer, conn).await;
            },
            JsonParseError::ReaderReadFailed => {
                error!("handle_put_settings > Error while parsing the json to save (ReaderReadFailed).");
                return setup_500_code_on_connection(conn, None).await;
            },
            JsonParseError::Utf8ConvertError { error } => {
                error!("handle_put_settings > Error while parsing the json to save (Utf8ConvertError).{}", error);
                return setup_500_code_on_connection(conn, None).await;
            },
            JsonParseError::JsonParseError { error } => {
                error!("handle_put_settings > Error while parsing the json to save (JsonParseError): {}", error);
                return setup_500_code_on_connection(conn, None).await;
            }
        },
        SaveSettingsError::OpenFileError { error } => {
            error!("handle_put_settings > Error while opening the file to save the settings to: {}", error);
            return setup_500_code_on_connection(conn, None).await;
        },
        SaveSettingsError::WriteFileError { error } => {
            error!("handle_put_settings > Error while writing the settings to the file: {}", error);
            return setup_500_code_on_connection(conn, None).await;
        }
    }
}
// endregion

/// The settings from the application
pub struct Settings {
    pub main_mesh_name: String,
    pub lidar_camera_name: String,
    pub wifi_ssid: String,
    pub wifi_password: String,
    pub wifi_auth_type: String,
    pub max_percentage_of_container_to_consider_full: f64,
    pub weight_of_cubic_meter_of_material_in_kg: f64,
    pub content_mesh_material_name: String
}

impl<'text, 'raw> TryFrom<RawJsonValue<'text, 'raw>> for Settings {
    type Error = nojson::JsonParseError;

    fn try_from(value: RawJsonValue<'text, 'raw>) -> Result<Self, Self::Error> {
        return parse_settings_from_json(value);
    }
}

// region: parse_settings_from_json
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
    let wifi_auth_type: &str = value.to_member("wifi_auth_type")?.required()?.try_into()?;
    let max_percentage_of_container_to_consider_full: f64 = value.to_member("max_percentage_of_container_to_consider_full")?.required()?.try_into()?;
    let weight_of_cubic_meter_of_material_in_kg: f64 = value.to_member("weight_of_cubic_meter_of_material_in_kg")?.required()?.try_into()?;
    let content_mesh_material_name: &str = value.to_member("content_mesh_material_name")?.required()?.try_into()?;

    Ok(Settings {
        main_mesh_name: main_mesh_name.to_string(),
        lidar_camera_name: lidar_camera_name.to_string(),
        wifi_ssid: wifi_ssid.to_string(),
        wifi_password: wifi_password.to_string(),
        wifi_auth_type: wifi_auth_type.to_string(),
        max_percentage_of_container_to_consider_full: max_percentage_of_container_to_consider_full,
        weight_of_cubic_meter_of_material_in_kg: weight_of_cubic_meter_of_material_in_kg,
        content_mesh_material_name: content_mesh_material_name.to_string()
    })
}
// endregion

// region: parse_settings_to_json
/// Parses the settings to json
fn parse_settings_to_json(
    settings: Settings,
) -> Result<impl DisplayJson + Display, core::fmt::Error> {
    Ok(nojson::json(move |f| {
        f.object(|f| {
            f.member("main_mesh_name", &settings.main_mesh_name)?;
            f.member("lidar_camera_name", &settings.lidar_camera_name)?;
            f.member("wifi_ssid", &settings.wifi_ssid)?;
            f.member("wifi_password", &settings.wifi_password)?;
            f.member("wifi_auth_type", &settings.wifi_auth_type)?;
            f.member("max_percentage_of_container_to_consider_full", &settings.max_percentage_of_container_to_consider_full)?;
            f.member("weight_of_cubic_meter_of_material_in_kg", &settings.weight_of_cubic_meter_of_material_in_kg)?;
            f.member("content_mesh_material_name", &settings.content_mesh_material_name)?;
            Ok(())
        })
    }))
}
// endregion

// region: parse_settings_from_www_form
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
    let mut wifi_auth_type: Option<String> = None;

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
            "wifi_auth_type" => wifi_auth_type = Some(value_string.to_string()),
            _ => {}
        }
    }

    Ok(Settings {
        main_mesh_name: main_mesh_name.unwrap_or_default(),
        lidar_camera_name: lidar_camera_name.unwrap_or_default(),
        wifi_ssid: wifi_ssid.unwrap_or_default(),
        wifi_password: wifi_password.unwrap_or_default(),
        wifi_auth_type: wifi_auth_type.unwrap_or_default(),
        content_mesh_material_name: alloc::string::String::new(),
        max_percentage_of_container_to_consider_full: 0.0,
        weight_of_cubic_meter_of_material_in_kg: 0.0
    })
}
// endregion

// region: load_settings_from_flash
/// Loads the Settings form the flash storage
/// 
/// ## Returns
/// Returns the flash settings from the flash storage
pub async fn load_settings_from_flash(
    filesystem: &'static Mutex<
        NoopRawMutex,
        Filesystem<LittleFsStorage<'static>>,
    >
) -> Result<Settings, SettingsError> {
    debug!("load_settings_from_flash > Waiting for a lock on the file system...");
    let fs = filesystem.lock().await;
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

#[derive(Debug)]
pub enum SettingsError {
    IoError { error: Error },
    JsonParseError { error: JsonParseError },
    InvalidJsonError
}
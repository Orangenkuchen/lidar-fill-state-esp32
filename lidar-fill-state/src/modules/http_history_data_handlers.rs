use fasttime::{Date, DateTime, OffsetDateTime, Time, UtcOffset};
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
    Error, Filesystem, OpenFlags
};
use crate::modules::{
    http_handler::{
        LidarJsonResponseBuffer, get_query_param, parse_datetime, setup_204_no_content_code, setup_400_code_general, setup_500_general, 
    }, little_fs_storage::LittleFsStorage, 
};
use core::fmt::Write as CoreFmtWrite;
use embassy_sync::{
    blocking_mutex::raw::NoopRawMutex,
    mutex::Mutex
};

/// The path of the history data folder
const HISTORY_DATA_FOLDER_PATH: &str = "/history-data";

/// The header of the history data file
const HISTORY_DATA_HEADER: &'static [u8] = include_bytes!("./history_data_file_header.header");

// region: handle_get_history_data
/// Returns the historical data from the storage within the timespan
/// 
/// ## Returns codes
/// - 200: The reading was successfully received
pub async fn handle_get_history_data<T, const N: usize>(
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
    info!("handle_get_history_data > Was called...");

    let headers = conn.headers()?;
    let url_path = headers.path;

    let (_route, query) = url_path.split_once('?').unwrap_or((url_path, ""));

    let min_date = OffsetDateTime {
        utc: DateTime {
            date: Date { year: 0, month: 1, day: 1 },
            time: Time { hour: 0, minute: 0, second: 0, nanosecond: 0 }
        },
        offset: UtcOffset::from_seconds(0).unwrap()
    };
    let max_date = OffsetDateTime {
        utc: DateTime {
            date: Date { year: 3000, month: 1, day: 1 },
            time: Time { hour: 0, minute: 0, second: 0, nanosecond: 0 }
        },
        offset: UtcOffset::from_seconds(0).unwrap()
    };

    let from = match get_query_param(query, "from") {
        None => min_date,
        Some(value) => match parse_datetime(value.as_str()) {
            None => min_date,
            Some(value) => value
        }
    };
    let till = match get_query_param(query, "till") {
        None => max_date,
        Some(value) => match parse_datetime(value.as_str()) {
            None => max_date,
            Some(value) => value
        }
    };

    debug!("handle_get_history_data > Getting the data between {} and {}...", from , till);

    let mut first_element = true;

    debug!("handle_get_history_data > Initialising the response...");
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
            error!("handle_get_history_data > Error while initializing the response: {}", error);
            return Err(error);
        }
    };
    trace!("handle_get_history_data > Response was initialized.");

    debug!("handle_get_history_data > Geting the lock for the filesystem...");
    let filesystem = filesystem.lock().await;
    trace!("handle_get_history_data > Lock received.");

    debug!("handle_get_history_data > Writing the start of the array to the response...");
    match conn.write_all(b"[").await {
        Ok(()) => {},
        Err(error) => {
            error!("handle_post_settings > Error while writing the start of the array: {}", error);
            return Err(error);
        }
    };
    trace!("handle_get_history_data > Start of array was written.");

    let files_in_folder = match filesystem.list_dir(HISTORY_DATA_FOLDER_PATH) {
        Ok(value) => value,
        Err(error) => {
            info!("The files in \"{}\" coulnd't be listed (Error: {}). Assuming there are no files in the folder.", HISTORY_DATA_FOLDER_PATH, error);

            alloc::vec::Vec::new()
        }
    };

    /// The size of the data line:
    /// - 8 bytes date - timestamp
    /// - 2 bytes f16 - content volume in m³
    /// - 2 bytes f16 - sensor temperature in °C
    /// - 2 bytes f16 - content fill distance to the floor in m
    /// - 2 bytes f16 - content fill distance to the ceiling in m
    const LINE_SIZE: usize = 16;
    let mut buffer = [0u8; LINE_SIZE];
    for file in files_in_folder {
        if file.file_type != littlefs_rust::FileType::File {
            debug!("handle_get_history_data > Skipping \"{}\" because it isn't a file...", file.name);
            continue;
        }
        
        let file_name_date = match get_date_from_history_data_file(&file.name) {
            Some(value) => value,
            None => {
                debug!("handle_get_history_data > Skipping \"{}\" because the file name doesn't have the expected format...", file.name);
                continue;
            }
        };

        if file_name_date.year < from.utc.date.year ||
            file_name_date.year > till.utc.date.year ||
            (file_name_date.year == from.utc.date.year && file_name_date.month < from.utc.date.month) ||
            (file_name_date.year == till.utc.date.year && file_name_date.month > till.utc.date.month) {
            debug!("handle_get_history_data > Skipping the hole file \"{}\" because it's outside of the time range...", file.name);
            continue;
        }

        let mut path = heapless::String::<256>::new();
        use core::fmt::Write;

        match write!(&mut path, "{}/{}", HISTORY_DATA_FOLDER_PATH, file.name) {
            Ok(()) => (),
            Err(error) => {
                error!(
                    "Error while forming the path for file (folder-path: {}; file-name: {}; skipping it): {}", HISTORY_DATA_FOLDER_PATH,
                    file.name,
                    error
                );

                continue;
            }
        }

        debug!("handle_get_history_data > Opening the file \"{}\" for reading...", file.name);
        let mut file = match filesystem.open(&path, OpenFlags::READ) {
            Ok(value) => value,
            Err(error) => {
                error!(
                    "Error while opening the file \"{}\" (skipping it): {}",
                    path,
                    error
                );

                continue;
            }
        };
        trace!("handle_get_history_data > File opened.");

        debug!("handle_get_history_data > Skipping of the file header...");
        match skip_over_history_file_header(&mut file) {
            Ok(()) => (),
            Err(error) => {
                error!(
                    "Error while skipping the header of the file \"{}\" (skipping it): {}",
                    path,
                    error
                );

                continue;
            }
        };
        trace!("handle_get_history_data > File header skipped.");

        loop
        {
            let read_bytes = match file.read(&mut buffer) {
                Ok(value) => value,
                Err(error) => {
                    error!(
                        "Error while reading bytes the file \"{}\" (skipping it): {}",
                        path,
                        error
                    );

                    continue;
                }
            };

            if read_bytes != LINE_SIZE as u32 {
                warn!(
                    "handle_get_history_data > Could only read {} instead of {} bytes. Assuming its not a full line and skipping the rest of the file...",
                    read_bytes,
                    LINE_SIZE
                );
                break;
            }

            let timestamp_bytes: [u8; 8] = buffer[..8].try_into().unwrap();
            let volume_bytes: [u8; 2] = buffer[8..10].try_into().unwrap();
            let distance_to_floor_bytes: [u8; 2] = buffer[10..12].try_into().unwrap();
            let distance_to_ceiling_bytes: [u8; 2] = buffer[12..14].try_into().unwrap();
            let sensor_temperature_celcius_bytes: [u8; 2] = buffer[14..16].try_into().unwrap();

            let timestamp = match from_timestamp(i64::from_le_bytes(timestamp_bytes)) {
                Ok(value) => value,
                Err(error) => {
                    match error {
                        fasttime::DateError::InvalidDate => 
                            error!("handle_get_history_data > Error while parsing the timestamp bytes into a date (skipping it): InvalidDate"),
                        fasttime::DateError::OutOfRange => 
                            error!("handle_get_history_data > Error while parsing the timestamp bytes into a date (skipping it): OutOfRange")
                    }
                    continue;
                }
            };

            if timestamp < from || timestamp > till {
                continue;
            }

            let json = nojson::json(|f| {
                f.object(|f| {
                    f.member("timestamp", parse_offsettimestamp_to_json_date_string(timestamp).as_str())?;
                    f.member("volume_m3", half::f16::from_le_bytes(volume_bytes).to_f32())?;
                    f.member("distance_to_floor", half::f16::from_le_bytes(distance_to_floor_bytes).to_f32())?;
                    f.member("distance_to_ceiling", half::f16::from_le_bytes(distance_to_ceiling_bytes).to_f32())?;
                    f.member("sensor_temperature_celcius", half::f16::from_le_bytes(sensor_temperature_celcius_bytes).to_f32())
                })
            });

            let mut response = json_response_buffer.lock().await;
            response.clear();
            
            if first_element
            {
                write!(response, "{}", json).unwrap();
            }
            else
            {
                write!(response, ",{}", json).unwrap();
            }
            match conn.write_all(response.as_bytes()).await {
                Ok(()) => {},
                Err(error) => {
                    error!("handle_post_settings > Error while writing the response body: {}", error);
                    return Err(error);
                }
            };

            first_element = false;
        }
    }

    debug!("handle_get_history_data > Writing the end of the array to the response...");
    match conn.write_all(b"]").await {
        Ok(()) => {},
        Err(error) => {
            error!("handle_post_settings > Error while writing the end of the array: {}", error);
            return Err(error);
        }
    };
    trace!("handle_get_history_data > End of array was written.");

    return Ok(())
}
// endregion

// region: handle_delete_history_data
/// Removes a month of history data from the storage
/// 
/// ## Returns codes
/// - 200: The reading was successfully received
pub async fn handle_delete_history_data<T, const N: usize>(
    filesystem: &'static Mutex<
        NoopRawMutex,
        Filesystem<LittleFsStorage<'static>>,
    >,
    conn: &mut Connection<'_, T, N>,
) -> Result<(), edge_http::io::Error<T::Error>>
where
    T: Read + Write,
{
    info!("handle_delete_history_data > Was called...");

    let headers = conn.headers()?;
    let url_path = headers.path;

    let (_route, query) = url_path.split_once('?').unwrap_or((url_path, ""));

    let year: u16 = match get_query_param(query, "year") {
        None => return setup_400_code_general(conn, &"{ \"year.required\": \"The Parameter \\\"year\\\" is missing.\" }").await,
        Some(value) => match value.parse() {
            Ok(value) => value,
            Err(_error) => return setup_400_code_general(conn, &"{ \"year.valid\": \"The Parameter \\\"year\\\" must be a positive number.\" }").await
        }
    };
    let month: u16 = match get_query_param(query, "month") {
        None => return setup_400_code_general(conn, &"{ \"month.required\": \"The Parameter \\\"month\\\" is missing.\" }").await,
        Some(value) => match value.parse() {
            Ok(value) => value,
            Err(_error) => return setup_400_code_general(conn, &"{ \"month.valid\": \"The Parameter \\\"month\\\" must be a positive number.\" }").await
        }
    };

    debug!("handle_delete_history_data > Geting the lock for the filesystem...");
    let filesystem = filesystem.lock().await;
    trace!("handle_delete_history_data > Lock received.");

    if filesystem.exists(HISTORY_DATA_FOLDER_PATH) == false {
        debug!("handle_delete_history_data > History data folder not found. Skipping the deleting...");
        return setup_204_no_content_code(conn).await;
    }

    debug!("handle_delete_history_data > Getting the files in the folder \"{}\"...", HISTORY_DATA_FOLDER_PATH);
    let files = match filesystem.list_dir(HISTORY_DATA_FOLDER_PATH) {
        Ok(value) => value,
        Err(error) => {
            error!("Error while getting the files in the folder \"{}\": {}", HISTORY_DATA_FOLDER_PATH, error);
            return setup_500_general(conn).await;
        }
    };
    trace!("handle_delete_history_data > Files recieved.");

    debug!("handle_delete_history_data > Iterate over files to find the one to delete...");
    for file in files {
        debug!("handle_delete_history_data > Getting the date in the file name (\"{}\")...", file.name);
        let file_name_date = match get_date_from_history_data_file(&file.name) {
            None => {
                warn!(
                    "In the folder \"{}\" was a file that doesn't have the expected nameing format ({}). Skipping it...",
                    HISTORY_DATA_FOLDER_PATH,
                    file.name
                );
                continue;
            },
            Some(value) => value
        };
        trace!("handle_delete_history_data > Date received from the file name.");
        
        if file_name_date.year == year as i32 &&
            file_name_date.month == month as u8 {
            let mut path = heapless::String::<256>::new();
            use core::fmt::Write;

            match write!(&mut path, "{}/{}", HISTORY_DATA_FOLDER_PATH, file.name) {
                Ok(()) => (),
                Err(error) => {
                    error!(
                        "Error while forming the path for file (folder-path: {}; file-name: {}). It will not be deleted: {}", HISTORY_DATA_FOLDER_PATH,
                        file.name,
                        error
                    );

                    continue;
                }
            }

            debug!("handle_delete_history_data > File found. Removing the history data file...");
            match filesystem.remove(&path) {
                Ok(()) => trace!("handle_delete_history_data > File deleted."),
                Err(error) => {
                    error!("handle_delete_history_data > Error while deleting the file: {}", error);

                    return setup_500_general(conn).await;
                }
            };
            
            break;
        }
        else {
            trace!("handle_delete_history_data > The file doesn't match the year/month. Not deleting it and going to the next.");
        }
    }

    return setup_204_no_content_code(conn).await;
}
// endregion

// region: save_history_data_point
pub async fn save_history_data_point(
    filesystem: &'static Mutex<
        NoopRawMutex,
        Filesystem<LittleFsStorage<'static>>
    >,
    data_point: DataPoint
) -> Result<(), SaveHistoryDataError> {
    debug!("save_history_data_point > Geting the lock for the filesystem...");
    let filesystem = filesystem.lock().await;
    trace!("save_history_data_point > Lock received.");

    if filesystem.exists(HISTORY_DATA_FOLDER_PATH) == false {
        debug!("save_history_data_point > Folder for the history data ({}) doesn't exist in the filesystem yet. Creating it...", HISTORY_DATA_FOLDER_PATH);
        match filesystem.mkdir(HISTORY_DATA_FOLDER_PATH) {
            Ok(()) => trace!("save_history_data_point > Folder created."),
            Err(error) => return Err(SaveHistoryDataError::CreateFolderError { error })
        };
    }

    let mut path = heapless::String::<256>::new();
    use core::fmt::Write;

    debug!("save_history_data_point > Forming the path for the history data point...");
    match write!(&mut path, "{}/{}_{}.bin", HISTORY_DATA_FOLDER_PATH, data_point.timestamp.utc.date.year, data_point.timestamp.utc.date.month) {
        Ok(()) => (),
        Err(error) => return Err(SaveHistoryDataError::FilePathError { error })
    }
    trace!("save_history_data_point > Path formated.");

    debug!("save_history_data_point > Checking if the file \"{}\" already exists...", path);
    let file_exists = filesystem.exists(&path);
    trace!("save_history_data_point > File checked. Exists: {}.", file_exists);

    debug!("save_history_data_point > Opening the file...");
    let file = match filesystem.open(&path, OpenFlags::CREATE | OpenFlags::APPEND | OpenFlags::WRITE) {
        Ok(value) => value,
        Err(error) => return Err(SaveHistoryDataError::FileOpenError { error })
    };

    if file_exists == false {
        debug!("save_history_data_point > File was created. Writing the file header...");
        let written_bytes = match file.write(HISTORY_DATA_HEADER) {
            Ok(value) => value,
            Err(error) => return Err(SaveHistoryDataError::WriteHeaderError { error })
        };
        
        trace!("save_history_data_point > File header written (bytes: {}).", written_bytes);
    }

    const DATA_POINT_BYTE_LENGTH: usize = 16;
    let mut data_point_buffer = [0u8; DATA_POINT_BYTE_LENGTH];

    data_point_buffer[0..8].copy_from_slice(&data_point.timestamp.unix_timestamp().to_le_bytes());
    data_point_buffer[8..10].copy_from_slice(&data_point.volume_m3.to_le_bytes());
    data_point_buffer[10..12].copy_from_slice(&data_point.distance_to_ceiling.to_le_bytes());
    data_point_buffer[12..14].copy_from_slice(&data_point.distance_to_floor.to_le_bytes());
    data_point_buffer[14..16].copy_from_slice(&data_point.sensor_temperature_celcius.to_le_bytes());

    debug!("save_history_data_point > Opening the file...");
    let written_bytes = match file.write(&data_point_buffer) {
        Ok(value) => value,
        Err(error) => return Err(SaveHistoryDataError::WriteDataError { error })
    };
    let written_bytes = written_bytes as usize;

    if written_bytes != DATA_POINT_BYTE_LENGTH {
        return Err(SaveHistoryDataError::DataWrittenPartially { expected_byte_count: DATA_POINT_BYTE_LENGTH, written_byte_count: written_bytes })
    }

    Ok(())
}
// endregion

// region: skip_over_history_file_header
fn skip_over_history_file_header(
    file: &mut littlefs_rust::File<'_, LittleFsStorage<'static>>,
) -> Result<(), Error> {
    let mut buffer = [0u8; 256];
    let mut line_start = true;

    loop {
        let read_bytes = file.read(&mut buffer)?;

        if read_bytes == 0 {
            break;
        }

        for (i, byte) in buffer[..read_bytes as usize].iter().enumerate() {
            if line_start {
                if *byte == b'#' {
                    // Skip this header line.
                    line_start = false;
                    continue;
                }

                // First non-header line found.
                // Rewind all bytes read AFTER this byte.
                let rewind = read_bytes as i32 - i as i32;

                file.seek(littlefs_rust::SeekFrom::Current(-rewind))?;

                return Ok(());
            }

            if *byte == b'\n' {
                line_start = true;
            }
        }
    }

    Ok(())
}
// endregion

// region: from_timestamp
fn from_timestamp(timestamp: i64) -> Result<OffsetDateTime, fasttime::DateError> {
    let utc = DateTime::from_unix_timestamp(timestamp, 0)?;

    Ok(OffsetDateTime::from_utc(
        utc,
        UtcOffset::from_seconds(0).unwrap(),
    ))
}
// endregion

// region: parse_offsettimestamp_to_json_date_string
fn parse_offsettimestamp_to_json_date_string(
    date: OffsetDateTime,
) -> heapless::String<32> {
    let mut result = heapless::String::new();

    write!(&mut result, "\"{}\"", date).unwrap();

    result
}
// endregion

// region: get_date_from_history_data_file
/// Get the date from the history data file name
/// 
/// ## Returns
/// Returns the date of the file (always first of month) or None if the name was invalid
fn get_date_from_history_data_file(file_name: &str) -> Option<Date> {
    let mut parts = file_name.split(|f| {
        return f == '_' || f == '.';
    });

    let year: u16 = match parts.next() {
        None => return None,
        Some(value) => {
            match value.parse() {
                Ok(value) => value,
                Err(_error) => return None
            }
        }
    };

    let month: u8 = match parts.next() {
        None => return None,
        Some(value) => {
            match value.parse() {
                Ok(value) => value,
                Err(_error) => return None
            }
        }
    };

    return match Date::from_ymd(year as i32, month, 1) {
        Ok(value) => Some(value),
        Err(_error) => None
    };
}
// endregion

pub enum SaveHistoryDataError {
    CreateFolderError { error: littlefs_rust::Error },
    FilePathError { error: core::fmt::Error },
    FileOpenError { error: littlefs_rust::Error },
    WriteHeaderError { error: littlefs_rust::Error },
    WriteDataError { error: littlefs_rust::Error },
    DataWrittenPartially { expected_byte_count: usize, written_byte_count: usize },
}

pub struct DataPoint {
    pub timestamp: OffsetDateTime,
    pub volume_m3: half::f16,
    pub distance_to_floor: half::f16,
    pub distance_to_ceiling: half::f16,
    pub sensor_temperature_celcius: half::f16
}
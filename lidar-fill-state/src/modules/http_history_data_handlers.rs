use alloc::string::ToString;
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
        LidarJsonResponseBuffer,
        get_query_param,
        parse_datetime, 
    },
    little_fs_storage::LittleFsStorage, 
};
use core::fmt::Write as CoreFmtWrite;
use embassy_sync::{
    blocking_mutex::raw::NoopRawMutex,
    mutex::Mutex
};

/// The path of the history data folder
const HISTORY_DATA_FOLDER_PATH: &str = "/history-data";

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
        Some(value) => match parse_datetime(value) {
            None => min_date,
            Some(value) => value
        }
    };
    let till = match get_query_param(query, "till") {
        None => max_date,
        Some(value) => match parse_datetime(value) {
            None => max_date,
            Some(value) => value
        }
    };

    let mut first_element = false;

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

            let timestamp = from_timestamp(i64::from_le_bytes(timestamp_bytes)).unwrap();

            if (timestamp < from || timestamp > till) {
                continue;
            }

            debug!("handle_get_history_data > Paring the data point to json...");
            let json = nojson::json(|f| {
                f.object(|f| {
                    f.member("timestamp", parse_offsettimestamp_to_json_date_string(timestamp).as_str())?;
                    f.member("volume_m3", half::f16::from_le_bytes(volume_bytes).to_f32())?;
                    f.member("distance_to_floor", half::f16::from_le_bytes(volume_bytes).to_f32())?;
                    f.member("distance_to_ceiling", half::f16::from_le_bytes(volume_bytes).to_f32())?;
                    f.member("sensor_temperature_celcius", half::f16::from_le_bytes(volume_bytes).to_f32())
                })
            });
            trace!("handle_get_history_data > Parsing to json done.");

            debug!("handle_get_history_data > Writing the json to the response...");
            let mut response = json_response_buffer.lock().await;
            response.clear();
            
            if (first_element)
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
            trace!("handle_get_history_data > Json for data point written.");

            first_element = true;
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
                // Rewind to its beginning.
                file.seek(littlefs_rust::SeekFrom::Current(-(i as i32)))?;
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

fn parse_offsettimestamp_to_json_date_string(
    date: OffsetDateTime,
) -> heapless::String<32> {
    let mut result = heapless::String::new();

    write!(&mut result, "\"{}\"", date).unwrap();

    result
}

pub struct DataPoint {
    pub timestamp: OffsetDateTime,
    pub volume_m3: half::f16,
    pub distance_to_floor: half::f16,
    pub distance_to_ceiling: half::f16,
    pub sensor_temperature_celcius: half::f16
}
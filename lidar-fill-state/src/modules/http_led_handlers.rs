use edge_http::io::server::Connection;
use esp_sync::RawMutex;
use log::{debug, error, info, trace, warn};
use embedded_io_async::{Read, Write};
use esp_println as _;
use embassy_sync::mutex::Mutex;

use crate::modules::{
    http_handler::{
        LidarJsonResponseBuffer,
        get_query_param,
        setup_400_code_wrong_content_type
    }, 
    led_state_manager::LedStateManager
};

// region: handle_put_led_brightness
/// Sets the brightness of the led
/// 
/// ## Querry-Parameters
/// - brightness: The new brightness of the led
/// 
/// ## Return codes
/// - 204: Brightness was set
pub async fn handle_put_led_brightness<T, const N: usize, const ACTIVITY_COUNT: usize>(
    json_response_buffer: &'static LidarJsonResponseBuffer,
    led_state_manager: &'static Mutex<RawMutex, LedStateManager<ACTIVITY_COUNT>>,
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
            return setup_400_code_wrong_content_type(
                conn,
                json_response_buffer,
                "",
                Some("")
            ).await;
        },
        Some(value) => match value.parse::<u8>() {
            Err(error) => {
                warn!("handle_put_led_brightness > Query-Parameter \"brightness\" couldn't be parsed to u8 ({}). Returning 400...", error);
                return setup_400_code_wrong_content_type(
                    conn,
                    json_response_buffer,
                    "",
                    Some("")
                ).await;
            },
            Ok(value) => value
        }
    };

    led_state_manager.lock().await.brightness = brightness;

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

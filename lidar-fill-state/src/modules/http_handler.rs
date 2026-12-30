use core::fmt::{Debug, Display, Write as FmtWrite};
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
use log::{debug, error, info, trace, warn};
use embedded_io_async::{Read, Write};
use esp_println as _;
use littlefs_rust::{
    Error, Filesystem
};
use embassy_sync::{
    blocking_mutex::raw::{CriticalSectionRawMutex, NoopRawMutex}, mutex::{Mutex}
};
use embassy_time::{Duration, with_timeout};
use gzip_bytes::gzip_bytes;

use crate::modules::{
    file_manager::FileManager, html_form::Form, http_data_handlers::{
        handle_get_api_data,
        handle_get_api_data_full, 
        handle_get_fillstate
    }, http_history_data_handlers::{handle_delete_history_data, handle_get_history_data}, http_led_handlers::handle_put_led_brightness, http_model3d_handlers::{
        handle_get_model3d, 
        handle_put_model3d
    }, http_settings_handlers::{
        handle_api_get_settings,
        handle_post_settings,
        handle_put_settings
    }, http_system_handlers::{
        hande_get_visible_wifis, handle_get_api_storage_info, handle_get_system_mode, handle_put_restart_system
    }, led_state_manager::LedStateManager, little_fs_storage::LittleFsStorage, vl53l8cx_lidar_service::LidarReadingWatch
};

pub enum WriteFileFromRequestError<E> {
    Fs(Error),
    Http(edge_http::io::Error<E>),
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

/// The html of the index page of the webserver
const HTTP_INDEX_HTML: &'static [u8] = gzip_bytes!("../web/index.html");
/// The js of the index page of the webserver
const HTTP_INDEX_JS: &'static [u8] = gzip_bytes!("../web/dist/index.js");
/// The map for the js of the index page of the webserver
const HTTP_INDEX_JS_MAP: &'static [u8] = gzip_bytes!("../web/dist/index.js.map");
/// The html of the settings page of the webserver
const HTTP_SETTINGS_HTML: &'static [u8] = gzip_bytes!("../web/settings/settings.html");
/// The js of the settings page of the webserver
const HTTP_SETTINGS_JS: &'static [u8] = gzip_bytes!("../web/dist/settings/settings.js");
/// The map for the js of the settings page of the webserver
const HTTP_SETTINGS_JS_MAP: &'static [u8] = gzip_bytes!("../web/dist/settings/settings.js.map");
/// The html of the history page of the webserver
const HTTP_HISTORY_HTML: &'static [u8] = gzip_bytes!("../web/history/history.html");
/// The js of the history page of the webserver
const HTTP_HISTORY_JS: &'static [u8] = gzip_bytes!("../web/dist/history/history.js");
/// The map for the js of the history page of the webserver
const HTTP_HISTORY_JS_MAP: &'static [u8] = gzip_bytes!("../web/dist/history/history.js.map");
/// The base css of the web pages of the webserver
const HTTP_BASE_STYLE_CSS: &'static [u8] = gzip_bytes!("../web/assets/base_style.css");
/// The cog icon
const HTTP_COG_ICON: &'static [u8] = gzip_bytes!("../web/assets/cog_icon.svg");
/// The chart icon
const HTTP_CHART_ICON: &'static [u8] = gzip_bytes!("../web/assets/chart_icon.svg");
/// The Wifi-Icon
const HTTP_WIFI_ICON: &'static [u8] = gzip_bytes!("../web/assets/wifi_signal.svg");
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
/// The size of the http-connection buffer
pub const HTTP_CONNECTION_BUFFER_SIZE: usize = 1024;
/// The maximum size of a json response
pub const HTTP_JSON_REQUEST_MAX_SIZE: usize = 1024;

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
    pub led_state_manager: &'static Mutex<RawMutex, LedStateManager<ACTIVITY_COUNT>>,
    pub in_access_mode: bool
}

impl<const ACTIVITY_COUNT: usize> HttpHandler<ACTIVITY_COUNT> {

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
        let mut content_length = heapless::String::<10>::new();
        write!(content_length, "{}", content_bytes.len()).unwrap();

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
                    (Method::Get, "/settings/settings") => self.serve_static_content(
                        conn,
                        "text/html; charset=utf-8",
                        HTTP_SETTINGS_HTML
                    ).await,
                    (Method::Get, "/settings/settings.js") => self.serve_static_content(
                        conn,
                        "application/javascript; charset=utf-8",
                        HTTP_SETTINGS_JS
                    ).await,
                    (Method::Get, "/settings/settings.js.map") => self.serve_static_content(
                        conn,
                        "application/json; charset=utf-8",
                        HTTP_SETTINGS_JS_MAP
                    ).await,
                    (Method::Get, "/history/history") => self.serve_static_content(
                        conn,
                        "text/html; charset=utf-8",
                        HTTP_HISTORY_HTML
                    ).await,
                    (Method::Get, "/history/history.js") => self.serve_static_content(
                        conn,
                        "application/javascript; charset=utf-8",
                        HTTP_HISTORY_JS
                    ).await,
                    (Method::Get, "/history/history.js.map") => self.serve_static_content(
                        conn,
                        "application/json; charset=utf-8",
                        HTTP_HISTORY_JS_MAP
                    ).await,
                    (Method::Post, "/settings") => handle_post_settings(self.filesystem, self.json_response_buffer, conn).await,
                    (Method::Get, "/success") => self.serve_static_content(
                        conn,
                        "text/html; charset=utf-8",
                        HTTP_SETTINGS_SAVE_SUCCESS_HTML
                    ).await,
                    (Method::Get, "/api/settings") => handle_api_get_settings(self.filesystem, self.json_response_buffer, conn).await,
                    (Method::Put, "/api/settings") => handle_put_settings(self.filesystem, self.json_response_buffer, conn).await,
                    (Method::Get, "/api/model3d") => handle_get_model3d(self.file_manager, conn).await,
                    (Method::Put, "/api/model3d") => handle_put_model3d(self.file_manager, conn).await,
                    (Method::Put, "/api/led-brightness") => handle_put_led_brightness(self.json_response_buffer, self.led_state_manager, conn).await,
                    (Method::Get, "/api/wifi") => hande_get_visible_wifis(self.json_response_buffer, conn).await,
                    (Method::Get, "/api/system-mode") => handle_get_system_mode(self.in_access_mode, self.json_response_buffer, conn).await,
                    (Method::Put, "/api/restart-system") => handle_put_restart_system(conn).await,
                    (Method::Get, "/api/history") => handle_get_history_data(self.filesystem, self.json_response_buffer, conn).await,
                    (Method::Delete, "/api/history") => handle_delete_history_data(self.filesystem, conn).await,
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
                    (Method::Get, "/assets/chart_icon.svg") => self.serve_static_content(
                        conn,
                        "image/svg+xml",
                        HTTP_CHART_ICON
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
                    (Method::Get, "/assets/wifi_signal.svg") => self.serve_static_content(
                        conn,
                        "image/svg+xml",
                        HTTP_WIFI_ICON
                    ).await,
                    (Method::Get, "/manifest.webmanifest") => self.serve_static_content(
                        conn,
                        "application/manifest+json",
                        HTTP_WEBMANIFEST
                    ).await,
                    (Method::Get, "/api/datafull") => handle_get_api_data_full(self.reading_watch, self.json_response_buffer, conn).await,
                    (Method::Get, "/api/data") => handle_get_api_data(self.reading_watch, self.json_response_buffer,conn).await,
                    (Method::Get, "/api/fill-state") => handle_get_fillstate(self.reading_watch, self.filesystem, self.json_response_buffer,conn).await,
                    (Method::Get, "/api/file-system-stats") => handle_get_api_storage_info(self.filesystem, self.json_response_buffer, conn).await,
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

pub enum ETagType {
    Weak,
    Strong
}

pub enum Respond304OrCreateETagResult {
    Responded304,
    CreatedEtag { etag: heapless::String<10>, }
}

// region: setup_204_no_content_code
/// Answers the http request with 204 No Content
pub async fn setup_204_no_content_code<T, const N: usize>(
    conn: &mut Connection<'_, T, N>
) -> Result<(), edge_http::io::Error<T::Error>> 
where
    T: Read + Write {
    debug!("setup_204_no_content_code > Initialising the response...");
    match conn.initiate_response(
        204,
        Some("No Content"),
        &[
            ("Access-Control-Allow-Origin", "*")
        ],
    ).await {
        Ok(()) => {},
        Err(error) => {
            error!("setup_204_no_content_code > Error while initializing the response: {}", error);
            return Err(error);
        }
    };
    trace!("setup_204_no_content_code > Response was initialized.");
    
    Ok(())
}
// endregion

// region: answer_client_304_if_not_modified_or_crate_etag
/// Anwsers the http request with a 304 Not Modified if the etag matches.
/// Otherwise it will create the a etag and returns it.
/// 
/// # Returns
/// If true than the etag matched and the client has been delivered a 304
/// and the request is done.
/// If false continue normally with the http request.
pub async fn answer_client_304_if_not_modified_or_crate_etag<T, const N: usize>(
    conn: &mut Connection<'_, T, N>,
    etag_content: &str,
    etag_type: ETagType
) -> Result<Respond304OrCreateETagResult, edge_http::io::Error<T::Error>> 
where
    T: Read + Write {
    debug!("try_answer_client_304_if_not_modified > Checking for \"If-None-Match\" Header...");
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

    match etag_type {
        ETagType::Strong => write!(etag, "\"{}\"", etag_content).unwrap(),
        ETagType::Weak => write!(etag, "W/\"{}\"", etag_content).unwrap()
    }

    match if_none_match_header {
        None => Ok(Respond304OrCreateETagResult::CreatedEtag { etag: etag }),
        Some(value) => {
            if value.as_str() == etag.as_str()
            {
                debug!("try_answer_client_304_if_not_modified > \"If-None-Match\"-Header matched. Returing 304 Not Modified...");
                return match conn.initiate_response(
                    304,
                    Some("Not Modified"),
                    &[
                        ("Access-Control-Allow-Origin", "*")
                    ],
                ).await {
                    Ok(()) => Ok(Respond304OrCreateETagResult::Responded304),
                    Err(error) => {
                        error!("try_answer_client_304_if_not_modified > Error while initializing the response: {}", error);
                        return Err(error);
                    }
                };
            }
            else
            {
                debug!("try_answer_client_304_if_not_modified > \"If-None-Match\"-Header didn't match. Continuing normally...");
                Ok(Respond304OrCreateETagResult::CreatedEtag { etag: etag })
            }
        }
    }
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
pub async fn setup_400_code_wrong_content_type<T, const N: usize>(
    conn: &mut Connection<'_, T, N>,
    json_response_buffer: &'static LidarJsonResponseBuffer,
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
    let mut response = json_response_buffer.lock().await;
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
pub async fn setup_400_code_body_too_long<T, const N: usize>(
    json_response_buffer: &'static LidarJsonResponseBuffer,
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
    let mut response = json_response_buffer.lock().await;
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
pub async fn setup_400_code_json_inavalid<T, const N: usize>(
    json_response_buffer: &'static LidarJsonResponseBuffer,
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
    let mut response = json_response_buffer.lock().await;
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

// region: setup_400_code_general
/// Setts the http code 400 on the connection and a description
/// for the body that the json was wrong
/// 
/// ## Parameters 
/// - conn: The connection to write the code to
pub async fn setup_400_code_general<T, const N: usize>(
    conn: &mut Connection<'_, T, N>,
    body_text: &str
) -> Result<(), edge_http::io::Error<T::Error>>
where
    T: Read + Write,
{
    debug!("setup_400_code_general > Was called...");

    debug!("setup_400_code_general > Body is too long. Initialising 400...");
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
            error!("setup_400_code_general > Error while initializing the response: {}", error);
            return Err(error);
        }
    };
    trace!("setup_400_code_general > Response was initialized.");

    debug!("setup_400_code_general > Writing the json to the response...");
    match conn.write_all(body_text.as_bytes()).await {
        Ok(()) => {},
        Err(error) => {
            error!("setup_400_code_general > Error while writing the response body: {}", error);
            return Err(error);
        }
    };
    trace!("setup_400_code_general > Text was written. Request completed.");

    return Ok(());
}
// endregion

// region: setup_424_code_failed_dependency
/// Setts the http code 424 on the connection and the description for the body
/// 
/// ## Parameters 
/// - conn: The connection to write the code to
/// - description: The Description that should be written to the body
pub async fn setup_424_code_failed_dependency<T, const N: usize>(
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
pub async fn setup_474_element_not_found<T, const N: usize>(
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

// region: setup_500_general
/// Setts the http code 500 on the connection
/// 
/// ## Parameters 
/// - conn: The connection to write the code to
pub async fn setup_500_general<T, const N: usize>(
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

// region: setup_500_code_on_connection
/// Sets the http code 500 on the connection
/// 
/// ## Parameters
/// - conn: The connection to write the code to
/// - body_text: The text that should be written to the body
pub async fn setup_500_code_on_connection<T, const N: usize>(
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

pub fn get_query_param<'a>(query: &str, name: &str) -> Option<alloc::string::String> {
    query.split('&').find_map(|parameter| {
        let (key, value) = parameter.split_once('=').unwrap_or((parameter, ""));

        if key == name {
            Some(value.replace("%3A", ":"))
        } else {
            None
        }
    })
}

pub fn parse_datetime(value: &str) -> Option<fasttime::OffsetDateTime> {
    let bytes = value.as_bytes();

    // YYYY-MM-DDTHH:MM:SS
    if bytes.len() < 20
        || bytes[4] != b'-'
        || bytes[7] != b'-'
        || bytes[10] != b'T'
        || bytes[13] != b':'
        || bytes[16] != b':'
    {
        return None;
    }

    let number = |start: usize, end: usize| -> Option<i32> {
        core::str::from_utf8(&bytes[start..end])
            .ok()?
            .parse().ok()
    };

    let year = number(0, 4)?;
    let month = number(5, 7)?;
    let day = number(8, 10)?;
    let hour = number(11, 13)?;
    let minute = number(14, 16)?;
    let second = number(17, 19)?;

    let mut pos = 19;
    let mut nanosecond = 0u32;

    // Optional fractional seconds
    if bytes.get(pos) == Some(&b'.') {
        pos += 1;

        let start = pos;

        while bytes.get(pos).is_some_and(u8::is_ascii_digit) {
            pos += 1;
        }

        let digits = pos - start;

        if digits == 0 || digits > 9 {
            return None;
        }

        let fraction = number(start, pos)? as u32;

        nanosecond = fraction * 10u32.pow((9 - digits) as u32);
    }

    // Parse timezone
    let offset_seconds = match bytes.get(pos)? {
        b'Z' if pos + 1 == bytes.len() => 0,

        b'+' | b'-' if pos + 6 == bytes.len()
            && bytes[pos + 3] == b':' =>
        {
            let sign = if bytes[pos] == b'+' { 1 } else { -1 };

            let hours = number(pos + 1, pos + 3)?;
            let minutes = number(pos + 4, pos + 6)?;

            if hours > 23 || minutes > 59 {
                return None;
            }

            sign * (hours * 3600 + minutes * 60)
        }

        _ => return None,
    };

    let offset = fasttime::UtcOffset::from_seconds(offset_seconds).ok()?;

    Some(fasttime::OffsetDateTime {
        utc: fasttime::DateTime {
            date: fasttime::Date {
                year,
                month: month as u8,
                day: day as u8,
            },
            time: fasttime::Time {
                hour: hour as u8,
                minute: minute as u8,
                second: second as u8,
                nanosecond,
            },
        },
        offset,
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
pub enum WwwFormParseError {
    BodyTooLong,
    ReaderReadFailed,
    Utf8ConvertError { error: core::str::Utf8Error },
    JsonParseError { error: nojson::JsonParseError }
}

// region: parse_json_from_reader
/// Parses the json from the async reader into the target object
/// 
/// ## Parameters
/// - reader: The async reader to read from
/// - callback: The Function for parsing the RawJsonValue to the targetobject
pub async fn parse_json_from_reader<const BUFFER_SIZE: usize, R, TResult, B>(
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
// endregion

// region: parse_www_form_urlencoded_from_reader
/// Parses the www-form-urlencoded from the async reader into the target object
/// 
/// ## Parameters
/// - reader: The async reader to read from
/// - callback: The Function for parsing the www-form-urlencoded to the targetobject
pub async fn parse_www_form_urlencoded_from_reader<const BUFFER_SIZE: usize, R, TResult, B>(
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
// endregion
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
    blocking_mutex::raw::{CriticalSectionRawMutex, NoopRawMutex}, mutex::{Mutex, MutexGuard}
};
use embassy_time::{Duration, with_timeout};
use gzip_bytes::gzip_bytes;

use crate::modules::{
    file_manager::FileManager, html_form::Form, http_data_handlers::{
        handle_get_api_data,
        handle_get_api_data_full, 
        handle_get_fillstate
    }, http_settings_handlers::{handle_api_get_settings, handle_post_settings, handle_put_settings}, led_state_manager::LedStateManager, little_fs_storage::LittleFsStorage, vl53l8cx_lidar_service::LidarReadingWatch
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
/// The size of a storage block
const STORAGE_BLOCK_SIZE: u32 = 4 * 1_024; // TODO: Mit main.rs const verbinden
/// The amount of blocks in the storage
const STORAGE_BLOCK_COUNT: u32 = 528; // TODO: Mit main.rs const verbinden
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
    pub led_state_manager: &'static Mutex<RawMutex, LedStateManager<ACTIVITY_COUNT>>
}

impl<const ACTIVITY_COUNT: usize> HttpHandler<ACTIVITY_COUNT> {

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
                        return setup_500_code_on_connection(conn, None).await;
                    }
                }
            }
        };
        trace!("handle_get_model3d > File size was received ({}).", size);

        debug!("handle_get_model3d > Checking for \"If-None-Match\" Header...");
        let mut content_length = heapless::String::<10>::new();
        write!(content_length, "{}", size).unwrap();

        let etag = match self.answer_client_304_if_not_modified_or_crate_etag(conn, content_length.as_str(), ETagType::Weak).await {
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
                return setup_400_code_wrong_content_type(
                    conn,
                    self.json_response_buffer,
                    "",
                    Some("")
                ).await;
            },
            Some(value) => match value.parse::<u8>() {
                Err(error) => {
                    warn!("handle_put_led_brightness > Query-Parameter \"brightness\" couldn't be parsed to u8 ({}). Returning 400...", error);
                    return setup_400_code_wrong_content_type(
                        conn,
                        self.json_response_buffer,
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

        let etag = match self.answer_client_304_if_not_modified_or_crate_etag(conn, content_length.as_str(), ETagType::Weak).await {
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

    // region: answer_client_304_if_not_modified_or_crate_etag
    /// Anwsers the http request with a 304 Not Modified if the etag matches.
    /// Otherwise it will create the a etag and returns it.
    /// 
    /// # Returns
    /// If true than the etag matched and the client has been delivered a 304
    /// and the request is done.
    /// If false continue normally with the http request.
    async fn answer_client_304_if_not_modified_or_crate_etag<T, const N: usize>(
        &self,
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
                    (Method::Post, "/settings") => handle_post_settings(self.filesystem, self.json_response_buffer, conn).await,
                    (Method::Get, "/success") => self.serve_static_content(
                        conn,
                        "text/html; charset=utf-8",
                        HTTP_SETTINGS_SAVE_SUCCESS_HTML
                    ).await,
                    (Method::Get, "/api/settings") => handle_api_get_settings(self.file_manager, conn).await,
                    (Method::Put, "/api/settings") => handle_put_settings(self.filesystem, self.json_response_buffer, conn).await,
                    (Method::Get, "/api/model3d") => self.handle_get_model3d(conn).await,
                    (Method::Put, "/api/model3d") => self.handle_put_model3d(conn).await,
                    (Method::Put, "/api/led-brightness") => self.handle_put_led_brightness(conn).await,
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
                    (Method::Get, "/api/datafull") => handle_get_api_data_full(self.reading_watch, self.json_response_buffer, conn).await,
                    (Method::Get, "/api/data") => handle_get_api_data(self.reading_watch, self.json_response_buffer,conn).await,
                    (Method::Get, "/api/fill-state") => handle_get_fillstate(self.reading_watch, self.filesystem, self.json_response_buffer,conn).await,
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

enum ETagType {
    Weak,
    Strong
}

enum Respond304OrCreateETagResult {
    Responded304,
    CreatedEtag { etag: heapless::String<10>, }
}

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
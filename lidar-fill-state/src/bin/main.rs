// Don't use Rust's standard library because ESP32 doesn't support it.
#![no_std]
// Don't use Rust's standard main entrypoint.
// The entrypoint is provided by #[esp_rtos::main].
#![no_main]

use core::mem::size_of;
use core::sync::atomic::{AtomicBool, Ordering};
use edge_http::{
    io::{
        server::{
            DefaultServer
        }
    }
};
use edge_nal::TcpBind;
use edge_nal_embassy::{
    Tcp,
    TcpBuffers,
};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use esp_radio::wifi::DisconnectReason;
use esp_radio::wifi::ap::AccessPointConfig;
use esp_radio::wifi::scan::{ScanConfig, ScanTypeConfig};
use heapless::String;
use lidar_fill_state::modules::http_data_handlers::{CalculateMeshDataError, get_container_mesh_data};
use lidar_fill_state::modules::http_history_data_handlers::{DataPoint, save_history_data_point};
use lidar_fill_state::modules::http_settings_handlers::load_settings_from_flash;
use lidar_fill_state::{WIFI_SCAN_REQUEST, WIFI_SCAN_RESULTS};
use lidar_fill_state::modules::clock::{CLOCK};
use lidar_fill_state::modules::file_manager::FileManager;
use lidar_fill_state::modules::http_handler::{HttpHandler, LidarJsonResponseBuffer};
use lidar_fill_state::modules::led_state_manager::{Activity, LedStateManager, SystemState};
use lidar_fill_state::modules::little_fs_storage::LittleFsStorage;
use lidar_fill_state::modules::vl53l8cx_lidar_service::{
    CheckForNewDataError, InitError, LidarReading, LidarReadingWatch, StartRangingError, StopRangingError, VL53L8CxLidarService,
};
use log::{debug, error, info, warn, trace};
use embassy_executor::Spawner;
use embassy_net::{
    Config as NetConfig,
    Runner,
    Stack,
    StackResources,
    udp:: {
        UdpSocket,
        PacketMetadata
    }
};
use embassy_time::{Duration, Timer};
use esp_hal::{
    clock::CpuClock,
    delay::Delay,
    gpio::{Level, Output, OutputConfig},
    peripherals::{
        WIFI
    }, 
    rmt::{
        Channel,
        PulseCode,
        Rmt,
        Tx,
        TxChannelConfig,
        TxChannelCreator,
    },
    rng::Rng,
    time::Rate,
    timer::timg::TimerGroup,
};
use esp_hal::i2c::master::I2c;
use esp_println as _;
use esp_radio::wifi::{
    AuthenticationMethodConfig,
    Config as WifiConfig,
    Interface,
    WifiController,
    sta::StationConfig,
};
use static_cell::StaticCell;
use littlefs_rust::{
    Config, Filesystem
};
use esp_storage::FlashStorage;
use embassy_sync::{
    blocking_mutex::raw::{NoopRawMutex},
    signal::Signal,
    mutex::Mutex,
    watch::{Watch},
};
use esp_sync::RawMutex;

use core::net::{Ipv4Addr, Ipv6Addr, SocketAddr, SocketAddrV4};

use edge_mdns::{
    buf::VecBufAccess,
    domain::base::Ttl,
    host::Host,
    io::{self, MdnsIoError, IPV4_DEFAULT_SOCKET},
    HostAnswersMdnsHandler,
};
use edge_nal::UdpSplit;
use edge_nal_embassy::{Udp, UdpBuffers};

use sntpc::{get_time, NtpContext};
use sntpc_net_embassy::UdpSocketWrapper;
use sntpc_time_embassy::EmbassyTimestampGenerator;
use embassy_futures::yield_now;
use esp_hal::ram;

/// The size of a storage block
const STORAGE_BLOCK_SIZE: u32 = 4 * 1_024;
/// The amount of blocks in the storage
const STORAGE_BLOCK_COUNT: u32 = 528;
/// The start index of the storage partition
const STORAGE_PARTITION_START_INDEX: &str = env!("STORAGE_PARTITION_START_INDEX");
/// The size of the cache for the file system
const FILE_SYSTEM_CACHE_SIZE: u32 = 4 * 1_024;
/// When this values is set at WIFI_BOOT_MODE the system
/// will go into access point mode when starting
const FORCE_AP_MAGIC: u32 = 0xCAFE_BEEF;

const STACK_SOCKETS: usize = 18;

// Reserve capacity for the HTTP server's own socket usage.
const RESERVED_SOCKETS: usize = 6;

// This coresponds to the amounts of web-requests the server can accept at the same time.
// Need a free tcp-buffer too per connection
const RUN_WEBSERVER_WITH_SOCKETS: usize =
    STACK_SOCKETS - RESERVED_SOCKETS;

const TCP_BUFFER_N: usize = STACK_SOCKETS;
const TCP_BUFFER_SEND_SIZE: usize = 2048;
const TCP_BUFFER_RECEIVE_SIZE: usize = 512;
const MDNS_HOSTNAME: &str = match option_env!("MDNS_HOSTNAME") {
    Some(value) => value,
    None => "esp32-sensor",
};
/// The name of the device. It will be displayed in the router and can be
/// accessed by this name in the browser
const DEVICE_NAME: &str = match option_env!("DEVICE_NAME") {
    Some(value) => value,
    None => "esp32-sensor",
};
const MDNS_TTL_SECONDS: u32 = 60;
const MDNS_BUFFER_SIZE: usize = 512;

// The amount of milliseconds the boot button (GIPO9) has to be
// held down for the system to reboot into access point mode
const BOOT_HOLD_DURATION_MS: u64 = 5_000;
// The timespan between checking if the boot button is held down.
const BUTTON_POLL_INTERVAL_MS: u64 = 50;

// One UDP socket for mDNS. The stack has capacity for 13 sockets.
static MDNS_UDP_BUFFERS: StaticCell<UdpBuffers<1, 512, 512>> =
    StaticCell::new();

/// If true the lidar will start the ranging measurment. If it switches to false the measument will stop
static LIDAR_RUN_STATE: AtomicBool = AtomicBool::new(false);
/// STATIC NETWORK MEMORY
///
/// embassy-net needs memory that lives for the entire lifetime
/// of the program.
///
/// StackResources<8> gives the network stack room for several
/// sockets.
static STACK_RESOURCES: StaticCell<StackResources<STACK_SOCKETS>> =
    StaticCell::new();
static TCP_BUFFERS: StaticCell<TcpBuffers<TCP_BUFFER_N, TCP_BUFFER_SEND_SIZE, TCP_BUFFER_RECEIVE_SIZE>> =
    StaticCell::new();
static LIDAR_READING: StaticCell<LidarReadingWatch> = StaticCell::new();
static LIDAR_JSON_RESPONSE: StaticCell<LidarJsonResponseBuffer> = StaticCell::new();
/// The max amount of led activities
static ACTIVITY_COUNT: usize = 10;
static LED_STATE_MANAGER: Mutex<RawMutex, LedStateManager<ACTIVITY_COUNT>> =
    Mutex::new(LedStateManager::new());

/// Persistant Ram flag, that determans if the system should start
/// into the access point mode (instead of connecting to a wifi).
/// Must have the value of FORCE_AP_MAGIC to be consitered true.
#[ram(unstable(rtc_fast, persistent))]
static mut WIFI_BOOT_MODE: u32 = 0;

// region: panic
/// Will be called when the esp32 encounters a panic
#[panic_handler]
fn panic(info: &core::panic::PanicInfo) -> ! {
    esp_println::println!("PANIC: {}", info);

    esp_println::println!("Waiting 10s and then rebooting...");
    
    let delay = Delay::new();
    delay.delay_millis(10000);

    esp_hal::system::software_reset();
}
// endregion

// Put the application metadata into the firmware in the format the ESP32 bootloader expects.
esp_bootloader_esp_idf::esp_app_desc!();

// region: main
/// The main program
#[esp_rtos::main] // This macro sets up the ESP RTOS/Embassy runtime.
async fn main(spawner: Spawner) -> ! {
    esp_println::logger::init_logger(log::LevelFilter::Trace);

    info!("Programm starting...");

    debug!("Reducing the brightness of the led...");
    LED_STATE_MANAGER.lock().await.brightness = 0x05;
    trace!("Brightness reduced.");

    debug!("Setting up the hardware of the esp32 (CPU, GPIOs, ...)...");
    let peripherals = initialize_esp32_hardware();
    trace!("Hardware set up.");

    debug!("Setting up the heap...");
    setup_heap();
    trace!("Heap set up.");

    debug!("Setting up the rmt channel for the led peripheral...");
    let channel = setup_rmt_channel_for_led(peripherals.RMT, peripherals.GPIO8);
    debug!("Led set up.");

    debug!("Spawning a task for the RGB-LED...");
    // Start the LED-Task
    spawner.spawn(
        led_task(channel, &LED_STATE_MANAGER)
            .expect("failed to create LED task")
    );
    yield_now().await;

    let filesystem = FILESYSTEM.init(
        Mutex::new(init_filesystem(peripherals.FLASH))
    );

    let boot_button = esp_hal::gpio::Input::new(
        peripherals.GPIO9,
        esp_hal::gpio::InputConfig::default().with_pull(esp_hal::gpio::Pull::Up),
    );

    spawner.spawn(
        boot_button_watch_task(
            boot_button,
            &LED_STATE_MANAGER
        )
        .expect("failed to spawn boot button watch task")
    );

    let wifi_credentials: Option<WifiCredentials>;
    if get_boot_to_access_point_flag_value() {
        info!("The boot flag for the access point mode is set. Skipping the getting of the settings to forece the acess point mode...");
        wifi_credentials = None;
        set_boot_to_access_point_flag_value(false);
    }
    else {
        trace!("Getting the wifi credentials from the file system...");
        wifi_credentials = get_wifi_settings_from_filesystem(filesystem).await;
    }

    trace!("Setting up the network and wifi components...");
    let network_components = setup_network(peripherals.WIFI, wifi_credentials);
    yield_now().await;

    let (lidar_service, reading_watch) = setup_lidar_hardware(
        peripherals.GPIO1,
        peripherals.GPIO6,
        peripherals.GPIO7,
        peripherals.I2C0
    );

    spawner.spawn(
        sensor_task(lidar_service).expect("failed to spawn sensor task")
    );
    yield_now().await;

    // START NETWORK TASK
    //
    // The runner MUST run continuously.
    //
    // Without this task, TCP/IP won't actually process packets.
    debug!("Spawning network runner task...");
    spawner.spawn(
        net_task(network_components.runner)
            .expect("failed to spawn network task")
    );
    yield_now().await;

    if network_components.in_access_mode {
        debug!("Spawning dhcp server task because the system is in access point mode...");
        spawner.spawn(
            dhcp_server_task(
                network_components.stack,
                Ipv4Addr::new(192, 168, 4, 1),
            )
            .expect("failed to spawn DHCP server")
    );

    info!("DHCP server started");
}

    debug!("Spawning a task for wifi managment...");
    spawner.spawn(
        wifi_task(network_components.in_access_mode, network_components.wifi_controller)
            .expect("failed to spawn Wi-Fi task")
    );
    yield_now().await;

    debug!("Waiting for ipv4 config from DHCP...");
    network_components.stack.wait_config_up().await;
    LED_STATE_MANAGER.lock().await.set_system_state(lidar_fill_state::modules::led_state_manager::SystemState::IpReceived);

    if let Some(config) = network_components.stack.config_v4() {
        trace!("Received IPv4 config from DHCP: IP = {}", config.address);
    }

    debug!("Spawning NTP task...");
    spawner.spawn(
        ntp_task(network_components.stack)
            .expect("failed to spawn NTP task"),
    );
    trace!("NTP task spawned.");
    yield_now().await;

    debug!("Spawning mDNS responder...");
    spawner.spawn(
        mdns_task(network_components.stack)
            .expect("failed to spawn mDNS task"),
    );
    trace!("mDNS task spawned.");
    yield_now().await;

    debug!("Spawning a task for the web-server...");
    let tcp_buffers =
        TCP_BUFFERS.init(
            TcpBuffers::new()
        );
    let json_response_buffer = LIDAR_JSON_RESPONSE.init(
        Mutex::new(heapless::String::new())
    );
    let file_manager = FILE_MANAGER.init(
        Mutex::new(FileManager { filesystem: filesystem })
    );

    spawner.spawn(
        web_server_task(
            network_components.stack,
            tcp_buffers,
            filesystem,
            file_manager,
            reading_watch,
            json_response_buffer,
            &LED_STATE_MANAGER,
            network_components.in_access_mode
        )
        .expect("failed to spawn web server task")
    );

    spawner.spawn(
        save_history_data_task(filesystem, reading_watch)
        .expect("failed to spawn save history data task")
    );

    loop {
        log_static_sizes();
        log_heap_usage();

        Timer::after(
            Duration::from_secs(300)
        ).await;
    }
}
// endregion

// region: initialize_esp32_hardware
/// Initializes the hardware components of the esp32 and retruns the unused hardware
/// components.
/// 
/// # Retruns
/// Doesn't return all hardware components that are available. You need to add them
/// to the return if you need more.
fn initialize_esp32_hardware<'a>() -> RemainingPeripherals<'a> {
    trace!("Configuring the ESP and it's peripherls...");
    // Use the default configuration, but run the CPU at its maximum clock speed.
    let config = esp_hal::Config::default()
        .with_cpu_clock(CpuClock::max());

    // initializes the ESP32 hardware and gives us access to its peripherals.
    let peripherals = esp_hal::init(config);

    // Start Embassy runtime with the ESP32's Timergroup 0.
    let timg0 = TimerGroup::new(peripherals.TIMG0);
    // Start the Runtime and CPU interrupts
    esp_rtos::start(timg0.timer0, peripherals.FROM_CPU_INTR0);

    return RemainingPeripherals
    {
        RMT: peripherals.RMT,
        GPIO1: peripherals.GPIO1,
        GPIO6: peripherals.GPIO6,
        GPIO7: peripherals.GPIO7,
        GPIO8: peripherals.GPIO8,
        GPIO9: peripherals.GPIO9,
        WIFI: peripherals.WIFI,
        I2C0: peripherals.I2C0,
        FLASH: peripherals.FLASH
    };
}
// endregion

// region: setup_heap
/// Sets the heap for esp_alloc up
fn setup_heap() {
    // This creates a heap. The heap is used by things that require dynamic allocation.
    // Heap from the main ram (shared with on borad peripherals)
    esp_alloc::heap_allocator!(
        size: 100 * 1024
    );
    // Heap from the bootloader ram
    esp_alloc::heap_allocator!(
        #[esp_hal::ram(reclaimed)]
        size: 64 * 1024
    );
}
// endregion

// region: setup_rmt_channel_for_led
/// Sets up the rmt channel for the led of the board that is on GPIO8
fn setup_rmt_channel_for_led<'a>(rmt: esp_hal::peripherals::RMT<'static>, gpio8: esp_hal::peripherals::GPIO8<'static>) -> Channel<'a, esp_hal::Async, Tx> {
    // Initializes the ESP32-C6's RMT hardware. Use RMT at 80 MHz.
    let rmt = Rmt::new(
        rmt,
        Rate::from_mhz(80),
    ).unwrap()
    .into_async();

    // Configuring the RMT transmitter.
    // The devider of 1 means 80Mhz / 1.
    // So one RMT tick is 12.5ns.
    // When no data is transmitted the output should be low.
    let tx_config = TxChannelConfig::default()
        .with_clk_divider(1)
        .with_idle_output_level(Level::Low);

    // Configure RMT channel 0 as a transmitter and route its output to GPIO8.
    // RGB LED is connected to GPIO8.
    let channel = rmt
        .channel0
        .configure_tx(&tx_config)
        .unwrap()
        .with_pin(gpio8);

    return channel;
}
// endregion

// region: setup_network
/// Sets the wifi and network-stack up and returns it
fn setup_network<'a, 'b>(
    wifi: WIFI<'static>,
    wifi_credentials: Option<WifiCredentials>) -> NetworkComponents<'a> {
    let in_access_mode: bool;

    let wifi_config  = match wifi_credentials {
        None => {
            let access_point_name = "LiDAR-ESP32";
            let access_point_password = "12345678";
            in_access_mode = true;

            info!("Wifi config not found. Starting a access point \"{}\" with password \"{}\".", access_point_name, access_point_password);
            let ap_config = AccessPointConfig::default()
                .with_ssid(access_point_name.try_into().unwrap())
                .with_authentication(
                    AuthenticationMethodConfig::Wpa2Personal(
                        access_point_password.try_into().unwrap()
                    )
                )
                .with_channel(6)
                .with_max_connections(4);

            // Hybrid mode of Access Point and Wlan client is needed because otherwise the api end point
            // for scan for available wifis won't work in access point mode.
            WifiConfig::AccessPointStation(
                StationConfig::default(),
                ap_config,
            )
        },
        Some(value) => {
            info!("Wifi config found. Connecting to wifi \"{}\".", value.ssid);
            in_access_mode = false;

            // Configure the ESP32 as a Wi-Fi station.
            //
            // Station = the ESP32 connects to your existing router.
            let station_config = StationConfig::default()
                .with_ssid(value.ssid.as_str().try_into().unwrap())
                .with_authentication(value.authentication);

            WifiConfig::Station(station_config)
        }
    };

    // Create Wi-Fi controller.
    let mut wifi_controller =
        WifiController::new(
            wifi,
            Default::default(),
        )
        .expect("failed to initialize Wi-Fi");

    wifi_controller.set_config(&wifi_config).unwrap();


    let (wifi_interface, net_config) = if in_access_mode {
        let ip = Ipv4Addr::new(192, 168, 4, 1);
        (
            Interface::access_point(),
            NetConfig::ipv4_static(embassy_net::StaticConfigV4 {
                address: embassy_net::Ipv4Cidr::new(ip, 24),
                gateway: Some(ip),
                dns_servers: Default::default(),
            }),
        )
    } else {
        debug!("Using the hostname {} when asking for an IPv4 address using dhcp.", DEVICE_NAME);
        let mut dhcp_config = embassy_net::DhcpConfig::default();

        dhcp_config.hostname = Some(
            heapless::String::try_from(DEVICE_NAME).unwrap()
        );

        (
            Interface::station(),
            NetConfig::dhcpv4(dhcp_config),
        )
    };

    // Create a random seed for the network stack.
    let rng = Rng::new();

    let seed =
        ((rng.random() as u64) << 32)
        | (rng.random() as u64);


    // Create the network stack.
    //
    // This gives us:
    //
    //     stack
    //       -> used by our HTTP server
    //
    //     runner
    //       -> continuously processes network packets
    //
    let (stack, runner) =
        embassy_net::new(
            wifi_interface,
            net_config,
            STACK_RESOURCES.init(
                StackResources::new()
            ),
            seed,
        );

    NetworkComponents {
        runner: runner,
        stack: stack,
        wifi_controller: wifi_controller,
        in_access_mode: in_access_mode
    }
}
// endregion

async fn get_wifi_settings_from_filesystem<'a>(
    filesystem: &'static Mutex<
        NoopRawMutex,
        Filesystem<LittleFsStorage<'static>>,
    >) -> Option<WifiCredentials> {
    let settings = match load_settings_from_flash(filesystem).await {
        Err(_error) => return None,
        Ok(value) => value
    };

    let authentication_config: AuthenticationMethodConfig = match settings.wifi_auth_type.as_str() {
        "None" => AuthenticationMethodConfig::Open,
        "Wep" => AuthenticationMethodConfig::Wep(settings.wifi_password.try_into().unwrap()),
        "Wpa" => AuthenticationMethodConfig::Wpa(settings.wifi_password.try_into().unwrap()),
        "Wpa2Personal" => AuthenticationMethodConfig::Wpa2Personal(settings.wifi_password.try_into().unwrap()),
        "WpaWpa2Personal" => AuthenticationMethodConfig::WpaWpa2Personal(settings.wifi_password.try_into().unwrap()),
        other => {
            log::warn!("Unsupported WiFi authentication: {}. Returning none.", other);
            return None;
        }
    };

    return Some(WifiCredentials {
        ssid: settings.wifi_ssid.as_str().try_into().unwrap(),
        authentication: authentication_config
    });
}

// region: setup_lidar_hardware
/// Sets up the lidar hardware
fn setup_lidar_hardware(
    gpio1: esp_hal::peripherals::GPIO1<'static>,
    gpio6: esp_hal::peripherals::GPIO6<'static>,
    gpio7: esp_hal::peripherals::GPIO7<'static>,
    i2c0: esp_hal::peripherals::I2C0<'static>) -> (VL53L8CxLidarService, &'static Watch<CriticalSectionRawMutex, LidarReading, 4>){
    // Reset the sensor's I2C interface and select I2C mode.
    let mut sensor_i2c_mode = Output::new(
        gpio1,
        Level::High,
        OutputConfig::default(),
    );
    let delay = Delay::new();
    delay.delay_millis(1);
    sensor_i2c_mode.set_low();
    delay.delay_millis(1);

    let i2c = I2c::new(
        i2c0,
        esp_hal::i2c::master::Config::default()
            .with_frequency(esp_hal::time::Rate::from_khz(100)),
    )
    .unwrap()
    .with_sda(gpio6)
    .with_scl(gpio7);

    let reading_watch = LIDAR_READING.init(Watch::new());

    let mut lidar_service = VL53L8CxLidarService::new(i2c, reading_watch);
    match lidar_service.init() {
        Ok(()) => {},
        Err(err) => {
            match err {
                InitError::DeviceInitFailed { status } => {
                    error!("The initilization of the lidar failed with status {}", status);
                }
                InitError::SettingResolutionFailed { status } => {
                    error!("Error while trying to get the lidar device config (Status: {})", status);
                }
            }
        }
    };

    return (lidar_service, reading_watch);
}
// endregion

// region: get_boot_to_access_point_flag_value
/// Gets the value of the boot flag that tells the system to
/// force the start into the access point mode.
fn get_boot_to_access_point_flag_value() -> bool {
    unsafe {
        return WIFI_BOOT_MODE == FORCE_AP_MAGIC;
    }
}
// endregion

// region: set_boot_to_access_point_flag_value
/// Sets the value of the boot flag that tells the system to
/// force the start into the access point mode.
fn set_boot_to_access_point_flag_value(value: bool) {
    unsafe {
        WIFI_BOOT_MODE = match value {
            false => 0,
            true => FORCE_AP_MAGIC
        };
    }
}
// endregion

// region: led_task
/// This Task controls the RGB-LED and shows the state of the programm
#[embassy_executor::task]
async fn led_task(
    mut channel: Channel<'static, esp_hal::Async, Tx>,
    led_state_manager: &'static Mutex<RawMutex, LedStateManager<ACTIVITY_COUNT>>
) {
    let mut system_state: Option<SystemState> = None;
    let mut dominiant_activity: Option<Activity> = None;

    loop {
        let active_state_and_color = led_state_manager.lock().await.get_active_state_and_color();

        let data = ws2812_data(active_state_and_color.color.r, active_state_and_color.color.g, active_state_and_color.color.b);

        channel
            .transmit(&data)
            .await
            .unwrap();

        if system_state != Some(active_state_and_color.system_state) || dominiant_activity != active_state_and_color.dominant_activity {
            trace!(
                "LED-State has change. New: {} - {:?}", active_state_and_color.system_state, active_state_and_color.dominant_activity);
            system_state = Some(active_state_and_color.system_state);
            dominiant_activity = active_state_and_color.dominant_activity;
        }

        Timer::after(Duration::from_millis(50)).await;
    }
}
// endregion

// region: wifi_task
/// This task continuously tries to connect to WiFi.
/// On disconnect it tries to reconnect.
#[embassy_executor::task]
async fn wifi_task(
    in_access_mode: bool,
    controller: WifiController<'static>,
) -> ! {
    match in_access_mode {
        false => {
            station_wifi_task(controller).await;
        }

        true => {
            access_point_wifi_task(controller).await;
        }
    }
}
// endregion

// region: station_wifi_task
/// This task continuously tries to connect to WiFi.
/// On disconnect it tries to reconnect.
async fn station_wifi_task(
    mut controller: WifiController<'static>
) -> ! {

    loop {
        debug!("Trying to connect to the WiFi network...");

        match controller.connect_async().await {

            Ok(connect_info) => {
                let authmodestr = match connect_info.authmode {
                    esp_radio::wifi::AuthenticationMethod::Dpp => "Dpp",
                    esp_radio::wifi::AuthenticationMethod::None => "None",
                    esp_radio::wifi::AuthenticationMethod::Owe => "Owe",
                    esp_radio::wifi::AuthenticationMethod::WapiPersonal => "WapiPersonal",
                    esp_radio::wifi::AuthenticationMethod::Wep => "Wep",
                    esp_radio::wifi::AuthenticationMethod::Wpa => "Wpa",
                    esp_radio::wifi::AuthenticationMethod::Wpa2Enterprise => "Wpa2Enterprise",
                    esp_radio::wifi::AuthenticationMethod::Wpa2Personal => "Wpa2Personal",
                    esp_radio::wifi::AuthenticationMethod::Wpa2Wpa3Enterprise => "Wpa2Wpa3Enterprise",
                    esp_radio::wifi::AuthenticationMethod::Wpa2Wpa3Personal => "Wpa2Wpa3Personal",
                    esp_radio::wifi::AuthenticationMethod::Wpa3EntSuiteB192Bit => "Wpa3EntSuiteB192Bit",
                    esp_radio::wifi::AuthenticationMethod::Wpa3Enterprise => "Wpa3Enterprise",
                    esp_radio::wifi::AuthenticationMethod::Wpa3ExtPsk => "Wpa3ExtPsk",
                    esp_radio::wifi::AuthenticationMethod::Wpa3ExtPskMixed => "Wpa3ExtPskMixed",
                    esp_radio::wifi::AuthenticationMethod::Wpa3Personal => "Wpa3Personal",
                    esp_radio::wifi::AuthenticationMethod::WpaEnterprise => "WpaEnterprise",
                    esp_radio::wifi::AuthenticationMethod::WpaWpa2Personal => "WpaWpa2Personal",
                    _ => "Unknown"
                };

                info!(
                    "Successfully connected to the Wi-Fi network \
                     (SSID: {}; Authmode: {}).",
                    connect_info.ssid.as_str(),
                    authmodestr
                );

                LED_STATE_MANAGER.lock().await.set_system_state(
                    lidar_fill_state::modules::led_state_manager::SystemState::WifiConnected
                );

                // IMPORTANT: Stay in this loop while connected.
                loop {
                    trace!("Waiting for disconnect or WiFi scan request...");

                    match embassy_futures::select::select(
                        controller.wait_for_disconnect_async(),
                        WIFI_SCAN_REQUEST.wait(),
                    ).await {

                        // WiFi disconnected.
                        embassy_futures::select::Either::First(_) => {
                            info!("WiFi disconnected");

                            LED_STATE_MANAGER.lock().await.set_system_state(
                                lidar_fill_state::modules::led_state_manager::SystemState::WifiLost
                            );

                            break;
                        }

                        // Scan requested by HTTP API.
                        embassy_futures::select::Either::Second(()) => {
                            info!("WiFi scan requested");

                            scan_wifi_networks(&mut controller).await;
                        }
                    }
                }

                // We only get here after an actual disconnect.
                let retry_timeout_duration = Duration::from_secs(2);

                trace!(
                    "Waiting {} before reconnecting...",
                    retry_timeout_duration
                );

                Timer::after(retry_timeout_duration).await;
            }

            Err(connection_error) => {
                let reason = match connection_error {
                    esp_radio::wifi::ConnectionError::Failed(disconnected_info) =>
                        to_string(disconnected_info.reason),

                    esp_radio::wifi::ConnectionError::WifiError(wifi_error) => {
                        match wifi_error {
                            esp_radio::wifi::WifiError::InvalidArguments => "InvalidArguments",
                            esp_radio::wifi::WifiError::InvalidPassword => "InvalidPassword",
                            esp_radio::wifi::WifiError::InvalidSsid => "InvalidSsid",
                            esp_radio::wifi::WifiError::NotConnected => "NotConnected",
                            esp_radio::wifi::WifiError::Other => "Other",
                            esp_radio::wifi::WifiError::OutOfMemory => "OutOfMemory",
                            esp_radio::wifi::WifiError::Unsupported => "Unsupported",
                            _ => "Unknown"
                        }
                    }

                    _ => "Unknown"
                };

                warn!("Error while connecting to WiFi: {}", reason);

                LED_STATE_MANAGER.lock().await.set_system_state(
                    lidar_fill_state::modules::led_state_manager::SystemState::WifiLost
                );

                let wait_duration = Duration::from_secs(5);

                trace!("Waiting {} before retry...", wait_duration);

                Timer::after(wait_duration).await;
            }
        }
    }
}
// endregion

// region: access_point_wifi_task
async fn access_point_wifi_task(mut controller: WifiController<'static>) -> ! {
    info!("WiFi running in Access Point mode");

    LED_STATE_MANAGER.lock().await.set_system_state(
        lidar_fill_state::modules::led_state_manager::SystemState::AccessPointMode
    );

    loop {
        match WIFI_SCAN_REQUEST.wait().await {
            () => {
                info!("Scanning for visible WiFi networks...");

                scan_wifi_networks(&mut controller).await;
            }
        }
    }
}
// endregion

// region: scan_wifi_networks
async fn scan_wifi_networks(
    controller: &mut WifiController<'static>
) {
    let scan_config = ScanConfig::default()
        .with_max(30)
        .with_scan_type(
            ScanTypeConfig::Active {
                min: esp_hal::time::Duration::from_millis(100),
                max: esp_hal::time::Duration::from_millis(300),
            }
        );

    match controller.scan_async(&scan_config).await {
        Ok(wifis) => {
            info!("Found {} WiFi networks", wifis.len());

            *WIFI_SCAN_RESULTS.lock().await = Some(wifis);
        }

        Err(error) => {
            warn!("WiFi scan failed: {:?}", error);
        }
    }
}
// endregion

// region: net_task
/// This Task keeps the network-card running
#[embassy_executor::task]
async fn net_task(
    mut runner: Runner<'static, Interface>) -> ! {

    // This is the actual Embassy network packet pump.
    //
    // It must keep running for TCP/IP to work.
    runner.run().await
}
// endregion

// region: web_server_task
/// This Task keeps the web-server running (observing the port 80 and sending responses)
#[embassy_executor::task]
async fn web_server_task(
    stack: Stack<'static>,
    tcp_buffers: &'static TcpBuffers<TCP_BUFFER_N, TCP_BUFFER_SEND_SIZE, TCP_BUFFER_RECEIVE_SIZE>,
    filesystem: &'static Mutex<
        NoopRawMutex,
        Filesystem<LittleFsStorage<'static>>,
    >,
    file_manager: &'static Mutex<
        NoopRawMutex,
        FileManager,
    >,
    reading_watch: &'static LidarReadingWatch,
    json_response_buffer: &'static LidarJsonResponseBuffer,
    led_state_manager: &'static Mutex<RawMutex, LedStateManager<ACTIVITY_COUNT>>,
    in_access_mode: bool
) -> ! {
    info!("HTTP server starting on port 80...");

    loop {
        trace!("Waiting for HTTP connections...");
        let tcp = Tcp::new(stack, tcp_buffers);

        let acceptor = match tcp.bind("0.0.0.0:80".parse().unwrap()).await {
            Ok(acceptor) => acceptor,
            Err(error) => {
                error!("HTTP bind failed: {:?}", error);
                Timer::after(Duration::from_secs(1)).await;
                continue;
            }
        };

        let mut server = DefaultServer::new();

        match server
            .run_with_socket_queue::<_, _, RUN_WEBSERVER_WITH_SOCKETS>(
                None,
                acceptor,
                HttpHandler {
                    filesystem,
                    file_manager,
                    reading_watch, 
                    json_response_buffer,
                    led_state_manager,
                    in_access_mode
                },
            )
            .await
        {
            Ok(()) => warn!("HTTP server stopped; restarting..."),
            Err(error) => {
                error!("HTTP server error: {:?}", error);
                Timer::after(Duration::from_millis(100)).await;
            }
        }

        Timer::after(Duration::from_secs(1)).await;
    }
}
// endregion

// region: boot_button_watch_task
/// This task watches the press state of the boot button.
/// 
/// If the boot button is held for 10s the system will restart into
/// access point mode.
#[embassy_executor::task]
async fn boot_button_watch_task(
    boot_button: esp_hal::gpio::Input<'static>,
    led_state_manager: &'static Mutex<RawMutex, LedStateManager<ACTIVITY_COUNT>>) -> ! {
    info!("Watching the boot button...");

    loop {
        // Wait until button is pressed.
        if boot_button.is_low() {
            info!("BOOT button pressed");

            let mut pressed_duration = 0;

            // Measure how long it remains pressed.
            while boot_button.is_low() {
                match led_state_manager.lock().await.add_activity(Activity::BootButtonPressed, Some(1000)) {
                    Ok(()) => (),
                    Err(_error) => ()
                }
                Timer::after_millis(BUTTON_POLL_INTERVAL_MS).await;
                pressed_duration += BUTTON_POLL_INTERVAL_MS;

                if pressed_duration >= BOOT_HOLD_DURATION_MS {
                    info!("BOOT held for 10 seconds. Restarting in AP mode!");

                    set_boot_to_access_point_flag_value(true);

                    esp_hal::system::software_reset();
                }
            }

            info!("BOOT button released after {} ms", pressed_duration);
        }

        Timer::after_millis(BUTTON_POLL_INTERVAL_MS).await;
    }
}
// endregion

// region: save_history_data_task
/// This task saves history data periodically
#[embassy_executor::task]
async fn save_history_data_task(
    filesystem: &'static Mutex<
        NoopRawMutex,
        Filesystem<LittleFsStorage<'static>>,
    >,
    reading_watch: &'static LidarReadingWatch) -> ! {
    info!("save_history_data_task > Running loop for saving history data...");
    Timer::after_secs(30).await;
    let mut first_cylce = true;

    loop {
        if first_cylce == false {
            const SECONDS_BETWEEN: u64 = 3600;
            debug!("save_history_data_task > Waiting {}s before saving the next history data...", SECONDS_BETWEEN);
            Timer::after_secs(SECONDS_BETWEEN).await;
        }

        first_cylce = false;

        info!("save_history_data_task > Collecting the current data and saving it in the history data...");

        debug!("get_container_mesh_data > Getting the settings from the disk...");
        let settings = match load_settings_from_flash(filesystem).await {
            Ok(value) => value,
            Err(_error) => {
                error!("save_history_data_task > Error while loading the settings. Skipping the saving of history data for this cycle...");
                
                Timer::after_secs(3600).await;
                continue;
            }
        };
        trace!("get_container_mesh_data > Settings received.");

        debug!("get_container_mesh_data > Getting the last lidar reading...");
        let mut receiver = match reading_watch.receiver() {
            Some(value) => value,
            None => {
                error!("save_history_data_task > Couldn't enter the lidar reader mutex. Skipping the saving of history data for this cycle...");
                continue
            }
        };
        trace!("get_container_mesh_data > Lidar reading received.");

        let lidar_reading = receiver.get().await;

        debug!("get_container_mesh_data > Getting the container fill data...");
        let data = match get_container_mesh_data(filesystem, reading_watch, &settings).await {
            Ok(value) => value,
            Err(error) => match error {
                CalculateMeshDataError::IoError { error } => {
                    error!("save_history_data_task > IoError while saving the history data: {}", error);
                    continue;
                },
                CalculateMeshDataError::ContainerMissingIndecies => {
                    error!("save_history_data_task > Error ContainerMissingIndecies while saving the history data.");
                    continue;
                },
                CalculateMeshDataError::GlbParseError { error } => {
                    error!("save_history_data_task > GlbParseError while saving the history data: {}", error);
                    continue;
                },
                CalculateMeshDataError::MeshCutError => {
                    error!("save_history_data_task > Error MeshCutError while saving the history data.");
                    continue;
                },
                CalculateMeshDataError::ReaderMutexFull => {
                    error!("save_history_data_task > Error ReaderMutexFull while saving the history data.");
                    continue;
                }
            }
        };
        trace!("get_container_mesh_data > Container data received.");

        let distance_to_ceiling_m = match data.distance_to_ceiling_m {
            None => 0.0,
            Some(value) => value
        };
        let distance_to_floor_m = match data.distance_to_floor_m {
            None => 0.0,
            Some(value) => value
        };

        debug!("get_container_mesh_data > Saving the history data...");
        match save_history_data_point(
            filesystem,
            DataPoint {
                timestamp: lidar_reading.last_read_timestamp,
                volume_m3: half::f16::from_f64(data.volume_m3),
                distance_to_ceiling: half::f16::from_f32(distance_to_ceiling_m),
                distance_to_floor: half::f16::from_f32(distance_to_floor_m),
                sensor_temperature_celcius: half::f16::from_f32(lidar_reading.silicon_temp_degc as f32)
            }
        ).await {
            Ok(()) => (),
            Err(error) => match error {
                lidar_fill_state::modules::http_history_data_handlers::SaveHistoryDataError::CreateFolderError { error } => error!(
                    "save_history_data_task > Error while saving the history data. Folder for the data couldn't be created: {}",
                    error
                ),
                lidar_fill_state::modules::http_history_data_handlers::SaveHistoryDataError::DataWrittenPartially { expected_byte_count, written_byte_count } => error!(
                    "save_history_data_task > Error while saving the history data. Header for the new history data file wasn't written completly (expected_byte_count: {}; written_byte_count: {}).",
                    expected_byte_count,
                    written_byte_count
                ),
                lidar_fill_state::modules::http_history_data_handlers::SaveHistoryDataError::FileOpenError { error } => error!(
                    "save_history_data_task > Error while saving the history data. Couldn't open the history file: {}",
                    error
                ),
                lidar_fill_state::modules::http_history_data_handlers::SaveHistoryDataError::FilePathError { error } => error!(
                    "save_history_data_task > Error while saving the history data. Couldn't form the path for the history file: {}",
                    error
                ),
                lidar_fill_state::modules::http_history_data_handlers::SaveHistoryDataError::WriteDataError { error } => error!(
                    "save_history_data_task > Error while saving the history data. Couldn't write the data to the history file: {}",
                    error
                ),
                lidar_fill_state::modules::http_history_data_handlers::SaveHistoryDataError::WriteHeaderError { error } => error!(
                    "save_history_data_task > Error while saving the history data. Couldn't write the header to the history file: {}",
                    error
                )
            }
        };
        trace!("get_container_mesh_data > History data saved.");
    }
}
// endregion

// region: dhcp_server_task
#[embassy_executor::task]
async fn dhcp_server_task(
    stack: Stack<'static>,
    ip: Ipv4Addr,
) {
    use edge_dhcp::{
        io::{self, DEFAULT_SERVER_PORT},
        server::{Server, ServerOptions},
    };
    use edge_nal::UdpBind;

    let mut buffer = [0u8; 1500];
    let mut gateways = [Ipv4Addr::UNSPECIFIED];

    let buffers = UdpBuffers::<3, 1024, 1024, 10>::new();
    let udp = Udp::new(stack, &buffers);

    let mut socket = udp
        .bind(SocketAddr::V4(SocketAddrV4::new(
            Ipv4Addr::UNSPECIFIED,
            DEFAULT_SERVER_PORT,
        )))
        .await
        .unwrap();

    let mut server = Server::<_, 64>::new_with_et(ip);

    let options = ServerOptions::new(
        ip,
        Some(&mut gateways),
    );

    loop {
        if let Err(error) = io::server::run(
            &mut server,
            &options,
            &mut socket,
            &mut buffer,
        ).await {
            warn!("DHCP server error: {:?}", error);
        }

        Timer::after_millis(500).await;
    }
}
// endregion

// region: ws2812_data
/// Generates the RMT data for a WS2812.
///
/// The LED expects:
///
///     G R B
///
/// rather than:
///
///     R G B
///
/// Each color consists of 8 bits:
///
///     8 + 8 + 8 = 24 bits
///
/// We therefore need:
///
///     24 PulseCodes for the color
///     1  PulseCode for the reset/latch
///
/// Total:
///
///     25 PulseCodes
fn ws2812_data(
    r: u8,
    g: u8,
    b: u8,
) -> [PulseCode; 25] {

    // WS2812 uses GRB ordering.
    let bytes = [
        g,
        r,
        b,
    ];

    // Allocate space for:
    //
    // 24 color bits
    // + 1 reset pulse
    //
    let mut data = [
        PulseCode::default();
        25
    ];


    let mut bit = 0;


    // --------------------------------------------------------
    // Encode the 24 color bits
    // --------------------------------------------------------

    while bit < 24 {

        // Determine which color byte we're currently in.
        //
        // 0..7   = G
        // 8..15  = R
        // 16..23 = B
        //
        let byte = bytes[bit / 8];


        // Select the individual bit.
        //
        // 0x80 = 10000000
        //
        // The mask moves from the most significant bit
        // to the least significant bit.
        //
        let mask = 0x80 >> (bit % 8);


        if byte & mask != 0 {

            // ------------------------------------------------
            // Bit = 1
            //
            // 80 MHz RMT:
            //
            // 64 ticks HIGH = 800 ns
            // 36 ticks LOW  = 450 ns
            // ------------------------------------------------

            data[bit] = PulseCode::new(
                Level::High,
                64,
                Level::Low,
                36,
            );

        } else {

            // ------------------------------------------------
            // Bit = 0
            //
            // 32 ticks HIGH = 400 ns
            // 68 ticks LOW  = 850 ns
            // ------------------------------------------------

            data[bit] = PulseCode::new(
                Level::High,
                32,
                Level::Low,
                68,
            );
        }


        bit += 1;
    }


    // --------------------------------------------------------
    // Reset / latch
    // --------------------------------------------------------
    //
    // The LED needs the data line LOW for at least ~50 us
    // before it applies the received color.
    //
    // 4000 RMT ticks × 12.5 ns
    //
    // = 50 us
    //

    data[24] = PulseCode::new(
        Level::Low,
        4000,
        Level::Low,
        0,
    );


    data
}
// endregion

// region: struct NetworkComponents
struct NetworkComponents<'a> {
    runner: Runner<'static, Interface>,
    wifi_controller: WifiController<'a>,
    stack: Stack<'a>,
    in_access_mode: bool
}
// endregion

// region: struct WifiCredentials
struct WifiCredentials {
    ssid: String<50>,
    authentication: AuthenticationMethodConfig
}
// endregion

// region: init_filesystem
fn init_filesystem(
    flash: esp_hal::peripherals::FLASH<'static>,
) -> Filesystem<LittleFsStorage<'static>> {
    let storage_partition_start_index = u32::from_str_radix(
        STORAGE_PARTITION_START_INDEX.trim_start_matches("0x"),
        16,
    )
    .unwrap();

    let storage = LittleFsStorage::new(
        FlashStorage::new(flash),
        STORAGE_BLOCK_SIZE,
        storage_partition_start_index
    );

    let mut config = Config::new(
        STORAGE_BLOCK_SIZE,
        STORAGE_BLOCK_COUNT,
    );
    config.cache_size = FILE_SYSTEM_CACHE_SIZE;

    match Filesystem::mount(storage, config) {
        Ok(filesystem) => {
            info!("LittleFS mounted successfully!");
            filesystem
        }

        Err((littlefs_rust::Error::Corrupt, mut storage)) => {
            warn!("LittleFS is corrupt or unformatted. Formatting...");

            let mut format_config = Config::new(
                STORAGE_BLOCK_SIZE,
                STORAGE_BLOCK_COUNT,
            );
            format_config.cache_size = FILE_SYSTEM_CACHE_SIZE;

            Filesystem::format(
                &mut storage,
                &format_config,
            )
            .expect("LittleFS format failed");

            Filesystem::mount(storage, format_config)
                .map_err(|(error, _)| error)
                .expect("LittleFS mount after format failed")
        }

        Err((error, _)) => {
            panic!("LittleFS mount failed: {:?}", error);
        }
    }
}
// endregion

static FILESYSTEM: StaticCell<
    Mutex<NoopRawMutex, Filesystem<LittleFsStorage<'static>>>
> = StaticCell::new();
static FILE_MANAGER: StaticCell<Mutex<NoopRawMutex, FileManager>> = StaticCell::new();

// region: log_heap_usage
fn log_heap_usage() {
    let used = esp_alloc::HEAP.used();
    let free = esp_alloc::HEAP.free();
    let mut total = used + free;
    
    if total == 0 {
        total = 1;
    }

    info!(
        "Heap: used={} B, free={} B, total={} B ({}%)",
        used,
        free,
        total,
        used * 100 / total
    );
}
// endregion

// region: log_static_sizes
fn log_static_sizes() {
    info!(
        "Static sizes: StackResources={} B, TcpBuffers={} B, Filesystem={} B",
        size_of::<StackResources<4>>(),
        size_of::<TcpBuffers<1, 512, 512>>(),
        size_of::<Filesystem<LittleFsStorage<'static>>>(),
    );
}
// endregion

// region: to_string
fn to_string(enum_to_format: esp_radio::wifi::DisconnectReason) -> &'static str{
    return match enum_to_format {
        DisconnectReason::AccessPointInitiatedDisassociation => "AccessPointInitiatedDisassociation",
        DisconnectReason::AccessPointTsfReset => "AccessPointTsfReset",
        DisconnectReason::AkmpInvalid => "AkmpInvalid",
        DisconnectReason::AlterativeChannelOccupied => "AlterativeChannelOccupied",
        DisconnectReason::AssociationComebackTimeTooLong => "AssociationComebackTimeTooLong",
        DisconnectReason::AssociationFailed => "AssociationFailed",
        DisconnectReason::AssociationLeave => "AssociationLeave",
        DisconnectReason::AssociationNotAuthenticated => "AssociationNotAuthenticated",
        DisconnectReason::AssociationTooMany => "AssociationTooMany",
        DisconnectReason::AuthenticationExpired => "AuthenticationExpired",
        DisconnectReason::AuthenticationFailed => "AuthenticationFailed",
        DisconnectReason::AuthenticationLeave => "AuthenticationLeave",
        DisconnectReason::BadCipherOrAkm => "BadCipherOrAkm",
        DisconnectReason::BeaconTimeout => "BeaconTimeout",
        DisconnectReason::BssTransitionDisassociated => "BssTransitionDisassociated",
        DisconnectReason::CipherSuiteRejected => "CipherSuiteRejected",
        DisconnectReason::Class2FrameFromNonAuthenticatedStation => "Class2FrameFromNonAuthenticatedStation",
        DisconnectReason::Class3FrameFromNonAssociatedStation => "Class3FrameFromNonAssociatedStation",
        DisconnectReason::ConnectionFailed => "ConnectionFailed",
        DisconnectReason::DisassociatedDueToInactivity => "DisassociatedDueToInactivity",
        DisconnectReason::DisassociatedPowerCapabilityBad => "DisassociatedPowerCapabilityBad",
        DisconnectReason::DisassociatedUnsupportedChannel => "DisassociatedUnsupportedChannel",
        DisconnectReason::EndBlockAck => "EndBlockAck",
        DisconnectReason::ExceededTxOp => "ExceededTxOp",
        DisconnectReason::FourWayHandshakeTimeout => "FourWayHandshakeTimeout",
        DisconnectReason::GroupCipherInvalid => "GroupCipherInvalid",
        DisconnectReason::GroupKeyUpdateTimeout => "GroupKeyUpdateTimeout",
        DisconnectReason::IeIn4wayDiffers => "IeIn4wayDiffers",
        DisconnectReason::IeInvalid => "IeInvalid",
        DisconnectReason::InvalidFtActionFrameCount => "InvalidFtActionFrameCount",
        DisconnectReason::InvalidFte => "InvalidFte",
        DisconnectReason::InvalidMde => "InvalidMde",
        DisconnectReason::InvalidPmkid => "InvalidPmkid",
        DisconnectReason::InvalidRsnIeCapabilities => "InvalidRsnIeCapabilities",
        DisconnectReason::MicFailure => "MicFailure",
        DisconnectReason::MissingAcks => "MissingAcks",
        DisconnectReason::NoAccessPointFound => "NoAccessPointFound",
        DisconnectReason::NoAccessPointFoundInAuthmodeThreshold => "NoAccessPointFoundInAuthmodeThreshold",
        DisconnectReason::NoAccessPointFoundInRssiThreshold => "NoAccessPointFoundInRssiThreshold",
        DisconnectReason::NoAccessPointFoundWithCompatibleSecurity => "NoAccessPointFoundWithCompatibleSecurity",
        DisconnectReason::NoSspRoamingAgreement => "NoSspRoamingAgreement",
        DisconnectReason::NotAuthorizedThisLocation => "NotAuthorizedThisLocation",
        DisconnectReason::NotEnoughBandwidth => "NotEnoughBandwidth",
        DisconnectReason::PairwiseCipherInvalid => "PairwiseCipherInvalid",
        DisconnectReason::PeerInitiated => "PeerInitiated",
        DisconnectReason::SaQueryTimeout => "SaQueryTimeout",
        DisconnectReason::ServiceChangePercludesTs => "ServiceChangePercludesTs",
        DisconnectReason::SspRequestedDisassociation => "SspRequestedDisassociation",
        DisconnectReason::StationLeaving => "StationLeaving",
        DisconnectReason::TdlsPeerUnreachable => "TdlsPeerUnreachable",
        DisconnectReason::TdlsUnspecified => "TdlsUnspecified",
        DisconnectReason::TransmissionLinkEstablishmentFailed => "TransmissionLinkEstablishmentFailed",
        DisconnectReason::UnknownBlockAck => "UnknownBlockAck",
        DisconnectReason::UnspecifiedQos => "UnspecifiedQos",
        DisconnectReason::UnsupportedRsnIeVersion => "UnsupportedRsnIeVersion",
        DisconnectReason::_802_1xAuthenticationFailed => "_802_1xAuthenticationFailed",
        _ => "Unknown"
    }
}
// endregion

// region: sensor_task
#[embassy_executor::task]
async fn sensor_task(mut lidar_service: VL53L8CxLidarService) {
    LIDAR_RUN_STATE.store(true, Ordering::Relaxed);

    loop {
        let should_run = LIDAR_RUN_STATE.load(Ordering::Relaxed);

        if lidar_service.is_running != should_run {
            match should_run {
                true => {
                    match lidar_service.start_ranging() {
                        Ok(()) => info!("VL53L8CX ranging started"),
                        Err(error) => {
                            match error {
                                StartRangingError::NotInitilized => {
                                    error!("Couldn't start rainging. The lidar is not initialize.");
                                    return;
                                }
                                StartRangingError::StartRangingFailed { status } => {
                                    error!("Error while starting the ranging in the lidar (Status: {})", status);
                                    return;
                                }
                            }
                        }
                    };
                }
                false => {
                    match lidar_service.stop_ranging() {
                        Ok(()) => info!("VL53L8CX ranging stopped"),
                        Err(error) => {
                            match error {
                                StopRangingError::NotInitilized => {
                                    error!("Couldn't stop rainging. The lidar is not initialize.");
                                    return;
                                }
                                StopRangingError::StopRangingFailed { status } => {
                                    error!("Error while stopping the ranging in the lidar (Status: {})", status);
                                    return;
                                }
                            }
                        }
                    };
                }
            }
        }

        if lidar_service.is_running {
            match lidar_service.check_for_new_data().await {
                Ok(_) => {},
                Err(error) => {
                    match error {
                        CheckForNewDataError::NotInitilized => {
                            error!("Couldn't check for new lidar data. The lidar is not initialize.");
                        },
                        CheckForNewDataError::ReadyError { status } => {
                            error!("While checking if the lidar is ready it returned Status {}", status);
                        },
                        CheckForNewDataError::DataError { status } => {
                            error!("While reading lidar data it returned Status {}", status);
                        }
                    }
                }
            }
        }

        Timer::after(Duration::from_millis(20)).await;
    }
}
// endregion

// region: mdns_task
#[embassy_executor::task]
pub async fn mdns_task(stack: Stack<'static>) -> ! {
    loop {
        match run_mdns(&stack).await {
            Ok(()) => warn!("mDNS responder exited"),
            Err(error) => error!("mDNS responder failed: {:?}", error),
        }

        Timer::after(Duration::from_secs(2)).await;
    }
}
// endregion

// region: run_mdns
async fn run_mdns(
    stack: &Stack<'static>,
) -> Result<(), MdnsIoError<edge_nal_embassy::UdpError>> {
    let config = stack
        .config_v4()
        .expect("mDNS started before DHCP configuration");

    let ip = config.address.address();

    info!("Starting mDNS for esp32-sensor.local at {}", ip);

    let buffers = MDNS_UDP_BUFFERS.init(UdpBuffers::new());
    let udp = Udp::new(*stack, buffers);

    let mut socket = io::bind(
        &udp,
        IPV4_DEFAULT_SOCKET,
        Some(Ipv4Addr::UNSPECIFIED),
        Some(0),
    )
    .await?;

    let (recv, send) = socket.split();

    let host = Host {
        hostname: MDNS_HOSTNAME,
        ipv4: ip,
        ipv6: Ipv6Addr::UNSPECIFIED,
        ttl: Ttl::from_secs(MDNS_TTL_SECONDS),
    };

    let recv_buf =
        VecBufAccess::<NoopRawMutex, MDNS_BUFFER_SIZE>::new();
    let send_buf =
        VecBufAccess::<NoopRawMutex, MDNS_BUFFER_SIZE>::new();

    let signal = Signal::<NoopRawMutex, ()>::new();

    let mdns = io::Mdns::new(
        Some(Ipv4Addr::UNSPECIFIED),
        Some(0),
        recv,
        send,
        recv_buf,
        send_buf,
        Rng::new(),
        &signal,
    );

    mdns.run(HostAnswersMdnsHandler::new(&host)).await
}
// endregion

// region: ntp_task
#[embassy_executor::task]
pub async fn ntp_task(stack: Stack<'static>) -> ! {
    loop {
        match sync_time_from_ntp(stack).await {
            Ok(ntp_result) => {
                CLOCK.set_unix_time(ntp_result.seconds, 0).await;
                log::info!("Clock synchronized: {}", ntp_result.seconds);
            }
            Err(err) => match err {
                NtpError::NoGateway => log::warn!("NTP could not be received beause the networkstack has no gateway to get it from."),
                NtpError::UdpBindFailed { error } => log::warn!(
                    "NTP couldn't be get because udp bind failed: {}",
                    match error {
                        embassy_net::udp::BindError::NoRoute => "NoRoute",
                        embassy_net::udp::BindError::InvalidState => "InvalidState"
                    }),
                NtpError::GetTimeError { error } => {
                    let error_enum_string = match error {
                        sntpc::Error::IncorrectOriginTimestamp => "IncorrectOriginTimestamp",
                        sntpc::Error::IncorrectMode => "IncorrectMode",
                        sntpc::Error::UnsynchronizedClock => "UnsynchronizedClock",
                        sntpc::Error::InvalidTimestamp => "InvalidTimestamp",
                        sntpc::Error::ExcessiveRootDistance => "ExcessiveRootDistance",
                        sntpc::Error::BackwardReferenceTimestamp => "BackwardReferenceTimestamp",
                        sntpc::Error::IncorrectResponseVersion => "IncorrectResponseVersion",
                        sntpc::Error::IncorrectStratumHeaders => "IncorrectStratumHeaders",
                        sntpc::Error::IncorrectPayload => "IncorrectPayload",
                        sntpc::Error::Network => "Network",
                        sntpc::Error::AddressResolve => "AddressResolve",
                        sntpc::Error::ResponseAddressMismatch => "ResponseAddressMismatch",
                        sntpc::Error::KissOfDeath(_) => "KissOfDeath",
                        _ => "Unkown error"
                    };
                    
                    log::warn!("NTP couldn't be recevied because an error occured: {}", error_enum_string);
                }
            }
        }

        Timer::after(Duration::from_secs(60 * 5)).await;
    }
}
// endregion

/// The errors that can happen when NTP tryies to get the network time
enum NtpError {
    UdpBindFailed { error: embassy_net::udp::BindError },

    /// The networkstack has no gateway
    NoGateway,

    /// Error while getting the timestamp from the NTP-Server
    GetTimeError { error: sntpc::Error }
}

// region: sync_time_from_ntp
/// Gets the network time form the getway server
async fn sync_time_from_ntp(
    stack: Stack<'static>,
) -> Result<sntpc::NtpResult, NtpError> {
    const UDP_BUF_SIZE: usize = 1024;
    const UDP_PACKET_COUNT: usize = 4;

    let mut rx_meta = [PacketMetadata::EMPTY; UDP_PACKET_COUNT];
    let mut tx_meta = [PacketMetadata::EMPTY; UDP_PACKET_COUNT];

    let mut rx_buf = [0u8; UDP_BUF_SIZE];
    let mut tx_buf = [0u8; UDP_BUF_SIZE];

    let mut socket = UdpSocket::new(
        stack,
        &mut rx_meta,
        &mut rx_buf,
        &mut tx_meta,
        &mut tx_buf,
    );
    match socket.bind(0) {
        Ok(value) => value,
        Err(error) => return Err(NtpError::UdpBindFailed { error })
    };

    let socket = UdpSocketWrapper::from(socket);

    let context = NtpContext::new(
        EmbassyTimestampGenerator::default(),
    );

    let gateway_address: Ipv4Addr = match stack.config_v4() {
        None => return Err(NtpError::NoGateway),
        Some(value) => match value.gateway {
            None => return Err(NtpError::NoGateway),
            Some(ip) => ip
        }
    };
 
    let server: SocketAddr = SocketAddr::V4(SocketAddrV4::new(
        gateway_address,
        123,
    ));

    return get_time(server, &socket, context).await.map_err(|error| NtpError::GetTimeError { error });
}
// endregion

#[allow(non_snake_case)]
struct RemainingPeripherals<'a> {
    RMT: esp_hal::peripherals::RMT<'a>,
    GPIO1: esp_hal::peripherals::GPIO1<'a>,
    GPIO6: esp_hal::peripherals::GPIO6<'a>,
    GPIO7: esp_hal::peripherals::GPIO7<'a>,
    GPIO8: esp_hal::peripherals::GPIO8<'a>,
    GPIO9: esp_hal::peripherals::GPIO9<'a>,
    WIFI: esp_hal::peripherals::WIFI<'a>,
    I2C0: esp_hal::peripherals::I2C0<'a>,
    FLASH: esp_hal::peripherals::FLASH<'a>
}
#![no_std]
#![no_main]

use core::{fmt::Write, panic::PanicInfo};

use cyw43::JoinOptions;
use cyw43_pio::{PioSpi, RM2_CLOCK_DIVIDER};
use cyw43_setup::{CLM, FW, NVRAM};
use embassy_executor::Spawner;
use embassy_net::{Config, StackResources, tcp::TcpSocket};
use embassy_rp::{
    bind_interrupts,
    clocks::RoscRng,
    dma,
    gpio::{Level, Output},
    peripherals::{DMA_CH0, PIO0, USB},
    pio::{InterruptHandler, Pio},
    usb::{self, Driver},
};
use embassy_sync::{blocking_mutex::raw::ThreadModeRawMutex, mutex::Mutex};
use embassy_time::{Duration, Timer, with_timeout};
use embassy_usb::{
    UsbDevice,
    class::cdc_acm::{CdcAcmClass, State},
};
use embedded_io_async::Write as OtherWrite;
use heapless::String;
use static_cell::StaticCell;

const WIFI_NETWORK: &str = env!("WIFI_SSID");
const WIFI_PASSWORD: &str = env!("WIFI_PASSWORD");

const PORT_NUMBER: u16 = 8080;
static MUTEX: Mutex<ThreadModeRawMutex, u32> = Mutex::new(0);

bind_interrupts!(struct Irqs {
    PIO0_IRQ_0 => InterruptHandler<PIO0>;
    DMA_IRQ_0 => dma::InterruptHandler<DMA_CH0>;
    USBCTRL_IRQ => usb::InterruptHandler<USB>;
});

#[embassy_executor::task]
async fn cyw43_task(
    runner: cyw43::Runner<'static, cyw43::SpiBus<Output<'static>, PioSpi<'static, PIO0, 0>>>,
) -> ! {
    runner.run().await
}

#[embassy_executor::task]
async fn net_task(mut runner: embassy_net::Runner<'static, cyw43::NetDriver<'static>>) -> ! {
    runner.run().await
}

#[embassy_executor::task]
async fn usb_task(mut usb: UsbDevice<'static, Driver<'static, USB>>) -> ! {
    usb.run().await
}

#[embassy_executor::main]
async fn main_task(spawner: Spawner) {
    let p = embassy_rp::init(Default::default());
    let mut rng = RoscRng;
    let driver = Driver::new(p.USB, Irqs);

    // To make flashing faster for development, you may want to flash the firmwares independently
    // at hardcoded addresses, instead of baking them into the program with `include_bytes!`:
    //     probe-rs download ../../cyw43-firmware/43439A0.bin --binary-format bin --chip RP235x --base-address 0x10100000
    //     probe-rs download ../../cyw43-firmware/43439A0_clm.bin --binary-format bin --chip RP235x --base-address 0x10140000
    // let fw = unsafe { core::slice::from_raw_parts(0x10100000 as *const u8, 230321) };
    // let clm = unsafe { core::slice::from_raw_parts(0x10140000 as *const u8, 4752) };

    let pwr = Output::new(p.PIN_23, Level::Low);
    let cs = Output::new(p.PIN_25, Level::High);
    let mut pio = Pio::new(p.PIO0, Irqs);
    let spi = PioSpi::new(
        &mut pio.common,
        pio.sm0,
        // SPI communication won't work if the speed is too high, so we use a divider larger than `DEFAULT_CLOCK_DIVIDER`.
        // See: https://github.com/embassy-rs/embassy/issues/3960.
        RM2_CLOCK_DIVIDER,
        pio.irq0,
        cs,
        p.PIN_24,
        p.PIN_29,
        dma::Channel::new(p.DMA_CH0, Irqs),
    );

    let mut config = embassy_usb::Config::new(0x16c0, 0x27dd);
    config.manufacturer = Some("Fake company");
    config.product = Some("Serial port");
    config.serial_number = Some("TEST");
    config.max_power = 100;
    config.max_packet_size_0 = 64;

    static CONFIG_DESCRIPTOR: StaticCell<[u8; 256]> = StaticCell::new();
    static BOS_DESCRIPTOR: StaticCell<[u8; 256]> = StaticCell::new();
    static CONTROL_BUF: StaticCell<[u8; 64]> = StaticCell::new();
    let mut builder = embassy_usb::Builder::new(
        driver,
        config,
        CONFIG_DESCRIPTOR.init([0; 256]),
        BOS_DESCRIPTOR.init([0; 256]),
        &mut [],
        CONTROL_BUF.init([0; 64]),
    );
    static CDC_STATE: StaticCell<State> = StaticCell::new();
    let state = CDC_STATE.init(State::new());
    let mut serial = CdcAcmClass::new(&mut builder, state, 64);
    let usb = builder.build();
    spawner.spawn(usb_task(usb).unwrap());

    static STATE: StaticCell<cyw43::State> = StaticCell::new();
    let state = STATE.init(cyw43::State::new());
    let (net_device, mut control, runner) = cyw43::new(state, pwr, spi, &FW, &NVRAM).await;
    spawner.spawn(cyw43_task(runner).unwrap());

    control.init(CLM).await;
    control
        .set_power_management(cyw43::PowerManagementMode::PowerSave)
        .await;

    let config = Config::dhcpv4(Default::default());
    let seed = rng.next_u64();

    static RESOURCES: StaticCell<StackResources<3>> = StaticCell::new();
    let (stack, runner) = embassy_net::new(
        net_device,
        config,
        RESOURCES.init(StackResources::new()),
        seed,
    );
    spawner.spawn(net_task(runner).unwrap());

    if with_timeout(Duration::from_millis(30_000), async {
        loop {
            if control
                .join(WIFI_NETWORK, JoinOptions::new(WIFI_PASSWORD.as_bytes()))
                .await
                .is_ok()
            {
                break;
            }
        }
    })
    .await
    .is_err()
    {
        // If the link fails, blink the LED once
        control.gpio_set(0, true).await;
        Timer::after(Duration::from_millis(500)).await;
        control.gpio_set(0, false).await;
    }

    stack.wait_link_up().await;
    stack.wait_config_up().await;

    // If the link succeeds, blink the LED twice and quickly
    control.gpio_set(0, true).await;
    Timer::after(Duration::from_millis(250)).await;
    control.gpio_set(0, false).await;
    Timer::after(Duration::from_millis(250)).await;
    control.gpio_set(0, true).await;
    Timer::after(Duration::from_millis(250)).await;
    control.gpio_set(0, false).await;

    // Unlike FreeRTOS with lwIP, in embassy-net YOU manage the TX and RX buffers
    // This makes multithreading more difficult because a TcpSocket borrows those buffers
    // With that said, it's possible to have priority-based tasking in embassy:
    // https://github.com/embassy-rs/embassy/blob/main/examples/rp235x/src/bin/multiprio.rs
    // Note: tasks within an executor at some priority level are still cooperative
    let mut rx_buffer = [0; 4096];
    let mut tx_buffer = [0; 4096];

    let mut client_message_bytes = [0; 1024];
    loop {
        let mut socket = TcpSocket::new(stack, &mut rx_buffer, &mut tx_buffer);
        // Without a timeout, a client that connects and never sends anything
        // would block this (single-connection) server forever
        socket.set_timeout(Some(Duration::from_secs(10)));
        if socket.accept(PORT_NUMBER).await.is_err() {
            continue;
        }

        // Errors only affect this connection; never panic, since the panic
        // handler halts the whole board
        let _ = serve(&mut socket, &mut serial, &mut client_message_bytes).await;

        // Send FIN and wait for it to go out before the socket is dropped;
        // if the peer is gone, reset the connection instead
        socket.close();
        if !matches!(
            with_timeout(Duration::from_secs(5), socket.flush()).await,
            Ok(Ok(()))
        ) {
            socket.abort();
        }
    }
}

/// Reads one request from `socket` and answers it. Any error just ends this
/// connection; the caller closes the socket either way.
async fn serve(
    socket: &mut TcpSocket<'_>,
    serial: &mut CdcAcmClass<'static, Driver<'static, USB>>,
    client_message_bytes: &mut [u8],
) -> Result<(), ()> {
    let n = socket.read(client_message_bytes).await.map_err(|_| ())?;
    if n == 0 {
        return Err(());
    }
    // Only look at the bytes received for THIS request
    let client_message = str::from_utf8(&client_message_bytes[..n]).map_err(|_| ())?;
    let request_line = match client_message.split_once("\r\n") {
        Some((request_line, _)) => request_line,
        None => client_message,
    };
    // Only accepting HTTP GET requests
    if !request_line.starts_with("GET") {
        return Err(());
    }

    // Log the request line over USB serial, truncated to fit one 64-byte
    // packet. Skip it when no terminal is attached instead of waiting for one,
    // and don't let a stalled host block the server.
    if serial.dtr() {
        let mut end = request_line.len().min(63);
        while !request_line.is_char_boundary(end) {
            end -= 1;
        }
        let mut req_line = String::<64>::new();
        let _ = writeln!(req_line, "{}", &request_line[..end]);
        let _ = with_timeout(
            Duration::from_millis(100),
            serial.write_packet(req_line.as_bytes()),
        )
        .await;
    }

    // Where a separate thread would have started:

    let mut server_message = [0; 512];
    let mut content = [0; 128];

    if let Ok(mut guard) = with_timeout(Duration::from_millis(10), MUTEX.lock()).await {
        *guard += 1;
    }

    const REQUEST_LINE: &[u8; 17] = b"HTTP/1.1 200 OK\r\n";
    const REQUEST_LINE_SIZE: usize = size_of_val(REQUEST_LINE);
    server_message
        .first_chunk_mut::<REQUEST_LINE_SIZE>()
        .unwrap()
        .copy_from_slice(REQUEST_LINE);

    let (_, rest) = server_message
        .split_first_chunk_mut::<REQUEST_LINE_SIZE>()
        .unwrap();
    const SERVER: &[u8; 31] = b"Server: Raspberry Pi Pico 2 W\r\n";
    const SERVER_SIZE: usize = size_of_val(SERVER);
    rest.first_chunk_mut::<SERVER_SIZE>()
        .unwrap()
        .copy_from_slice(SERVER);
    let (_, rest) = rest.split_first_chunk_mut::<SERVER_SIZE>().unwrap();
    const LAST_MODIFIED: &[u8; 46] = b"Last-Modified: Thu, 18 Mar 2026 05:35:18 GMT\r\n";
    const LAST_MODIFIED_SIZE: usize = size_of_val(LAST_MODIFIED);
    rest.first_chunk_mut::<LAST_MODIFIED_SIZE>()
        .unwrap()
        .copy_from_slice(LAST_MODIFIED);
    let (_, rest) = rest.split_first_chunk_mut::<LAST_MODIFIED_SIZE>().unwrap();
    const ACCEPT_RANGES: &[u8; 22] = b"Accept-Ranges: bytes\r\n";
    const ACCEPT_RANGES_SIZE: usize = size_of_val(ACCEPT_RANGES);
    rest.first_chunk_mut::<ACCEPT_RANGES_SIZE>()
        .unwrap()
        .copy_from_slice(ACCEPT_RANGES);

    const CONTENT_INTRO: &[u8; 70] =
        b"What's up? This server was written in no_std Rust. Your IP address is ";
    const CONTENT_INTRO_SIZE: usize = size_of_val(CONTENT_INTRO);
    content
        .first_chunk_mut::<CONTENT_INTRO_SIZE>()
        .unwrap()
        .copy_from_slice(CONTENT_INTRO);

    // VERY ANNOYING FORMATTING ISSUE, THANK YOU SO MUCH SMOLTCP
    let mut endpoint = String::<16>::new();
    let remote = socket.remote_endpoint().ok_or(())?;
    write!(endpoint, "{}", remote.addr).map_err(|_| ())?;

    let mut ip_addr = String::<18>::new(); // 3 off due to null byte and \r\n
    const IPADDR_SIZE: usize = 15;
    write!(
        ip_addr,
        "{:<width$}\r\n",
        endpoint.as_str(),
        width = IPADDR_SIZE
    )
    .unwrap(); // adds padding spaces to fit
    let (_, rest_content) = content
        .split_first_chunk_mut::<CONTENT_INTRO_SIZE>()
        .unwrap();
    rest_content
        .first_chunk_mut::<{ IPADDR_SIZE + 2 }>()
        .unwrap()
        .copy_from_slice(ip_addr.as_bytes());
    const CONTENT_SIZE: usize = CONTENT_INTRO_SIZE + IPADDR_SIZE + 2;

    let (_, rest) = rest.split_first_chunk_mut::<ACCEPT_RANGES_SIZE>().unwrap();
    const CONTENT_LENGTH: &[u8; 16] = b"Content-Length: ";
    const CONTENT_LENGTH_SIZE: usize = size_of_val(CONTENT_LENGTH);
    rest.first_chunk_mut::<CONTENT_LENGTH_SIZE>()
        .unwrap()
        .copy_from_slice(CONTENT_LENGTH);
    let (_, rest) = rest.split_first_chunk_mut::<CONTENT_LENGTH_SIZE>().unwrap();
    let mut eighth = String::<4>::new(); // one off due to null byte
    const CONTENT_LENGTH_NUM_SIZE: usize = 3;
    write!(
        eighth,
        "{:<width$}",
        CONTENT_SIZE,
        width = CONTENT_LENGTH_NUM_SIZE
    )
    .unwrap(); // adds padding spaces to fit
    rest.first_chunk_mut::<CONTENT_LENGTH_NUM_SIZE>()
        .unwrap()
        .copy_from_slice(eighth.as_bytes());
    let (_, rest) = rest
        .split_first_chunk_mut::<CONTENT_LENGTH_NUM_SIZE>()
        .unwrap();
    const CONTENT_TYPE: &[u8; 29] = b"\r\nContent-Type: text/html\r\n\r\n"; // including trailing \r\n's for convenience
    const CONTENT_TYPE_SIZE: usize = size_of_val(CONTENT_TYPE);
    rest.first_chunk_mut::<CONTENT_TYPE_SIZE>()
        .unwrap()
        .copy_from_slice(CONTENT_TYPE);
    let (_, rest) = rest.split_first_chunk_mut::<CONTENT_TYPE_SIZE>().unwrap();
    rest.first_chunk_mut::<CONTENT_SIZE>()
        .unwrap()
        .copy_from_slice(content.first_chunk::<CONTENT_SIZE>().unwrap());

    const TOTAL_SIZE: usize = REQUEST_LINE_SIZE
        + SERVER_SIZE
        + LAST_MODIFIED_SIZE
        + ACCEPT_RANGES_SIZE
        + CONTENT_LENGTH_SIZE
        + CONTENT_LENGTH_NUM_SIZE
        + CONTENT_TYPE_SIZE
        + CONTENT_SIZE;
    socket
        .write_all(server_message.first_chunk::<TOTAL_SIZE>().unwrap())
        .await
        .map_err(|_| ())?;
    socket.flush().await.map_err(|_| ())?;
    Ok(())
}

#[panic_handler]
fn panic(_info: &PanicInfo) -> ! {
    loop {}
}

#![no_std]
#![no_main]

mod ota;

use core::{fmt::Write, panic::PanicInfo};

use cyw43::JoinOptions;
use cyw43_pio::{PioSpi, RM2_CLOCK_DIVIDER};
use cyw43_setup::{CLM, FW, NVRAM};
use embassy_executor::Spawner;
use embassy_net::{Config, StackResources};
use embassy_rp::{
    bind_interrupts,
    block::{Architecture, IMAGE_TYPE_TBYB, ImageDef, Security, item_image_type_exe},
    clocks::RoscRng,
    dma,
    flash::Flash,
    gpio::{Level, Output},
    peripherals::{DMA_CH0, PIO0, USB},
    pio::{InterruptHandler, Pio},
    usb::{self, Driver},
    watchdog::Watchdog,
};
use embassy_sync::{blocking_mutex::raw::ThreadModeRawMutex, mutex::Mutex};
use embassy_time::{Duration, Timer, with_timeout};
use embassy_usb::{
    UsbDevice,
    class::cdc_acm::{CdcAcmClass, State},
};
use heapless::String;
use picoserve::{
    ResponseSent, Router,
    io::Read,
    request::{Request, RequestBody},
    response::{Content, File, Response, ResponseWriter, StatusCode},
    routing::{PathRouterService, RequestHandlerService, get_service, post_service},
};
use static_cell::StaticCell;

use ota::Ota;

/// Tells the bootrom about this image: a secure Arm executable, marked "try before you buy" so
/// that after an update it runs on trial until `Ota::confirm()` (see ota.rs). This replaces the
/// IMAGE_DEF embassy-rp would add (the `imagedef-none` feature in Cargo.toml).
#[unsafe(link_section = ".start_block")]
#[used]
pub static IMAGE_DEF: ImageDef =
    ImageDef::new([item_image_type_exe(Security::Secure, Architecture::Arm) | ((IMAGE_TYPE_TBYB as u32) << 16)]);

const WIFI_NETWORK: &str = env!("WIFI_SSID");
const WIFI_PASSWORD: &str = env!("WIFI_PASSWORD");

const PORT_NUMBER: u16 = 8080;
/// Delay between the upload response and the reboot, so the response gets out
const REBOOT_DELAY_MS: u32 = 1500;

const INDEX_HTML: &str = include_str!("../html/index.html");
const NOT_FOUND_HTML: &str = include_str!("../html/404.html");

type Serial = CdcAcmClass<'static, Driver<'static, USB>>;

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

/// Logs a line over USB serial, in 64-byte packets. Skipped when no terminal is attached, and a
/// stalled host can't block the caller for long.
async fn log(serial: &mut Serial, msg: &str) {
    if !serial.dtr() {
        return;
    }
    let mut line = String::<192>::new();
    let _ = write!(line, "{}\r\n", msg);
    for chunk in line.as_bytes().chunks(64) {
        if with_timeout(Duration::from_millis(100), serial.write_packet(chunk)).await.is_err() {
            return;
        }
    }
}

#[embassy_executor::main]
async fn main_task(spawner: Spawner) {
    let p = embassy_rp::init(Default::default());
    let mut rng = RoscRng;

    // Before anything else that could hang, so a trial image that hangs is still rolled back
    static OTA: StaticCell<Shared<Ota>> = StaticCell::new();
    let ota: &'static Shared<Ota> = OTA.init(Mutex::new(Ota::new(Flash::new_blocking(p.FLASH))));
    if ota.lock().await.trial() {
        spawner.spawn(ota::boot_guard(Watchdog::new(p.WATCHDOG)).unwrap());
    }

    let driver = Driver::new(p.USB, Irqs);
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
    static SERIAL: StaticCell<Shared<Serial>> = StaticCell::new();
    let serial: &'static Shared<Serial> = SERIAL.init(Mutex::new(CdcAcmClass::new(&mut builder, state, 64)));
    let usb = builder.build();
    spawner.spawn(usb_task(usb).unwrap());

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

    // Keep trying until the join works. Right after a soft reboot (such as the one after an
    // upload) the access point can still hold the old association and refuse the first joins.
    // On a trial boot the rollback watchdog ends this loop if Wi-Fi never comes up.
    while control
        .join(WIFI_NETWORK, JoinOptions::new(WIFI_PASSWORD.as_bytes()))
        .await
        .is_err()
    {
        // If the link fails, blink the LED once
        control.gpio_set(0, true).await;
        Timer::after(Duration::from_millis(500)).await;
        control.gpio_set(0, false).await;
        Timer::after(Duration::from_millis(500)).await;
    }

    stack.wait_link_up().await;
    stack.wait_config_up().await;

    // If the link succeeds, blink the LED twice and quickly
    for _ in 0..2 {
        control.gpio_set(0, true).await;
        Timer::after(Duration::from_millis(250)).await;
        control.gpio_set(0, false).await;
        Timer::after(Duration::from_millis(250)).await;
    }

    // Wi-Fi works and the server is about to listen: keep this firmware
    {
        let mut ota = ota.lock().await;
        ota.confirm();
        let mut msg = String::<192>::new();
        let _ = write!(msg, "OTA: running from slot {} ({}), last update: {}", ota.running_slot(), ota.state(), ota.last_update());
        log(&mut *serial.lock().await, &msg).await;
    }

    let app = Router::from_service(NotFoundPage)
        .route("/", get_service(File::html(INDEX_HTML)))
        .route("/index.html", get_service(File::html(INDEX_HTML)))
        .route("/status.json", get_service(StatusJson { ota }))
        .route("/upload", post_service(UploadFirmware { ota, serial }));
    // Close the connection after each request, like the C version
    static CONFIG: picoserve::Config = picoserve::Config::const_default();

    // One connection at a time
    let mut rx_buffer = [0; 4096];
    let mut tx_buffer = [0; 4096];
    let mut http_buffer = [0; 2048];
    picoserve::Server::new(&app, &CONFIG, &mut http_buffer)
        .listen_and_serve("http", stack, PORT_NUMBER, &mut rx_buffer, &mut tx_buffer)
        .await
        .into_never()
}

/*
 * multipart/form-data parsing for the upload form in html/index.html. The body looks like
 * this, and only the file bytes are passed on to ota.rs:
 *
 *   --<boundary>\r\n
 *   Content-Disposition: form-data; name="file"; filename="..."\r\n
 *   Content-Type: application/octet-stream\r\n
 *   \r\n
 *   <file bytes>\r\n
 *   --<boundary>--\r\n
 *
 * The form has a single field, so the first part is the file. The file ends at the first
 * "\r\n--<boundary>", which is found while streaming.
 */
const BOUNDARY_MAX: usize = 70; // RFC 2046 limit

/// Byte position of `needle` in `haystack`, ignoring ASCII case
fn find_ci(haystack: &str, needle: &str) -> Option<usize> {
    let (h, n) = (haystack.as_bytes(), needle.as_bytes());
    (0..=h.len().checked_sub(n.len())?).find(|&i| h[i..i + n.len()].eq_ignore_ascii_case(n))
}

struct Multipart {
    delim: [u8; 4 + BOUNDARY_MAX], // "\r\n--" + boundary
    dlen: usize,
    matched: usize, // bytes of delim matched so far (held back from ota.rs)
    in_data: bool,  // past the part headers
    done: bool,     // end of the file seen
    hdr: [u8; 512], // "\r\n" + the opening delimiter and part headers
    hdr_len: usize,
}

impl Multipart {
    /// Takes the boundary from the request's Content-Type header
    fn new(content_type: &str) -> Option<Self> {
        let pos = find_ci(content_type, "boundary=")?;
        let b = content_type[pos + 9..].split(';').next()?.trim().trim_matches('"').as_bytes();
        if b.is_empty() || b.len() > BOUNDARY_MAX {
            return None;
        }
        let mut mp = Multipart {
            delim: [0; 4 + BOUNDARY_MAX],
            dlen: 4 + b.len(),
            matched: 0,
            in_data: false,
            done: false,
            hdr: [0; 512],
            // The body starts with "--<boundary>"; a leading CRLF lets the same delimiter match it
            hdr_len: 2,
        };
        mp.delim[..4].copy_from_slice(b"\r\n--");
        mp.delim[4..mp.dlen].copy_from_slice(b);
        mp.hdr[..2].copy_from_slice(b"\r\n");
        Some(mp)
    }

    fn write(ota: &mut Ota, data: &[u8]) -> Result<(), &'static str> {
        if data.is_empty() { Ok(()) } else { ota.upload_write(data) }
    }

    /// File bytes, up to the closing delimiter. A partial match at the end of one chunk is held
    /// back in `matched` until the next chunk decides it.
    fn data(&mut self, p: &[u8], ota: &mut Ota) -> Result<(), &'static str> {
        let mut run = 0; // start of the pending run of file bytes in p
        for i in 0..p.len() {
            if self.done {
                break;
            }
            if p[i] == self.delim[self.matched] {
                if self.matched == 0 {
                    Self::write(ota, &p[run..i])?;
                }
                self.matched += 1;
                if self.matched == self.dlen {
                    self.done = true; // the rest is the epilogue ("--\r\n")
                }
                run = i + 1;
            } else if self.matched > 0 {
                // Not the delimiter after all: the held-back bytes were file data. '\r' only
                // occurs at the start of the delimiter, so only this byte can start a new match.
                let held = self.delim;
                Self::write(ota, &held[..self.matched])?;
                self.matched = if p[i] == b'\r' { 1 } else { 0 };
                run = if self.matched > 0 { i + 1 } else { i };
            }
        }
        if !self.done && self.matched == 0 {
            Self::write(ota, &p[run..])?;
        }
        Ok(())
    }

    fn feed(&mut self, mut p: &[u8], ota: &mut Ota) -> Result<(), &'static str> {
        if !self.in_data && !p.is_empty() {
            let old = self.hdr_len;
            let take = p.len().min(self.hdr.len() - self.hdr_len);
            self.hdr[old..old + take].copy_from_slice(&p[..take]);
            self.hdr_len += take;
            let n = self.hdr_len.min(self.dlen);
            if self.hdr[..n] != self.delim[..n] {
                return Err("malformed multipart/form-data body");
            }
            // Find the blank line ending the part headers
            let found = (self.dlen..self.hdr_len.saturating_sub(3)).find(|&e| &self.hdr[e..e + 4] == b"\r\n\r\n");
            let Some(end) = found else {
                if self.hdr_len == self.hdr.len() {
                    return Err("multipart part headers too long");
                }
                return Ok(()); // all of p was taken; wait for more
            };
            self.in_data = true;
            p = &p[end + 4 - old..];
        }
        if self.in_data { self.data(p, ota) } else { Ok(()) }
    }
}

/// State shared between the HTTP handlers and main_task
type Shared<T> = Mutex<ThreadModeRawMutex, T>;

/// A response body with its Content-Type (picoserve's own JSON support needs serde)
struct Typed<const N: usize> {
    content_type: &'static str,
    body: String<N>,
}

impl<const N: usize> Content for Typed<N> {
    fn content_type(&self) -> &'static str {
        self.content_type
    }

    fn content_length(&self) -> usize {
        self.body.len()
    }

    async fn write_content<W: picoserve::io::Write>(self, mut writer: W) -> Result<(), W::Error> {
        writer.write_all(self.body.as_bytes()).await
    }
}

/// Serves html/404.html for every path that has no route
struct NotFoundPage;

impl PathRouterService<()> for NotFoundPage {
    async fn call_path_router_service<R: Read, W: ResponseWriter<Error = R::Error>>(
        &self,
        (): &(),
        (): (),
        _path: picoserve::request::Path<'_>,
        request: Request<'_, R>,
        response_writer: W,
    ) -> Result<ResponseSent, W::Error> {
        let page = Typed::<512> { content_type: "text/html; charset=utf-8", body: String::try_from(NOT_FOUND_HTML).unwrap_or_default() };
        response_writer
            .write_response(request.body_connection.finalize().await?, Response::new(StatusCode::NOT_FOUND, page))
            .await
    }
}

/// GET /status.json
struct StatusJson {
    ota: &'static Shared<Ota>,
}

impl RequestHandlerService<()> for StatusJson {
    async fn call_request_handler_service<R: Read, W: ResponseWriter<Error = R::Error>>(
        &self,
        (): &(),
        (): (),
        request: Request<'_, R>,
        response_writer: W,
    ) -> Result<ResponseSent, W::Error> {
        let mut body = String::<384>::new();
        {
            let ota = self.ota.lock().await;
            let _ = write!(
                body,
                "{{\"slot\":\"{}\",\"state\":\"{}\",\"update_unavailable\":\"{}\",\"last_update\":\"{}\",\
                 \"target\":\"{}\",\"build\":\"{}\"}}",
                ota.running_slot(),
                ota.state(),
                ota.unavailable_reason().unwrap_or(""),
                ota.last_update(),
                ota.target_slot(),
                env!("CARGO_PKG_VERSION")
            );
        }
        let json = Typed { content_type: "application/json", body };
        response_writer
            .write_response(
                request.body_connection.finalize().await?,
                Response::ok(json).with_header("Cache-Control", "no-store"),
            )
            .await
    }
}

/// How long the whole upload may take. Longer than picoserve's normal request timeout, because
/// the body is written to flash as it arrives.
const UPLOAD_TIMEOUT: Duration = Duration::from_secs(300);

/// Streams the request body through the multipart parser into ota.rs
async fn receive<R: Read>(ota: &mut Ota, content_type: &str, body: RequestBody<'_, R>) -> Result<(), &'static str> {
    let content_len = body.content_length();
    if content_len == 0 {
        return Err("the request has no Content-Length");
    }
    let mut mp = Multipart::new(content_type).ok_or("expected a multipart/form-data upload")?;
    // The file is smaller than the body, so Content-Length bounds its size
    ota.upload_begin(content_len as u32)?;

    let mut reader = body.reader().with_different_timeout(UPLOAD_TIMEOUT);
    let mut buf = [0u8; 1024];
    let mut result = Ok(());
    while result.is_ok() {
        match reader.read(&mut buf).await {
            Ok(0) | Err(_) => break, // end of the body, client gone, or timed out
            Ok(n) => result = mp.feed(&buf[..n], ota),
        }
    }
    if let Err(e) = result {
        ota.upload_abort();
        return Err(e);
    }
    if !mp.done {
        ota.upload_abort();
        return Err("the upload was incomplete");
    }
    ota.upload_finish()
}

/// POST /upload, from the form in html/index.html. Answers with the result as JSON and, if the
/// image was accepted, reboots into it once the response has been sent.
struct UploadFirmware {
    ota: &'static Shared<Ota>,
    serial: &'static Shared<Serial>,
}

impl RequestHandlerService<()> for UploadFirmware {
    async fn call_request_handler_service<R: Read, W: ResponseWriter<Error = R::Error>>(
        &self,
        (): &(),
        (): (),
        mut request: Request<'_, R>,
        response_writer: W,
    ) -> Result<ResponseSent, W::Error> {
        let mut ota = self.ota.lock().await;
        let content_type = request.parts.headers().get("Content-Type").and_then(|v| v.as_str().ok()).unwrap_or("");
        let result = receive(&mut ota, content_type, request.body_connection.body()).await;
        let msg = match result {
            Ok(()) => "image accepted, rebooting into it",
            Err(e) => e,
        };

        let mut line = String::<192>::new();
        let _ = write!(line, "Upload {}: {}", if result.is_ok() { "succeeded" } else { "failed" }, msg);
        log(&mut *self.serial.lock().await, &line).await;

        let mut body = String::<256>::new();
        let _ = write!(body, "{{\"ok\":{},\"msg\":\"{}\",\"target\":\"{}\"}}", result.is_ok(), msg, ota.target_slot());
        let sent = response_writer
            .write_response(
                request.body_connection.finalize().await?,
                Response::ok(Typed { content_type: "application/json", body }),
            )
            .await?;
        if result.is_ok() {
            ota.reboot_into_update(REBOOT_DELAY_MS);
        }
        Ok(sent)
    }
}

#[panic_handler]
fn panic(_info: &PanicInfo) -> ! {
    loop {}
}

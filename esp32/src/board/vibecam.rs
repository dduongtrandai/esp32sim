//! An ESP32-CAM in vibe-iot's simulator: the board's OV2640 (`aithinker`) beside the parts wired
//! to its pins (`esp_soc::vibe`). Each call goes to the half that answers it, or to both.
use super::aithinker::AiThinkerCam;
use esp_periph::i2c::I2cDevice;
use esp_soc::board::{BoardEdge, BoardModel, SpiPins};
use esp_soc::picture::{Jpeg, JpegError, Picture};
use esp_soc::uart::{UartInput, UartRoute};
use esp_soc::vibe::VibeBoard;
use std::sync::Arc;

pub fn has_camera(config: &str) -> bool {
    esp_soc::json::parse_json(config).is_ok_and(|j| j.get("camera").is_some())
}

pub struct VibeCam {
    parts: VibeBoard,
    cam: AiThinkerCam,
}

impl VibeCam {
    pub fn new(parts: VibeBoard) -> Self { Self { parts, cam: AiThinkerCam::encoding_jpeg() } }
}

impl BoardModel for VibeCam {
    fn name(&self) -> &'static str { "vibe" }
    fn gpio_output_at(&mut self, cycle: u64, changes: &[(u8, bool)], enabled: u64, output: u64) {
        self.cam.gpio_output_at(cycle, changes, enabled, output);
        self.parts.gpio_output_at(cycle, changes, enabled, output);
    }
    fn gpio_events(&self) -> u64 { self.parts.gpio_events() }
    fn rmt_frame(&mut self, pin: u8, bits: &[bool]) { self.parts.rmt_frame(pin, bits) }
    fn uses_spi_pins(&self) -> bool { self.parts.uses_spi_pins() }
    fn spi_transfer_pins(&mut self, host: u8, pins: SpiPins, tx: &[u8], rx_len: usize) -> Vec<u8> { self.parts.spi_transfer_pins(host, pins, tx, rx_len) }
    fn uses_uart_pins(&self) -> bool { self.parts.uses_uart_pins() }
    fn uart_tx(&mut self, cycle: u64, route: UartRoute, byte: u8) { self.parts.uart_tx(cycle, route, byte) }
    fn uart_rx(&mut self, cycle: u64) -> Vec<UartInput> { self.parts.uart_rx(cycle) }
    fn analog_sources(&self) -> Vec<(u8, esp_periph::AnalogSource)> { self.parts.analog_sources() }
    fn i2c_devices(&mut self) -> Vec<(u8, u8, Box<dyn I2cDevice>)> {
        let mut devices = self.cam.i2c_devices();
        devices.extend(self.parts.i2c_devices());
        devices
    }
    fn display(&self) -> Option<(u32, u32, Vec<u16>, u64)> { self.parts.display() }
    fn display_version(&self) -> u64 { self.parts.display_version() }
    fn display_frames(&self) -> u64 { self.parts.display_frames() }
    fn display_quiet_push(&self) -> bool { self.parts.display_quiet_push() }
    fn input_levels(&self) -> Vec<(u8, bool)> {
        let mut levels = self.parts.input_levels();
        levels.extend(self.cam.input_levels());
        levels
    }
    fn next_deadline(&self) -> Option<u64> { [self.parts.next_deadline(), self.cam.next_deadline()].into_iter().flatten().min() }
    fn advance_to(&mut self, cycle: u64) {
        self.parts.advance_to(cycle);
        self.cam.advance_to(cycle);
    }
    fn advance_inputs_with_clock(&mut self, cycle: u64, clock: &dyn Fn(u8) -> Option<(f64, u32)>) {
        self.parts.advance_to(cycle);
        self.cam.advance_inputs_with_clock(cycle, clock);
    }
    fn take_edges(&mut self) -> Vec<BoardEdge> {
        let mut edges = self.parts.take_edges();
        edges.extend(self.cam.take_edges());
        edges.sort_by_key(|e| e.cycle);
        edges
    }
    fn released_inputs(&mut self) -> Vec<u8> { self.parts.released_inputs() }
    fn named_pin(&self, name: &str) -> Option<u8> { self.parts.named_pin(name) }
    fn ui_pwm_pins(&self) -> Vec<u8> { self.parts.ui_pwm_pins() }
    fn ui_state(&mut self, pwm: &[(u8, Option<(f64, u32)>)]) -> Option<String> { self.parts.ui_state(pwm) }
    fn ui_input(&mut self, id: &str, field: &str, value: f64) -> bool { self.parts.ui_input(id, field, value) }
    fn report(&self) -> String { self.parts.report() }
    fn camera_dvp_pins(&self) -> Option<[u8; 11]> { self.cam.camera_dvp_pins() }
    fn camera_frame_start(&mut self, claim: bool) -> Option<u64> { self.cam.camera_frame_start(claim) }
    fn invalidate_camera_frame_start(&mut self) { self.cam.invalidate_camera_frame_start() }
    fn camera_frame_with_clock(&mut self, clock: &dyn Fn(u8) -> Option<(f64, u32)>) -> Option<(u32, u32, Arc<Vec<u8>>)> { self.cam.camera_frame_with_clock(clock) }
    fn camera_frame_is_jpeg(&self) -> bool { self.cam.camera_frame_is_jpeg() }
    fn set_camera_picture(&mut self, p: Picture) -> Result<(), &'static str> { self.cam.set_camera_picture(p) }
    fn set_camera_jpeg(&mut self, jpeg: Jpeg) -> Result<(), JpegError> { self.cam.set_camera_jpeg(jpeg) }
    fn camera_preview(&self, w: u32, h: u32) -> Option<Vec<u8>> { self.cam.camera_preview(w, h) }
}

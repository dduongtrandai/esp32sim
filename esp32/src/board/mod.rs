//! Boards wired for the classic ESP32, independent of S3 pin assignments.
//!
//! - `TtgoTDisplay` — the LilyGO TTGO T-Display: an ST7789 135×240 on VSPI, two buttons
//! - `UlanziTc001` — the Ulanzi TC001 pixel clock: a 32×8 WS2812 matrix on RMT, three buttons
//! - `NoBoard` — a bare module (`none`, `bare`, `esp32dev`): nothing on the pins, console only
//! - `esp32dev-loopback` — the SPI loopback fixture in `crate::spi`
pub mod tdisplay;
pub mod aithinker;
pub mod ulanzi;
pub mod cyd;
pub mod vibecam;

pub use tdisplay::*;

pub fn make_board(name: &str) -> Option<esp_soc::Board> {
    // `vibe-esp32:<json>`: a board assembled from vibe-iot's part list (esp_soc::vibe). Its own
    // prefix: esp32sim asks this factory before the S3's, which builds `vibe:`.
    if let Some(config) = name.strip_prefix("vibe-esp32:") {
        return match esp_soc::vibe::VibeBoard::from_config(config, crate::periph::CPU_HZ) {
            // `"camera"`: an ESP32-CAM, whose OV2640 sits beside whatever else is wired to it
            Ok(b) if vibecam::has_camera(config) => Some(Box::new(vibecam::VibeCam::new(b))),
            Ok(b) => Some(Box::new(b)),
            Err(e) => { eprintln!("{e}"); None }
        };
    }
    match name {
        "none" | "bare" | "esp32dev" => Some(Box::new(esp_soc::NoBoard)),
        "ttgo-tdisplay" | "tdisplay" => Some(Box::new(TtgoTDisplay::new())),
        "ai-thinker-cam" | "esp32cam" => Some(Box::new(aithinker::AiThinkerCam::default())),
        "cyd" | "esp32-2432s028" => Some(Box::new(cyd::Cyd::new())),
        "ulanzi-tc001" | "tc001" => Some(Box::new(ulanzi::UlanziTc001::new())),
        _ => crate::spi::make_board(name),
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn classic_boards_reject_s3_names() {
        for name in ["none", "bare", "esp32dev", "ttgo-tdisplay", "tdisplay", "ulanzi-tc001", "tc001"] { assert!(super::make_board(name).is_some()); }
        for name in ["waveshare-amoled18-v2", "waveshare-lcd4b", "atech14", "waveshare-c6-lcd147", "vibe:{\"parts\":[]}"] { assert!(super::make_board(name).is_none()); }
        assert!(super::make_board("vibe-esp32:{\"parts\":[]}").is_some(), "the classic factory builds its own vibe board");
    }
}

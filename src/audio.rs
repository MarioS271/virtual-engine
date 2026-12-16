//! Audio output. The simulation runs inside the audio callback.

use crate::shared::Shared;
use crate::sim::Sim;
use cpal::traits::{DeviceTrait, HostTrait, StreamTrait};
use cpal::{FromSample, SizedSample};
use std::sync::Arc;
use std::time::{Duration, Instant};

/// Buffer size in frames; small enough that the pedals feel immediate.
const BUFFER_FRAMES: u32 = 512;

pub fn start(shared: Arc<Shared>) -> Result<cpal::Stream, String> {
    let host = cpal::default_host();
    let device = host.default_output_device().ok_or("Kein Audio-Ausgabegerät gefunden")?;
    let supported = device.default_output_config().map_err(|e| e.to_string())?;
    let format = supported.sample_format();
    let mut config: cpal::StreamConfig = supported.config();
    if let cpal::SupportedBufferSize::Range { min, max } = supported.buffer_size() {
        config.buffer_size = cpal::BufferSize::Fixed(BUFFER_FRAMES.clamp(*min, *max));
    }

    let stream = match build_any(&device, &config, format, shared.clone()) {
        Ok(s) => s,
        Err(_) => {
            config.buffer_size = cpal::BufferSize::Default;
            build_any(&device, &config, format, shared)?
        }
    };
    stream.play().map_err(|e| e.to_string())?;
    Ok(stream)
}

fn build_any(
    device: &cpal::Device,
    config: &cpal::StreamConfig,
    format: cpal::SampleFormat,
    shared: Arc<Shared>,
) -> Result<cpal::Stream, String> {
    use cpal::SampleFormat as F;
    match format {
        F::F32 => build::<f32>(device, config, shared),
        F::I16 => build::<i16>(device, config, shared),
        F::U16 => build::<u16>(device, config, shared),
        F::I32 => build::<i32>(device, config, shared),
        other => Err(format!("Sampleformat {other} wird nicht unterstützt")),
    }
}

fn build<T: SizedSample + FromSample<f32>>(
    device: &cpal::Device,
    config: &cpal::StreamConfig,
    shared: Arc<Shared>,
) -> Result<cpal::Stream, String> {
    let channels = config.channels as usize;
    let mut sim = Sim::new(shared, config.sample_rate as f32);
    let mut buf = Vec::<f32>::new();
    device
        .build_output_stream(
            config.clone(),
            move |data: &mut [T], _| {
                buf.resize(data.len(), 0.0);
                sim.render(&mut buf, channels);
                for (o, s) in data.iter_mut().zip(&buf) {
                    *o = T::from_sample(*s);
                }
            },
            |err| eprintln!("Audiofehler: {err}"),
            None,
        )
        .map_err(|e| e.to_string())
}

/// Runs the simulation in real time without sound, for systems without an audio device.
pub fn run_silent(shared: Arc<Shared>) {
    std::thread::spawn(move || {
        const FS: f32 = 48_000.0;
        const BLOCK: usize = 480;
        let mut sim = Sim::new(shared, FS);
        let mut buf = vec![0.0; BLOCK * 2];
        let start = Instant::now();
        let mut frames = 0u64;
        loop {
            sim.render(&mut buf, 2);
            frames += BLOCK as u64;
            let due = Duration::from_secs_f64(frames as f64 / FS as f64);
            if let Some(wait) = due.checked_sub(start.elapsed()) {
                std::thread::sleep(wait);
            }
        }
    });
}

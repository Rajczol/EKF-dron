mod config;
mod parser;
mod types;
mod visualizer;
mod ekf;

use config::SensorConfig;
use nalgebra::{UnitQuaternion, Vector3};
use rtrb::{Consumer, Producer, RingBuffer};
use std::hint::spin_loop;
use std::path::Path;
use std::thread;
use std::time::{Duration, Instant};
use types::{OutputTelemetry, SensorPacket};

/// Wątek 1: Producent I/O wypychający pakiety w tempie Real-Time
fn spawn_io_producer(
    mut tx: Producer<SensorPacket>,
    dataset: Vec<SensorPacket>,
    simulate_delays: bool,
    core_id: Option<core_affinity::CoreId>,
) -> thread::JoinHandle<()> {
    thread::Builder::new()
        .name("io_producer".into())
        .spawn(move || {
            if let Some(id) = core_id {
                core_affinity::set_for_current(id);
            }

            let mut prev_ts_ns: Option<u64> = None;

            for packet in dataset {
                let current_ts_ns = match packet {
                    SensorPacket::Imu(s) => Some(s.timestamp_ns),
                    SensorPacket::Gps(s) => Some(s.timestamp_ns),
                    SensorPacket::EndOfStream => None,
                };

                if simulate_delays {
                    if let (Some(prev), Some(curr)) = (prev_ts_ns, current_ts_ns) {
                        if curr > prev {
                            spin_sleep::sleep(Duration::from_nanos(curr - prev));
                        }
                    }
                }
                prev_ts_ns = current_ts_ns;

                while tx.push(packet).is_err() {
                    spin_loop();
                }
            }
        })
        .expect("Błąd tworzenia wątku producenta")
}

/// Wątek 2: Konsument (Miejsce na przyszły rdzeń klasycznego EKF)
fn spawn_processing_consumer(
    mut rx: Consumer<SensorPacket>,
    mut out_tx: Producer<OutputTelemetry>,
    core_id: Option<core_affinity::CoreId>,
) -> thread::JoinHandle<(usize, usize)> {
    thread::Builder::new()
        .name("ekf_consumer".into())
        .spawn(move || {
            if let Some(id) = core_id {
                core_affinity::set_for_current(id);
            }

            // Rygorystyczny stan początkowy (wszystko na 0, kwaternion jednostkowy)
            let mut current_pos = Vector3::zeros();
            let current_vel = Vector3::zeros();
            let current_rot = UnitQuaternion::identity();

            let mut imu_count = 0usize;
            let mut gps_count = 0usize;

            loop {
                match rx.pop() {
                    Ok(SensorPacket::Imu(imu)) => {
                        imu_count += 1;
                        // TUTAJ: w kolejnym etapie znajdzie się ekf.predict_imu(...)

                        let _ = out_tx.push(OutputTelemetry {
                            timestamp_ns: imu.timestamp_ns,
                            est_pos: current_pos,
                            est_vel: current_vel,
                            est_orientation: current_rot,
                            gps_measurement: None,
                            ground_truth: None,
                        });
                    }
                    Ok(SensorPacket::Gps(gps)) => {
                        gps_count += 1;
                        // TUTAJ: w kolejnym etapie znajdzie się ekf.update_gps(...)
                        // Na etapie testu I/O przepisujemy surowy GPS jako obecną pozycję:
                        current_pos = gps.noisy_pos;

                        let _ = out_tx.push(OutputTelemetry {
                            timestamp_ns: gps.timestamp_ns,
                            est_pos: current_pos,
                            est_vel: current_vel,
                            est_orientation: current_rot,
                            gps_measurement: Some(gps.noisy_pos),
                            ground_truth: Some(gps.gt_ref),
                        });
                    }
                    Ok(SensorPacket::EndOfStream) => break,
                    Err(_) => spin_loop(),
                }
            }

            (imu_count, gps_count)
        })
        .expect("Błąd tworzenia wątku konsumenta")
}

fn main() -> anyhow::Result<()> {
    let config = SensorConfig::default();

    let imu_file = Path::new("Data/indoor_forward_3_snapdragon_with_gt/imu.txt");
    let gt_file = Path::new("Data/indoor_forward_3_snapdragon_with_gt/groundtruth.txt");

    let dataset = if imu_file.exists() && gt_file.exists() {
        println!("Wczytywanie logów UZH-FPV z katalogu data/...");
        parser::load_uzh_dataset(imu_file, gt_file, &config)?
    } else {
        panic!("Brak plików w data");
    };
    println!("Załadowano łącznie {} zdarzeń do pamięci RAM.", dataset.len());

    // Inicjalizacja Rerun (decymacja IMU = 10, czyli logowanie wykresów z częstotliwością 50 Hz)
    let mut viz = visualizer::RerunVisualizer::new("Drone_EKF_Trajectory", 10)?;

    let core_ids = core_affinity::get_core_ids().unwrap_or_default();
    let prod_core = core_ids.get(0).copied();
    let cons_core = core_ids.get(1).copied();

    let (sensor_tx, sensor_rx) = RingBuffer::<SensorPacket>::new(config.sensor_buffer_capacity);
    let (output_tx, mut output_rx) = RingBuffer::<OutputTelemetry>::new(config.output_buffer_capacity);

    let start_time = Instant::now();
    let consumer_handle = spawn_processing_consumer(sensor_rx, output_tx, cons_core);
    let producer_handle = spawn_io_producer(
        sensor_tx,
        dataset,
        config.simulate_real_time_delays,
        prod_core,
    );

    let mut sq_error_sum = 0.0;
    let mut evaluated_points = 0usize;
    let mut first_ts_ns: Option<u64> = None;

    while !consumer_handle.is_finished() || !output_rx.is_empty() {
        if let Ok(telemetry) = output_rx.pop() {
            //let base_ts = *first_ts_ns.get_or_insert(telemetry.timestamp_ns);
            //let rel_time_s = (telemetry.timestamp_ns.saturating_sub(base_ts)) as f64 * 1e-9;
            let sim_time_s = telemetry.timestamp_ns as f64 * 1e-9;
            // Przesłanie próbki do Rerun Viewer
            let _ = viz.log_telemetry(sim_time_s, &telemetry);

            if let Some(gt) = telemetry.ground_truth {
                let error_vec = telemetry.est_pos - gt.pos;
                sq_error_sum += error_vec.norm_squared();
                evaluated_points += 1;
            }
        } else {
            thread::sleep(Duration::from_millis(1));
        }
    }

    producer_handle.join().unwrap();
    let (imu_processed, gps_processed) = consumer_handle.join().unwrap();
    let rmse_3d = (sq_error_sum / evaluated_points.max(1) as f64).sqrt();

    println!("\n--- PODSUMOWANIE TESTU WEJŚCIA/WYJŚCIA ---");
    println!("Czas trwania:          {:?}", start_time.elapsed());
    println!("Przetworzone IMU:      {} ramek", imu_processed);
    println!("Przetworzone GPS:      {} ramek", gps_processed);
    println!("Bazowe RMSE (bez EKF): {:.4} m", rmse_3d);
    //trzymanie wizualizacji
    viz.flush();
    println!("Naciśnij Enter, aby zamknąć program i okno Rerun...");
    let _ = std::io::stdin().read_line(&mut String::new());
    Ok(())
}
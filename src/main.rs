mod types;
mod config;
mod parser;
mod ekf;
mod visualizer;

use config::SensorConfig;
use ekf::Ekf;
use types::{OutputTelemetry, SensorPacket};

use rtrb::{Consumer, Producer, RingBuffer};
use std::hint::spin_loop;
use std::path::PathBuf;
use std::thread;
use std::time::{Duration, Instant};

fn spawn_io_producer(
    mut tx: Producer<SensorPacket>,
    dataset: Vec<SensorPacket>,
    config: SensorConfig,
    core_id: Option<core_affinity::CoreId>,
) -> thread::JoinHandle<()> {
    thread::Builder::new()
        .name("io_producer".into())
        .spawn(move || {
            if let Some(id) = core_id {
                core_affinity::set_for_current(id);
            }

            let mut prev_ts_ns: Option<u64> = None;
            let max_sleep_ns = (config.max_imu_dt_s * 1e9) as u64;

            for packet in dataset {
                let current_ts_ns = match packet {
                    SensorPacket::Imu(s) => Some(s.timestamp_ns),
                    SensorPacket::Gps(s) => Some(s.timestamp_ns),
                    SensorPacket::EndOfStream => None,
                };

                if config.simulate_real_time_delays {
                    if let (Some(prev), Some(curr)) = (prev_ts_ns, current_ts_ns) {
                        if curr > prev {
                            let sleep_ns = (curr - prev).min(max_sleep_ns);
                            spin_sleep::sleep(Duration::from_nanos(sleep_ns));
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

fn spawn_ekf_consumer(
    mut rx: Consumer<SensorPacket>,
    mut out_tx: Producer<OutputTelemetry>,
    config: SensorConfig,
    core_id: Option<core_affinity::CoreId>,
) -> thread::JoinHandle<(usize, usize)> {
    thread::Builder::new()
        .name("ekf_consumer".into())
        .spawn(move || {
            if let Some(id) = core_id {
                core_affinity::set_for_current(id);
            }

            // odebranie pierwszego pakietu gps
            let first_gps = loop {
                match rx.pop() {
                    Ok(SensorPacket::Gps(gps)) => break gps,
                    Ok(SensorPacket::Imu(_)) => continue,
                    Ok(SensorPacket::EndOfStream) => return (0, 0),
                    Err(_) => spin_loop(),
                }
            };

            let mut ekf = Ekf::starting_pose(
                &config,
                first_gps.noisy_pos,
                first_gps.gt_ref.orientation,
                first_gps.timestamp_ns,
            );
            let mut imu_only = Ekf::starting_pose(
                &config,
                first_gps.gt_ref.pos,
                first_gps.gt_ref.orientation,
                first_gps.timestamp_ns,
            );

            // wysłanie punktu startowego do telemetrii
            let _ = out_tx.push(OutputTelemetry {
                timestamp_ns: first_gps.timestamp_ns,
                est_pos: ekf.position(),
                est_vel: ekf.velocity(),
                est_orientation: ekf.unit_quaternion(),
                imu_only_pos: imu_only.position(),
                gps_measurement: Some(first_gps.noisy_pos),
                ground_truth: Some(first_gps.gt_ref),
            });

            let mut imu_count = 0usize;
            let mut gps_count = 1usize;

            // główna pętla
            loop {
                match rx.pop() {
                    Ok(SensorPacket::Imu(imu)) => {
                        imu_count += 1;
                        ekf.predict_imu(&imu);
                        imu_only.predict_imu(&imu);

                        let _ = out_tx.push(OutputTelemetry {
                            timestamp_ns: imu.timestamp_ns,
                            est_pos: ekf.position(),
                            est_vel: ekf.velocity(),
                            est_orientation: ekf.unit_quaternion(),
                            imu_only_pos: imu_only.position(),
                            gps_measurement: None,
                            ground_truth: None,
                        });
                    }
                    Ok(SensorPacket::Gps(gps)) => {
                        gps_count += 1;
                        ekf.update_gps(&gps);

                        let _ = out_tx.push(OutputTelemetry {
                            timestamp_ns: gps.timestamp_ns,
                            est_pos: ekf.position(),
                            est_vel: ekf.velocity(),
                            est_orientation: ekf.unit_quaternion(),
                            imu_only_pos: imu_only.position(),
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
        .expect("Błąd tworzenia wątku EKF")
}

fn main() -> anyhow::Result<()> {
    let config = SensorConfig::default();

    //wybór datasetu
    // dane lotów z: https://fpv.ifi.uzh.ch/datasets/
    let dataset_dir = std::env::args()
        .nth(1)
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from("Data/medium_outdoor"));

    let imu_file = dataset_dir.join("imu.txt");
    let gt_file = dataset_dir.join("groundtruth.txt");

    anyhow::ensure!(
        imu_file.exists() && gt_file.exists(),
        "Nie znaleziono plików imu.txt / groundtruth.txt w katalogu: {}",
        dataset_dir.display()
    );

    println!("Wczytywanie logów z {}...", dataset_dir.display());
    let dataset = parser::load_uzh_dataset(&imu_file, &gt_file, &config)?;

    // Start wizualizacji
    let mut viz = visualizer::RerunVisualizer::new("Drone_EKF_Trajectory", 5)?;

    // inicjalizacja wątków
    let core_ids = core_affinity::get_core_ids().unwrap_or_default();
    let prod_core = core_ids.get(0).copied();
    let cons_core = core_ids.get(1).copied();

    // inicjalizacja buforów kołowych
    let (sensor_tx, sensor_rx) = RingBuffer::<SensorPacket>::new(config.sensor_buffer_capacity);
    let (output_tx, mut output_rx) =
        RingBuffer::<OutputTelemetry>::new(config.output_buffer_capacity);

    // konsumer i producent
    let start_time = Instant::now();
    let consumer_handle = spawn_ekf_consumer(sensor_rx, output_tx, config, cons_core);
    let producer_handle = spawn_io_producer(sensor_tx, dataset, config, prod_core);

    let mut sq_error_sum = 0.0;
    let mut evaluated_points = 0usize;

    // wyliczanie RMSE
    while !consumer_handle.is_finished() || !output_rx.is_empty() {
        if let Ok(telemetry) = output_rx.pop() {
            let sim_time_s = telemetry.timestamp_ns as f64 * 1e-9;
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

    println!("\n--- PODSUMOWANIE ESTYMACJI EKF ---");
    println!("Czas trwania:        {:?}", start_time.elapsed());
    println!("Przetworzone IMU:    {} ramek", imu_processed);
    println!("Przetworzone GPS:    {} ramek", gps_processed);
    println!("RMSE po filtrze EKF: {:.4} m (bazowe GPS: ~2.07 m)", rmse_3d);
    println!("----------------------------------");
    viz.flush();
    println!("Naciśnij Enter by zamknąć");
    let _ = std::io::stdin().read_line(&mut String::new());

    Ok(())
}
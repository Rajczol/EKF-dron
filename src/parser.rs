use crate::config::SensorConfig;
use crate::types::{GpsSample, GroundTruthSample, ImuSample, SensorPacket};
use anyhow::Result;
use nalgebra::{Quaternion, UnitQuaternion, Vector3};
use rand::thread_rng;
use rand_distr::{Distribution, Normal};
use serde::Deserialize;
use std::path::Path;

#[derive(Debug, Deserialize)]
struct RawImuRow {
    id: u64,
    timestamp: f64,
    ang_vel_x: f64,
    ang_vel_y: f64,
    ang_vel_z: f64,
    lin_acc_x: f64,
    lin_acc_y: f64,
    lin_acc_z: f64,
}

#[derive(Debug, Deserialize)]
struct RawGtRow {
    timestamp: f64,
    tx: f64,
    ty: f64,
    tz: f64,
    qx: f64,
    qy: f64,
    qz: f64,
    qw: f64,
}

pub fn load_uzh_dataset(
    imu_path: impl AsRef<Path>,
    gt_path: impl AsRef<Path>,
    config: &SensorConfig,
) -> Result<Vec<SensorPacket>> {
    let mut packets = Vec::new();

    // 1. Wczytanie pliku IMU
    let mut imu_reader = csv::ReaderBuilder::new()
        .delimiter(b' ')
        .comment(Some(b'#'))
        .has_headers(false)
        .trim(csv::Trim::All)
        .from_path(imu_path)?;

    for result in imu_reader.deserialize() {
        let row: RawImuRow = result?;
        packets.push(SensorPacket::Imu(ImuSample {
            timestamp_ns: (row.timestamp * 1e9) as u64,
            ang_vel: Vector3::new(row.ang_vel_x, row.ang_vel_y, row.ang_vel_z),
            lin_acc: Vector3::new(row.lin_acc_x, row.lin_acc_y, row.lin_acc_z),
        }));
    }

    // 2. Wczytanie pliku Ground Truth i degradacja do 10 Hz z niezależnym szumem X, Y, Z
    let mut gt_reader = csv::ReaderBuilder::new()
        .delimiter(b' ')
        .comment(Some(b'#'))
        .has_headers(false)
        .trim(csv::Trim::All)
        .from_path(gt_path)?;

    let mut rng = thread_rng();
    let dist_x = Normal::new(0.0, config.gps_noise_std_x)?;
    let dist_y = Normal::new(0.0, config.gps_noise_std_y)?;
    let dist_z = Normal::new(0.0, config.gps_noise_std_z)?;

    let gps_interval_ns = (1e9 / config.target_gps_rate_hz) as u64;
    let mut last_gps_ts: Option<u64> = None;

    for result in gt_reader.deserialize() {
        let row: RawGtRow = result?;
        let current_ts = (row.timestamp * 1e9) as u64;

        let should_emit = match last_gps_ts {
            None => true,
            Some(last) => current_ts >= last + gps_interval_ns,
        };

        if should_emit {
            let gt_pos = Vector3::new(row.tx, row.ty, row.tz);
            let q = Quaternion::new(row.qw, row.qx, row.qy, row.qz);
            let gt_rot = UnitQuaternion::from_quaternion(q);

            let gt_sample = GroundTruthSample {
                timestamp_ns: current_ts,
                pos: gt_pos,
                orientation: gt_rot,
            };

            let noisy_pos = Vector3::new(
                gt_pos.x + dist_x.sample(&mut rng),
                gt_pos.y + dist_y.sample(&mut rng),
                gt_pos.z + dist_z.sample(&mut rng),
            );

            packets.push(SensorPacket::Gps(GpsSample {
                timestamp_ns: current_ts,
                noisy_pos,
                gt_ref: gt_sample,
            }));

            last_gps_ts = Some(current_ts);
        }
    }

    // Znajdź najwcześniejszy znacznik czasu GPS (Ground Truth)
    let first_gps_ts = packets
        .iter()
        .filter_map(|p| match p {
            SensorPacket::Gps(g) => Some(g.timestamp_ns),
            _ => None,
        })
        .min()
        .unwrap_or(0);

    // Odrzuć próbki IMU sprzed startu pomiaru Ground Truth
    packets.retain(|p| match p {
        SensorPacket::Imu(i) => i.timestamp_ns >= first_gps_ts,
        _ => true,
    });
    // 3. Sortowanie chronologiczne po timestamp_ns
    packets.sort_by_key(|pkt| match pkt {
        SensorPacket::Imu(s) => s.timestamp_ns,
        SensorPacket::Gps(s) => s.timestamp_ns,
        SensorPacket::EndOfStream => u64::MAX,
    });

    packets.push(SensorPacket::EndOfStream);
    Ok(packets)
}

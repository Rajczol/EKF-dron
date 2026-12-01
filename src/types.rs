use nalgebra::{SMatrix, SVector, UnitQuaternion, Vector3};

// Aliasy pod przyszły 16-stanowy klasyczny EKF
pub type Matrix16 = SMatrix<f64, 16, 16>;
pub type Vector16 = SVector<f64, 16>;
pub type Matrix3x16 = SMatrix<f64, 3, 16>;
pub type Matrix16x3 = SMatrix<f64, 16, 3>;

#[derive(Clone, Copy, Debug)]
pub struct ImuSample {
    pub timestamp_ns: u64,
    pub ang_vel: Vector3<f64>, // [rad/s]
    pub lin_acc: Vector3<f64>, // [m/s^2]
}

#[derive(Clone, Copy, Debug)]
pub struct GroundTruthSample {
    pub timestamp_ns: u64,
    pub pos: Vector3<f64>,
    pub orientation: UnitQuaternion<f64>,
}

#[derive(Clone, Copy, Debug)]
pub struct GpsSample {
    pub timestamp_ns: u64,
    pub noisy_pos: Vector3<f64>,
    pub gt_ref: GroundTruthSample, // Oryginalny punkt referencyjny do obliczenia RMSE na wyjściu
}

#[derive(Clone, Copy, Debug)]
pub enum SensorPacket {
    Imu(ImuSample),
    Gps(GpsSample),
    EndOfStream,
}

#[derive(Clone, Copy, Debug)]
pub struct OutputTelemetry {
    pub timestamp_ns: u64,
    pub est_pos: Vector3<f64>,
    pub est_vel: Vector3<f64>,
    pub est_orientation: UnitQuaternion<f64>,
    pub imu_only_pos: Vector3<f64>, // <-- Czyste całkowanie IMU + grawitacja
    pub gps_measurement: Option<Vector3<f64>>,
    pub ground_truth: Option<GroundTruthSample>,
}
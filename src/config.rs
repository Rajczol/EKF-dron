#[derive(Clone, Copy, Debug)]
pub struct SensorConfig {
    pub imu_rate_hz: f64,
    pub target_gps_rate_hz: f64,

    // odchylenia standardowe szumu GPS [m]
    pub gps_noise_std_x: f64,
    pub gps_noise_std_y: f64,
    pub gps_noise_std_z: f64,

    // parametry szumu IMU z plików imu.yaml
    pub accel_noise_density: f64,
    pub gyro_noise_density: f64,
    pub accel_random_walk: f64,
    pub gyro_random_walk: f64,

    // wariancja P0
    pub init_pos_var: f64,
    pub init_vel_var: f64,
    pub init_quat_var: f64,
    pub init_accel_bias_var: f64,
    pub init_gyro_bias_var: f64,
    pub process_noise_scale: f64,
    // grawitacja
    pub gravity_z: f64,

    // rozmiary buforów kołowych
    pub sensor_buffer_capacity: usize,
    pub output_buffer_capacity: usize,

    // parametry czasu
    pub max_imu_dt_s: f64,
    pub simulate_real_time_delays: bool,
}

impl Default for SensorConfig {
    fn default() -> Self {
        Self {
            imu_rate_hz: 500.0,
            target_gps_rate_hz: 10.0,

            gps_noise_std_x: 1.0,
            gps_noise_std_y: 1.0,
            gps_noise_std_z: 1.0,

            accel_noise_density: 0.1,
            gyro_noise_density: 0.05,
            accel_random_walk: 0.002,
            gyro_random_walk: 4.0e-05,


            init_pos_var: 100.0,       // Szybkie dociągnięcie z [0,0,0] do 7.6 m na 1. pakiecie GPS
            init_vel_var: 0.25,
            init_quat_var: 1e-3,
            init_accel_bias_var: 0.01,
            init_gyro_bias_var: 1e-4,

            process_noise_scale: 1.0,


            gravity_z: -9.81,

            sensor_buffer_capacity: 4096,
            output_buffer_capacity: 65536,

            max_imu_dt_s: 0.2,
            simulate_real_time_delays: false,
        }
    }
}
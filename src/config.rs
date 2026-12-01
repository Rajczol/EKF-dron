#[derive(Clone, Copy, Debug)]
pub struct SensorConfig {
    pub imu_rate_hz: f64,
    pub target_gps_rate_hz: f64,

    // Niezależne odchylenia standardowe szumu GPS [m]
    pub gps_noise_std_x: f64,
    pub gps_noise_std_y: f64,
    pub gps_noise_std_z: f64,

    // Parametry szumu IMU z plików imu.yaml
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
    // Stale fizyczne
    pub gravity_z: f64,

    // Rozmiary buforów kołowych SPSC (potęgi dwójki)
    pub sensor_buffer_capacity: usize,
    pub output_buffer_capacity: usize,

    // Czy symulować rzeczywiste odstępy czasowe (true = Real-Time, false = maksymalna prędkość CPU)

    pub simulate_real_time_delays: bool,
}

impl Default for SensorConfig {
    fn default() -> Self {
        Self {
            imu_rate_hz: 500.0,
            target_gps_rate_hz: 10.0,

            gps_noise_std_x: 1.0,
            gps_noise_std_y: 1.0,
            gps_noise_std_z: 1.5,

            accel_noise_density: 0.1,
            gyro_noise_density: 0.05,
            accel_random_walk: 0.002,
            gyro_random_walk: 4.0e-05,

            //policzone jako (blad poczatkowy/3)^2
            init_pos_var: 100.0, //10 m na os
            init_vel_var: 4.0, // 2m/s na os
            init_quat_var: 0.25, // polowa wariancji kata
            init_accel_bias_var: 0.1, //nie znam
            init_gyro_bias_var: 0.1, // nie znam



            gravity_z: -9.81,

            sensor_buffer_capacity: 4096,
            output_buffer_capacity: 8192,

            simulate_real_time_delays: true,
        }
    }
}
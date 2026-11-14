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

    // Rozmiary buforów kołowych SPSC (potęgi dwójki)
    pub sensor_buffer_capacity: usize,
    pub output_buffer_capacity: usize,

    // Czy symulować rzeczywiste odstępy czasowe (true = Real-Time, false = maksymalna prędkość CPU)
    pub simulate_real_time_delays: bool,
}

impl Default for SensorConfig {
    fn default() -> Self {
        Self {
            imu_rate_hz: 500.0,               //[cite: 1, 2]
            target_gps_rate_hz: 10.0,
            gps_noise_std_x: 1.0,
            gps_noise_std_y: 1.0,
            gps_noise_std_z: 1.5,
            accel_noise_density: 0.1,         //[cite: 1, 2]
            gyro_noise_density: 0.05,         //[cite: 1, 2]
            accel_random_walk: 0.002,         //[cite: 1, 2]
            gyro_random_walk: 4.0e-05,        //[cite: 1, 2]
            sensor_buffer_capacity: 4096,
            output_buffer_capacity: 8192,
            simulate_real_time_delays: false,
        }
    }
}
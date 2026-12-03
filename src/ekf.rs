use crate::config::SensorConfig;
use crate::types::{GpsSample, ImuSample, Matrix16, Matrix16x3, Matrix3x16, Vector16};
use nalgebra::{Matrix3, Matrix4, Vector3, Vector4, Quaternion, SMatrix, UnitQuaternion};

#[allow(non_snake_case)]
pub struct Ekf {
    X: Vector16,                    // wektor stanu: [p(3), v(3), q(4), b_a(3), b_g(3)]
    P: Matrix16,                    // macierz kowariancji błędu estymacji
    Q: Matrix16,                    // macierz szumu procesowego
    R_gps: Matrix3<f64>,            // macierz kowariancji szumu pomiarowego gps
    gravity: Vector3<f64>,          // wektor grawitacji [0, 0, -g]
    max_dt_s: f64,                  // maksymalny dopuszczalny krok czasowy imu
    last_timestamp_ns: Option<u64>, // znacznik czasu poprzedniej próbki
}

#[allow(non_snake_case)]
impl Ekf {
    pub fn new(config: &SensorConfig) -> Self {
        let dt = 1.0 / config.imu_rate_hz;

        let mut X = Vector16::zeros();
        X[6] = 1.0; // kwaternion jednostkowy [w=1, x=0, y=0, z=0]

        // inicjalizacja macierzy kowariancji P0
        let mut P = Matrix16::zeros();
        for i in 0..3 {
            P[(i, i)] = config.init_pos_var;
        }
        for i in 3..6 {
            P[(i, i)] = config.init_vel_var;
        }
        for i in 6..10 {
            P[(i, i)] = config.init_quat_var;
        }
        for i in 10..13 {
            P[(i, i)] = config.init_accel_bias_var;
        }
        for i in 13..16 {
            P[(i, i)] = config.init_gyro_bias_var;
        }

        // macierz szumu procesowego Q: sigma^2 * dt * scale
        let mut Q = Matrix16::zeros();
        let scale = config.process_noise_scale;

        for i in 3..6 {
            Q[(i, i)] = config.accel_noise_density.powi(2) * dt * scale;
        }
        for i in 6..10 {
            Q[(i, i)] = 0.25 * config.gyro_noise_density.powi(2) * dt * scale;
        }
        for i in 10..13 {
            Q[(i, i)] = config.accel_random_walk.powi(2) * dt * scale;
        }
        for i in 13..16 {
            Q[(i, i)] = config.gyro_random_walk.powi(2) * dt * scale;
        }

        // macierz szumu pomiarowego R_gps: diag(sigma_x^2, sigma_y^2, sigma_z^2)
        let mut R_gps = Matrix3::zeros();
        R_gps[(0, 0)] = config.gps_noise_std_x.powi(2);
        R_gps[(1, 1)] = config.gps_noise_std_y.powi(2);
        R_gps[(2, 2)] = config.gps_noise_std_z.powi(2);

        Self {
            X,
            P,
            Q,
            R_gps,
            gravity: Vector3::new(0.0, 0.0, config.gravity_z),
            max_dt_s: config.max_imu_dt_s,
            last_timestamp_ns: None,
        }
    }

    pub fn predict_imu(&mut self, imu: &ImuSample) {
        // dobranie kroku czasu
        let dt = match self.last_timestamp_ns {
            Some(prev) if imu.timestamp_ns > prev => {
                let raw_dt = (imu.timestamp_ns - prev) as f64 * 1e-9;
                if raw_dt > self.max_dt_s {
                    self.last_timestamp_ns = Some(imu.timestamp_ns);
                    return;
                }
                raw_dt
            }
            _ => {
                self.last_timestamp_ns = Some(imu.timestamp_ns);
                return;
            }
        };
        self.last_timestamp_ns = Some(imu.timestamp_ns);

        // pobranie aktualnego stanu z wektora X
        let pos = self.position();
        let vel = self.velocity();
        let quat = self.quaternion();
        let a_bias = self.accelerometer_bias();
        let g_bias = self.gyroscope_bias();

        // odjęcie biasów od pomiarów
        let a_imu_db = imu.lin_acc - a_bias;
        let w_imu_db = imu.ang_vel - g_bias;

        // 1. nieliniowa predykcja stanu nominalnego
        let rot = Self::quat_to_rot_matrix(&quat);
        let a_world = rot * a_imu_db + self.gravity;

        let next_pos = pos + vel * dt + 0.5 * a_world * dt.powi(2);
        let next_vel = vel + a_world * dt;

        let next_rot_m = Self::next_rot_m4(&w_imu_db, dt);
        let next_quat = Self::normalize_quaternion(next_rot_m * quat);

        // zapis nowego stanu
        self.set_position(next_pos);
        self.set_velocity(next_vel);
        self.set_quaternion(next_quat);

        // macierzy jakobianu F = df/dX (16x16)
        let mut F = Matrix16::identity();

        // pochodna pozycji po prędkości: dp/dv = I * dt
        F.fixed_view_mut::<3, 3>(0, 3)
            .copy_from(&(Matrix3::identity() * dt));

        // pochodna prędkości po kwaternionie: dv/dq
        let (qw, qx, qy, qz) = (quat[0], quat[1], quat[2], quat[3]);
        let (ax, ay, az) = (a_imu_db.x, a_imu_db.y, a_imu_db.z);
        let dv_dq = SMatrix::<f64, 3, 4>::new(
            qw * ax + qy * az - qz * ay,
            qx * ax + qy * ay + qz * az,
            -qy * ax + qx * ay + qw * az,
            -qz * ax - qw * ay + qx * az,

            qw * ay + qz * ax - qx * az,
            qy * ax - qx * ay - qw * az,
            qx * ax + qy * ay + qz * az,
            qw * ax - qz * ay + qy * az,

            qw * az + qx * ay - qy * ax,
            qz * ax + qw * ay - qx * az,
            -qw * ax + qz * ay - qy * az,
            qx * ax + qy * ay + qz * az,
        ) * (2.0 * dt);
        F.fixed_view_mut::<3, 4>(3, 6).copy_from(&dv_dq);

        // pochodna prędkości po biasie akcelerometru: dv/db_a = -R(q) * dt
        F.fixed_view_mut::<3, 3>(3, 10).copy_from(&(-rot * dt));

        // pochodna kwaternionu po kwaternionie: dq/dq = I + 0.5 * Omega(w) * dt
        F.fixed_view_mut::<4, 4>(6, 6).copy_from(&next_rot_m);

        // pochodna kwaternionu po biasie żyroskopu: dq/db_g
        let dq_dbg = SMatrix::<f64, 4, 3>::new(
            qx, qy, qz,
            -qw, qz, -qy,
            -qz, -qw, qx,
            qy, -qx, -qw,
        ) * (0.5 * dt);
        F.fixed_view_mut::<4, 3>(6, 13).copy_from(&dq_dbg);

        // 3. propagacja kowariancji: P = F * P * F^T + Q
        self.P = F * self.P * F.transpose() + self.Q;
    }

    pub fn update_gps(&mut self, gps: &GpsSample) {
        // macierz obserwacji H (3x16)
        let mut H = Matrix3x16::zeros();
        H.fixed_view_mut::<3, 3>(0, 0)
            .copy_from(&Matrix3::identity());

        // innowacja
        let y = gps.noisy_pos - self.position();

        // kowariancja innowacji: S = H * P * H^T + R
        let S = H * self.P * H.transpose() + self.R_gps;

        let Some(S_inv) = S.try_inverse() else {
            return;
        };

        // wzmocnienie kalmana: K = P * H^T * S^-1
        let K: Matrix16x3 = self.P * H.transpose() * S_inv;

        // korekcja stanu: X = X + K * y
        self.X += K * y;
        let normalized_q = Self::normalize_quaternion(self.quaternion());
        self.set_quaternion(normalized_q);

        // aktualizacja kowariancji: P = (I - K * H) * P
        let I = Matrix16::identity();
        self.P = (I - K * H) * self.P;
    }

    pub fn position(&self) -> Vector3<f64> {
        Vector3::new(self.X[0], self.X[1], self.X[2])
    }

    pub fn set_position(&mut self, p: Vector3<f64>) {
        self.X[0] = p.x;
        self.X[1] = p.y;
        self.X[2] = p.z;
    }

    pub fn velocity(&self) -> Vector3<f64> {
        Vector3::new(self.X[3], self.X[4], self.X[5])
    }

    pub fn set_velocity(&mut self, v: Vector3<f64>) {
        self.X[3] = v.x;
        self.X[4] = v.y;
        self.X[5] = v.z;
    }

    pub fn quaternion(&self) -> Vector4<f64> {
        Vector4::new(self.X[6], self.X[7], self.X[8], self.X[9])
    }

    pub fn unit_quaternion(&self) -> UnitQuaternion<f64> {
        let q = Quaternion::new(self.X[6], self.X[7], self.X[8], self.X[9]);
        UnitQuaternion::from_quaternion(q)
    }

    pub fn set_quaternion(&mut self, q: Vector4<f64>) {
        for i in 0..4 {
            self.X[6 + i] = q[i];
        }
    }

    pub fn accelerometer_bias(&self) -> Vector3<f64> {
        Vector3::new(self.X[10], self.X[11], self.X[12])
    }

    pub fn gyroscope_bias(&self) -> Vector3<f64> {
        Vector3::new(self.X[13], self.X[14], self.X[15])
    }

    // zamiana kwaternionu [w, x, y, z] na macierz obrotu R(q)
    pub fn quat_to_rot_matrix(q: &Vector4<f64>) -> Matrix3<f64> {
        let (a, b, c, d) = (q[0], q[1], q[2], q[3]);
        let a2 = a * a;
        let b2 = b * b;
        let c2 = c * c;
        let d2 = d * d;

        Matrix3::new(
            a2 + b2 - c2 - d2,
            2.0 * (b * c - a * d),
            2.0 * (b * d + a * c),
            2.0 * (b * c + a * d),
            a2 - b2 + c2 - d2,
            2.0 * (c * d - a * b),
            2.0 * (b * d - a * c),
            2.0 * (c * d + a * b),
            a2 - b2 - c2 + d2,
        )
    }

    // normalizacja kwaternionu
    pub fn normalize_quaternion(q: Vector4<f64>) -> Vector4<f64> {
        let norm = q.norm();
        if norm > 1e-12 {
            q / norm
        } else {
            Vector4::new(1.0, 0.0, 0.0, 0.0)
        }
    }

    // macierz przejścia kwaternionu: I + 0.5 * Omega(w) * dt
    fn next_rot_m4(w: &Vector3<f64>, dt: f64) -> Matrix4<f64> {
        let omega = Matrix4::new(
            0.0, -w.x, -w.y, -w.z,
            w.x, 0.0, w.z, -w.y,
            w.y, -w.z, 0.0, w.x,
            w.z, w.y, -w.x, 0.0,
        );
        Matrix4::identity() + 0.5 * omega * dt
    }

    // inicjalizacja filtru z ramki gps
    pub fn starting_pose(
        config: &SensorConfig,
        pos: Vector3<f64>,
        orientation: UnitQuaternion<f64>,
        timestamp_ns: u64,
    ) -> Self {
        let mut ekf = Self::new(config);
        ekf.set_position(pos);
        ekf.set_velocity(Vector3::zeros());

        let q = orientation.quaternion();
        ekf.set_quaternion(Self::normalize_quaternion(Vector4::new(
            q.w, q.i, q.j, q.k,
        )));

        // zapisanie czasu startu i zmniejszenie początkowej niepewności pozycji oraz orientacji
        ekf.last_timestamp_ns = Some(timestamp_ns);
        for i in 0..3 {
            ekf.P[(i, i)] = ekf.R_gps[(i, i)];
        }
        for i in 6..10 {
            ekf.P[(i, i)] = config.init_quat_var;
        }
        ekf
    }
}
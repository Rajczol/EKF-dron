use crate::config::SensorConfig;
use crate::types::{GpsSample, ImuSample, Matrix16, Vector16};
use nalgebra::{Matrix3,Matrix4, Vector4, UnitQuaternion, Vector3};

#[allow(non_snake_case)]
pub struct Ekf {
    X: Vector16, //wektor stanu, [p(3),v(3),q(4),b_a(3),b_g(3)]
    P: Matrix16, //macierz kowariancji
    Q: Matrix16, //macierz
    R_gps: Matrix3<f64>, //szum gps
    gravity: Vector3<f64>, //wektor grawitacji
    last_timestamp_ns: Option<u64>
}
#[allow(non_snake_case)]
impl Ekf {
    pub fn new(config: &SensorConfig) -> Self {

        //TODO zmiana imu rate hz
        let dt = 1.0 / config.imu_rate_hz;

        let mut X = Vector16::zeros();
        // 1 do kwaternionu reszta 0 w x y z
        X[6] = 1.0;

        // macierz kowariancji

        let mut P = Matrix16::zeros();
        for i in 0..3{
            P[(i,i)] = config.init_pos_var;
        }
        for i in 3..6 {
            P[(i, i)] = config.init_vel_var;
        }
        for i in 6..10{
           P[(i, i)] = config.init_quat_var;
        }
        for i in 10..13 {
            P[(i, i)] = config.init_accel_bias_var;
        }
        for i in 13..16 {
            P[(i, i)] = config.init_gyro_bias_var;
        }

        //macierz Q
        let mut Q = Matrix16::zeros();

        for i in 3..6 {
            Q[(i, i)] = config.accel_noise_density.powi(2)* dt;
        }
        for i in 6..10{
            Q[(i, i)] = 0.25 * config.gyro_noise_density.powi(2)*dt;//nie wiem czy to rotacja czy quat
        }
        for i in 10..13 {
            Q[(i, i)] = config.accel_random_walk.powi(2)*dt;
        }
        for i in 13..16 {
            Q[(i, i)] = config.gyro_random_walk.powi(2)*dt;
        }
        // macierz R_gps
        let mut R_gps = Matrix3::zeros();
        R_gps[(0,0)] = config.gps_noise_std_x.powi(2);
        R_gps[(1,1)] = config.gps_noise_std_y.powi(2);
        R_gps[(2,2)] = config.gps_noise_std_z.powi(2);

        Self{
            X,
            P,
            Q,
            R_gps,
            gravity : Vector3::new(0.0,0.0,config.gravity_z),
            last_timestamp_ns: None
        }
    }




    pub fn predict_imu(&mut self, imu: &ImuSample){
        // krok czasu
        let dt = match self.last_timestamp_ns {
            Some(prev) if imu.timestamp_ns > prev => {
                let raw_dt = (imu.timestamp_ns - prev) as f64*1e-9;
                if raw_dt > 0.5 { //magiczna liczba na opoznienie powyzej 0.5 s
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

        let pos = self.position();
        let vel = self.velocity();
        let quat = self.quaternion();
        let a_bias = self.accelerometer_bias();
        let g_bias = self.gyroscope_bias();

        let a_imu_db:Vector3<f64> = imu.lin_acc - a_bias;
        let w_imu_db:Vector3<f64> = imu.ang_vel - g_bias;

        let rot = Self::quat_to_rot_matrix(&quat);
        let a_world = rot * a_imu_db + self.gravity;

        let next_pos = pos + vel * dt  + 0.5 * a_world * dt.powi(2);
        let next_vel = vel + a_world * dt;

        let next_rot_m = Self::next_rot_m4(&w_imu_db,dt);
        let next_quat = Self::normalize_quaternion(next_rot_m*quat);


        //Macierz F
        let mut F:Matrix16 = Matrix16::identity();

        

    }

    pub fn position(&self) -> Vector3<f64> {
        Vector3::new(self.X[0], self.X[1], self.X[2])
    }
    pub fn set_position(&mut self, q:Vector3<f64>) {
        for i in 0..3{
            self.X[i] = q[i];
        }
    }
    pub fn velocity(&self) -> Vector3<f64> {
        Vector3::new(self.X[3], self.X[4], self.X[5])
    }
    pub fn set_velocity(&mut self, q:Vector3<f64>) {
        for i in 0..3{
            self.X[3+i] = q[i];
        }
    }
    pub fn quaternion(&self) -> Vector4<f64> {
        Vector4::new(self.X[6], self.X[7], self.X[8], self.X[9])
    }
    pub fn set_quaternion(&mut self, q:Vector4<f64>) {
        for i in 0..4{
            self.X[6+i] = q[i];
        }
    }

    pub fn accelerometer_bias(&self) -> Vector3<f64> {
        Vector3::new(self.X[10], self.X[11], self.X[12])
    }
    pub fn set_accelerometer_bias(&mut self, q:Vector3<f64>) {
        for i in 0..3{
            self.X[10+i] = q[i];
        }
    }
    pub fn gyroscope_bias(&self) -> Vector3<f64> {
        Vector3::new(self.X[13], self.X[14], self.X[15])
    }
    pub fn set_gyroscope_bias(&mut self, q:Vector3<f64>) {
        for i in 0..3{
            self.X[13+i] = q[i];
        }
    }

    pub fn quat_to_rot_matrix(q: &Vector4<f64>) -> Matrix3<f64> {
        let (a,b,c,d) = (q[0], q[1], q[2], q[3]);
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
            a2 - b2 - c2 + d2
        )
    }

    pub fn normalize_quaternion(q: Vector4<f64>) -> Vector4<f64> {
        let norm = q.norm();
        if norm > 1e-12 {
            q / norm
        } else {
            Vector4::new(1.0, 0.0, 0.0, 0.0)
        }
    }

    fn next_rot_m4(w: &Vector3<f64>, dt: f64) -> Matrix4<f64> {
        let omega = Matrix4::new(
            0.0, -w.x, -w.y, -w.z,
            w.x, 0.0, w.z, -w.y,
            w.y, -w.z, 0.0, w.x,
            w.z, w.y, -w.x, 0.0,
        );
        // Szereg taylora 1 rz = I + 0.5 * omega * dt
        Matrix4::identity() + 0.5 * omega * dt
    }


}









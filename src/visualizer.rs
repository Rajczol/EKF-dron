use crate::types::OutputTelemetry;
use anyhow::Result;
use nalgebra::{UnitQuaternion, Vector3};
use rerun::{
    Arrows3D, LineStrips3D, Points3D, Quaternion, RecordingStream, RecordingStreamBuilder,
    Scalars, Transform3D, Vec3D, Asset3D, Color
};

pub struct RerunVisualizer {
    rec: RecordingStream,
    gt_path: Vec<Vec3D>,
    est_path: Vec<Vec3D>,
    imu_only_path: Vec<Vec3D>,
    imu_step_counter: usize,
    imu_plot_decimation: usize, // Co ile próbek IMU aktualizować wykresy (np. co 10 = 50 Hz)
}

impl RerunVisualizer {
    pub fn new(app_name: &'static str, imu_plot_decimation: usize) -> Result<Self> {
        // spawn() automatycznie uruchamia okno Rerun Viewer w tle
        let rec = RecordingStreamBuilder::new(app_name).spawn()?;

        // Statyczna triada osi (X=Czerwony, Y=Zielony, Z=Niebieski) przyczepiona do pozycji drona
        rec.log_static(
            "world/estimated/drone_pose/axes",
            &Arrows3D::from_vectors([
                Vec3D::new(0.4, 0.0, 0.0),
                Vec3D::new(0.0, 0.4, 0.0),
                Vec3D::new(0.0, 0.0, 0.4),
            ])
                .with_colors([
                    Color::from_rgb(255, 50, 50),
                    Color::from_rgb(50, 255, 50),
                    Color::from_rgb(50, 100, 255),
                ]),
        )?;

        // 1. Wczytanie pliku 3D (.stl lub .glb) i nadanie koloru (dla .stl)
        let drone_asset = Asset3D::from_file_path("./assets/fpv-racing-drone.glb")?;
        // źródło pliku https://www.innerscene.com/tools/library/3d-parts/fpv-racing-drone-037b67bd

        rec.log_static("world/estimated/drone_pose/model", &drone_asset)?;

        // 2. Jednorazowa korekta skali, obrotu i środka ciężkości modelu
        let scale = 2_f32; // 0.001 zamienia milimetry (typowe dla STL) na metry
        let fix_rot = UnitQuaternion::from_euler_angles(
            std::f64::consts::FRAC_PI_2, // korekta Roll [rad]
            0.0, // korekta Pitch [rad]
            std::f64::consts::FRAC_PI_2, // korekta Yaw [rad] (np. std::f64::consts::FRAC_PI_2 dla 90°)
        );
        let fq = fix_rot.quaternion();
        let fix_quat = Quaternion::from_xyzw([fq.i as f32, fq.j as f32, fq.k as f32, fq.w as f32]);

        let model_fix = Transform3D::from_rotation(fix_quat)
            .with_scale([scale, scale, scale])
            .with_translation([0.0_f32, 0.0, 0.0]);

        // Dron EKF
        rec.log_static("world/estimated/drone_pose/model", &model_fix)?;

        // Dron Ground Truth (używa tego samego modelu w RAM; jeśli masz osobny plik,
        // wczytaj go przez Asset3D::from_file_path("./assets/twoj_plik_gt.glb")?)
        rec.log_static("world/ground_truth/drone_pose/model", &drone_asset)?;
        rec.log_static("world/ground_truth/drone_pose/model", &model_fix)?;



        Ok(Self {
            rec,
            gt_path: Vec::with_capacity(2048),
            est_path: Vec::with_capacity(8192),
            imu_only_path: Vec::with_capacity(8192),
            imu_step_counter: 0,
            imu_plot_decimation: imu_plot_decimation.max(1),
        })
    }

    pub fn log_telemetry(&mut self, rel_time_s: f64, tel: &OutputTelemetry) -> Result<()> {
        let is_gps_update = tel.ground_truth.is_some();
        self.imu_step_counter += 1;

        if !is_gps_update && (self.imu_step_counter % self.imu_plot_decimation != 0) {
            return Ok(());
        }

        self.rec.set_duration_secs("sim_time", rel_time_s);

        let est_vec = Self::to_vec3d(&tel.est_pos);
        let q = tel.est_orientation.quaternion();
        let est_quat = Quaternion::from_xyzw([q.i as f32, q.j as f32, q.k as f32, q.w as f32]);

        self.rec.log(
            "world/estimated/drone_pose",
            &Transform3D::from_translation_rotation(est_vec, est_quat),
        )?;

        self.est_path.push(est_vec);

        let imu_vec = Self::to_vec3d(&tel.imu_only_pos);
        self.imu_only_path.push(imu_vec);

        self.rec.log("plots/imu_only_pos/x", &Scalars::new([tel.imu_only_pos.x]))?;
        self.rec.log("plots/imu_only_pos/y", &Scalars::new([tel.imu_only_pos.y]))?;
        self.rec.log("plots/imu_only_pos/z", &Scalars::new([tel.imu_only_pos.z]))?;

        self.rec.log("plots/position/x/est", &Scalars::new([tel.est_pos.x]))?;
        self.rec.log("plots/position/y/est", &Scalars::new([tel.est_pos.y]))?;
        self.rec.log("plots/position/z/est", &Scalars::new([tel.est_pos.z]))?;

        let (roll_deg, pitch_deg, yaw_deg) = Self::quat_to_euler_deg(&tel.est_orientation);
        self.rec.log("plots/rotation_deg/roll/est", &Scalars::new([roll_deg]))?;
        self.rec.log("plots/rotation_deg/pitch/est", &Scalars::new([pitch_deg]))?;
        self.rec.log("plots/rotation_deg/yaw/est", &Scalars::new([yaw_deg]))?;

        if let Some(gps_pos) = tel.gps_measurement {
            let gps_vec = Self::to_vec3d(&gps_pos);
            self.rec.log(
                "world/gps_noisy",
                &Points3D::new([gps_vec])
                    .with_colors([Color::from_rgb(255, 60, 60)])
                    .with_radii([0.15]),
            )?;

            self.rec.log("plots/position/x/gps_noisy", &Scalars::new([gps_pos.x]))?;
            self.rec.log("plots/position/y/gps_noisy", &Scalars::new([gps_pos.y]))?;
            self.rec.log("plots/position/z/gps_noisy", &Scalars::new([gps_pos.z]))?;
        }

        if let Some(gt) = tel.ground_truth {
            let gt_vec = Self::to_vec3d(&gt.pos);
            let gt_q = gt.orientation.quaternion();
            let gt_quat = Quaternion::from_xyzw([
                gt_q.i as f32,
                gt_q.j as f32,
                gt_q.k as f32,
                gt_q.w as f32,
            ]);

            self.rec.log(
                "world/ground_truth/drone_pose",
                &Transform3D::from_translation_rotation(gt_vec, gt_quat),
            )?;

            self.gt_path.push(gt_vec);

            // Rysujemy pełne polilinie tylko co 5. aktualizację GPS (2 Hz), unikając narzutu O(N^2)
            if self.gt_path.len() % 5 == 0 {
                self.rec.log(
                    "world/estimated/trajectory",
                    &LineStrips3D::new([self.est_path.clone()])
                        .with_colors([Color::from_rgb(0, 140, 255)]),
                )?;
                self.rec.log(
                    "world/ground_truth/trajectory",
                    &LineStrips3D::new([self.gt_path.clone()])
                        .with_colors([Color::from_rgb(0, 220, 90)]),
                )?;
                self.rec.log(
                    "world/imu_only/trajectory",
                    &LineStrips3D::new([self.imu_only_path.clone()])
                        .with_colors([Color::from_rgb(255, 165, 0)]),
                )?;
            }

            self.rec.log("plots/position/x/gt", &Scalars::new([gt.pos.x]))?;
            self.rec.log("plots/position/y/gt", &Scalars::new([gt.pos.y]))?;
            self.rec.log("plots/position/z/gt", &Scalars::new([gt.pos.z]))?;

            let (gt_roll, gt_pitch, gt_yaw) = Self::quat_to_euler_deg(&gt.orientation);
            self.rec.log("plots/rotation_deg/roll/gt", &Scalars::new([gt_roll]))?;
            self.rec.log("plots/rotation_deg/pitch/gt", &Scalars::new([gt_pitch]))?;
            self.rec.log("plots/rotation_deg/yaw/gt", &Scalars::new([gt_yaw]))?;

            let pos_err = (tel.est_pos - gt.pos).norm();
            self.rec.log("plots/error/position_error_m", &Scalars::new([pos_err]))?;
        }

        Ok(())
    }

    pub fn flush(&self) {
        self.rec.flush_blocking();
    }

    #[inline(always)]
    fn to_vec3d(v: &Vector3<f64>) -> Vec3D {
        Vec3D::new(v.x as f32, v.y as f32, v.z as f32)
    }

    #[inline(always)]
    fn quat_to_euler_deg(q: &UnitQuaternion<f64>) -> (f64, f64, f64) {
        let (r, p, y) = q.euler_angles();
        (r.to_degrees(), p.to_degrees(), y.to_degrees())
    }
}
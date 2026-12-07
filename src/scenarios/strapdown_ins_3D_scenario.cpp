#include "scenarios/scenarios.hpp"

#include "estimation.hpp"
#include "filters/extended_kalman_filter.hpp"
#include "filters/iterated_extended_kalman_filter.hpp"
#include "filters/unscented_kalman_filter.hpp"
#include "models/measurement_models.hpp"
#include "models/nonlinear_models.hpp"
#include "results.hpp"
#include "sensors.hpp"
#include "simulation.hpp"
#include "smoothers/extended_rauch_tung_striebel_smoother.hpp"
#include "smoothers/iterated_extended_kalman_smoother.hpp"
#include "smoothers/unscented_rauch_tung_striebel_smoother.hpp"
#include "trajectory.hpp"
#include "utilities/file_utilities.hpp"
#include "utilities/math_utilities.hpp"

#include <Eigen/Dense>
#include <cmath>
#include <iostream>
#include <memory>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {

// clang-format off
// prefix picks which set of IMU noise keys to read: "" for the truth that
// actually gets simulated, "filter_" for what the EKF/ERTS are modeled with.
INS3DConfig read_ins_3d_config(const YAML::Node &config, const std::string &prefix = "") {
  INS3DConfig ins{};
  ins.dt = config["dt"].as<double>();
  // gravity points down in the navigation frame, which is NED
  ins.gravity = Eigen::Vector3d(0.0, 0.0, config["gravity"].as<double>(9.81));
  ins.gyro_time_constant = read_vector(config[prefix + "gyro_time_constant"]);
  ins.accelerometer_time_constant = read_vector(config[prefix + "accelerometer_time_constant"]);
  ins.gyro_noise_variance = read_vector(config[prefix + "gyro_noise_variance"]);
  ins.accelerometer_noise_variance = read_vector(config[prefix + "accelerometer_noise_variance"]);
  ins.gyro_white_noise_intensity = read_vector(config[prefix + "gyro_white_noise_intensity"]);
  ins.accelerometer_white_noise_intensity = read_vector(config[prefix + "accelerometer_white_noise_intensity"]);
  return ins;
}
// clang-format on

// The motion model is a 3D strapdown INS, x_k = f(x_{k-1}, u_k) + w_k with
// w_k ~ N(0, Q), where the noise lives on the 15D error state. GNSS and the
// altimeter observe the position linearly, the magnetometer reports the yaw
// of the attitude and the DVL reports velocity in the body frame, so those two
// are nonlinear, z_k = h(x_k) + v_k with v_k ~ N(0, R). The order of the
// sensors decides the order their noise and schedules are drawn in.
// Each sensor's noise is drawn with <name>_noise_variance. The filter's R is
// filter_<name>_noise_variance when the config gives it, for a deliberate
// mismatch, and the true value otherwise.
std::vector<Sensor> build_sensors(const YAML::Node &config) {
  std::vector<Sensor> sensors;
  auto filter_key = [&](const std::string &key) {
    return config["filter_" + key] ? config["filter_" + key] : config[key];
  };

  const double gnss_r = config["gnss_noise_variance"].as<double>();
  const double gnss_r_filter = filter_key("gnss_noise_variance").as<double>();
  sensors.push_back(
      Sensor{"gnss",
             std::make_shared<GNSS3DMeasurementModel>(GNSS3DConfig{
                 .position_noise =
                     gnss_r_filter * Eigen::MatrixXd::Identity(3, 3)}),
             gnss_r * Eigen::MatrixXd::Identity(3, 3),
             {},
             {}});

  // the magnetometer reports the yaw of the attitude
  const double heading_variance =
      config["magnetometer_noise_variance"].as<double>();
  const double heading_variance_filter =
      filter_key("magnetometer_noise_variance").as<double>();
  sensors.push_back(Sensor{
      "magnetometer",
      std::make_shared<Magnetometer3DMeasurementModel>(Magnetometer3DConfig{
          .heading_noise_variance = heading_variance_filter}),
      Eigen::MatrixXd::Constant(1, 1, heading_variance),
      {},
      {}});

  // the DVL reports body-frame velocity
  const Eigen::VectorXd dvl_r = read_vector(config["dvl_noise_variance"]);
  const Eigen::VectorXd dvl_r_filter =
      read_vector(filter_key("dvl_noise_variance"));
  sensors.push_back(Sensor{"dvl",
                           std::make_shared<DVL3DMeasurementModel>(DVL3DConfig{
                               .velocity_noise =
                                   Eigen::MatrixXd(dvl_r_filter.asDiagonal())}),
                           Eigen::MatrixXd(dvl_r.asDiagonal()),
                           {},
                           {}});

  // the altimeter reports the vertical position
  const double altimeter_variance =
      config["altimeter_noise_variance"].as<double>();
  const double altimeter_variance_filter =
      filter_key("altimeter_noise_variance").as<double>();
  sensors.push_back(Sensor{
      "altimeter",
      std::make_shared<AltimeterMeasurementModel>(
          AltimeterConfig{.z_noise_variance = altimeter_variance_filter}),
      Eigen::MatrixXd::Constant(1, 1, altimeter_variance),
      {},
      {}});

  return sensors;
}

// The true states and the IMU readings that drive the motion model.
struct SimulatedData {
  TruthResult truth_result;
  std::vector<Input> inputs;
  Eigen::VectorXd x_true_initial; // the true state at the first timestep
};

// The ideal reading of step k, the specific force and the angular rate in the
// body frame averaged over [t_k, t_k + dt], which is what the delta-velocity
// and delta-angle of a real IMU give. The motion model holds the reading
// constant over the step, so a reading sampled at t_k alone is off by up to
// dt times the jump wherever the turn rate steps, at every straight-arc
// transition of the path, which is many times the noise of a navigation-grade
// gyro.
constexpr int imu_subsamples = 20;

Eigen::VectorXd averaged_ideal_reading(const Trajectory3D &trajectory,
                                       const double t, const double dt,
                                       const Eigen::Vector3d &gravity) {
  Eigen::Vector3d specific_force = Eigen::Vector3d::Zero();
  Eigen::Vector3d angular_rate = Eigen::Vector3d::Zero();
  for (int i = 0; i < imu_subsamples; i++) {
    const PathSample3D sample =
        trajectory.sample(t + (i + 0.5) * dt / imu_subsamples);
    // the IMU measures specific force in the body frame, not the nav frame
    specific_force += sample.attitude.toRotationMatrix().transpose() *
                      (sample.acceleration - gravity);
    angular_rate += sample.angular_rate;
  }
  Eigen::VectorXd reading(6);
  reading << specific_force / imu_subsamples, angular_rate / imu_subsamples;
  return reading;
}

// Follows the configured 3D path and simulates the IMU biases and noise and
// the sensor noise around it. Step k takes the state from t_k to t_{k+1}: its
// IMU reading covers that interval, and the truth and the measurements stored
// for it are those at t_{k+1}, where the filter's estimate of step k is after
// the prediction with that reading. The prior is at t_0. The measurement of
// every sensor is stored in the sensor, for every step whether or not the
// sensor fires there. The order the random series are drawn in decides the
// data a seed gives: the IMU series first, then the noise of each sensor in
// order.
SimulatedData simulate_truth_and_imu(const YAML::Node &config,
                                     std::mt19937_64 &rng, const int timesteps,
                                     const INS3DConfig &ins_config,
                                     std::vector<Sensor> &sensors) {
  SimulationConfig accelerometer_gauss_markov_config{
      .rng = rng,
      .covariance =
          Eigen::MatrixXd(ins_config.accelerometer_noise_variance.asDiagonal()),
      .mean = Eigen::VectorXd::Zero(3),
      .timeconstant = ins_config.accelerometer_time_constant,
  };
  // the white noise is given as a continuous-time intensity, so each sample
  // has variance intensity / dt
  SimulationConfig accelerometer_white_measurement_noise_config{
      .rng = rng,
      .covariance = Eigen::MatrixXd(
          (ins_config.accelerometer_white_noise_intensity / ins_config.dt).asDiagonal()),
      .mean = Eigen::VectorXd::Zero(3),
  };
  SimulationConfig gyro_gauss_markov_config{
      .rng = rng,
      .covariance =
          Eigen::MatrixXd(ins_config.gyro_noise_variance.asDiagonal()),
      .mean = Eigen::VectorXd::Zero(3),
      .timeconstant = ins_config.gyro_time_constant,
  };
  SimulationConfig gyro_white_measurement_noise_config{
      .rng = rng,
      .covariance =
          Eigen::MatrixXd((ins_config.gyro_white_noise_intensity / ins_config.dt).asDiagonal()),
      .mean = Eigen::VectorXd::Zero(3),
  };

  GaussMarkov gyro_gauss_markov{gyro_gauss_markov_config, ins_config.dt};
  GaussMarkov accelerometer_gauss_markov{accelerometer_gauss_markov_config,
                                         ins_config.dt};

  const Trajectory3D trajectory = build_trajectory_3d(config);

  GaussianWhiteNoise accelerometer_white_noise(
      accelerometer_white_measurement_noise_config);
  GaussianWhiteNoise gyro_white_noise(gyro_white_measurement_noise_config);
  // each of these is simulated for the whole run up front, one entry per k.
  // The biases are states, so they have one entry more, entry k is the bias
  // at t_k
  const std::vector<Eigen::VectorXd> accelerometer_bias_series =
      accelerometer_gauss_markov.simulate(timesteps + 1);
  const std::vector<Eigen::VectorXd> gyro_bias_series =
      gyro_gauss_markov.simulate(timesteps + 1);
  const std::vector<Eigen::VectorXd> accelerometer_white_series =
      accelerometer_white_noise.simulate(timesteps);
  const std::vector<Eigen::VectorXd> gyro_white_series =
      gyro_white_noise.simulate(timesteps);
  std::vector<std::vector<Eigen::VectorXd>> sensor_noise_series;
  for (const Sensor &sensor : sensors) {
    SimulationConfig sensor_noise_config{
        .rng = rng,
        .covariance = sensor.noise_covariance,
        .mean = Eigen::VectorXd::Zero(sensor.noise_covariance.rows())};
    GaussianWhiteNoise sensor_noise(sensor_noise_config);
    sensor_noise_series.push_back(sensor_noise.simulate(timesteps));
  }

  TruthResult truth_result;
  std::vector<Input> inputs;
  inputs.reserve(timesteps);
  for (Sensor &sensor : sensors) {
    sensor.measurements.clear();
    sensor.measurements.reserve(timesteps);
  }

  // the true state at t_j, the path there and the biases of entry j
  auto true_state = [&](const int j) {
    const PathSample3D sample = trajectory.sample(j * ins_config.dt);
    Eigen::VectorXd x_true(16);
    x_true << sample.position, sample.velocity,
        quaternion_to_vector(sample.attitude), accelerometer_bias_series[j],
        gyro_bias_series[j];
    return x_true;
  };

  const Eigen::VectorXd x_true_initial = true_state(0);
  for (int k = 0; k < timesteps; k++) {
    // reading = ideal over [t_k, t_{k+1}] + the bias at t_k + white noise.
    // The bias at t_k is the one the motion model holds over the step
    const Eigen::VectorXd ideal = averaged_ideal_reading(
        trajectory, k * ins_config.dt, ins_config.dt, ins_config.gravity);
    Eigen::VectorXd reading_vector(6);
    reading_vector << ideal.head<3>() + accelerometer_bias_series[k] +
                          accelerometer_white_series[k],
        ideal.tail<3>() + gyro_bias_series[k] + gyro_white_series[k];
    Input reading(reading_vector);

    // the state after the step, which the measurements of step k observe
    const Eigen::VectorXd x_true = true_state(k + 1);
    for (std::size_t i = 0; i < sensors.size(); i++) {
      Eigen::VectorXd measurement = sensors[i].model->h(x_true, reading);
      sensors[i].measurements.push_back(sensors[i].model->composition_plus(
          measurement, sensor_noise_series[i][k]));
    }

    truth_result.add(x_true);
    inputs.push_back(reading);
  }

  return SimulatedData{std::move(truth_result), std::move(inputs),
                       std::move(x_true_initial)};
}

// A filter's run together with the smoother's run over it.
struct EstimatorRun {
  FilterRun filtered;
  SmootherResult smoothed;
};

EstimatorRun run_estimator(BayesianFilter &filter, BayesianSmoother &smoother,
                           const FilterConfig &filter_config,
                           const SmootherConfig &smoother_config,
                           const std::vector<Input> &inputs,
                           const std::vector<Sensor> &sensors) {
  FilterRun filtered = run_filter(filter, filter_config, inputs, sensors);
  SmootherResult smoothed =
      run_smoother(smoother, smoother_config, filtered.result, inputs);
  return EstimatorRun{std::move(filtered), std::move(smoothed)};
}

// The same run with a batch smoother, which also needs the sensors.
EstimatorRun run_estimator(BayesianFilter &filter,
                           BayesianBatchSmoother &smoother,
                           const FilterConfig &filter_config,
                           const SmootherConfig &smoother_config,
                           const std::vector<Input> &inputs,
                           const std::vector<Sensor> &sensors) {
  FilterRun filtered = run_filter(filter, filter_config, inputs, sensors);
  SmootherResult smoothed = run_smoother(smoother, smoother_config,
                                         filtered.result, inputs, sensors);
  return EstimatorRun{std::move(filtered), std::move(smoothed)};
}

// Writes <prefix>filter.csv and <prefix>smoother.csv, and the fix file of
// each sensor. The fix files hold innovations and S, which depend on the
// filter, so each estimator gets its own set, prefixed with its name: ekf_,
// ukf_, iekf_ and ieks_.
void write_estimator_run(const std::filesystem::path &output_dir,
                         const std::string &prefix, const EstimatorRun &run) {
  run.filtered.result.to_csv((output_dir / (prefix + "filter.csv")).string());
  run.smoothed.to_csv((output_dir / (prefix + "smoother.csv")).string());

  for (const SensorInnovationLog &log : run.filtered.sensor_logs) {
    write_fix_csv(output_dir / (prefix + log.sensor + "_fixes.csv"),
                  log.dimension, log.steps, log.z, log.innovations, log.S);
  }
}

// Everything that is simulated: the models, the true path, the IMU readings
// and the measurements and schedule of every sensor.
struct StrapdownINS3DScenario {
  FilterConfig filter_config;
  SmootherConfig smoother_config;
  SimulatedData simulated;
  std::vector<Sensor> sensors;
};

StrapdownINS3DScenario build_strapdown_ins_3d(const YAML::Node &config,
                                              std::mt19937_64 &rng,
                                              const int timesteps) {
  // the filter's own belief about the IMU noise is kept separate from the
  // noise the truth is simulated with
  auto motion_model =
      std::make_shared<StrapdownINS3D>(read_ins_3d_config(config, "filter_"));
  const INS3DConfig ins_config = read_ins_3d_config(config);

  // the state is 16D, the covariance is on the 15D error state
  const Eigen::VectorXd x0 = read_vector(config["x0"]);
  const Eigen::MatrixXd p0 =
      Eigen::MatrixXd(read_vector(config["p0_diagonal"]).asDiagonal());

  std::vector<Sensor> sensors = build_sensors(config);
  SimulatedData simulated =
      simulate_truth_and_imu(config, rng, timesteps, ins_config, sensors);

  // the schedule is drawn once, so every filter sees the same fixes
  std::vector<std::string> names;
  for (const Sensor &sensor : sensors) {
    names.push_back(sensor.name);
  }
  const std::vector<std::vector<bool>> schedules =
      build_sensor_schedules(config, rng, names, timesteps, ins_config.dt);
  for (std::size_t i = 0; i < sensors.size(); i++) {
    sensors[i].due = schedules[i];
  }

  // With draw_initial_error set, the prior mean is drawn around the true
  // initial state, x_prior = x_true (+) L w with P0 = L L^T and w standard
  // normal on the 15D error state, so the prior is honest as the consistency
  // tests require, as in the 2D scenario. It is drawn last, so the truth, the
  // IMU data and the schedules a seed gives do not depend on it. Without it the
  // prior mean is x0 exactly, which the poor initialization cases use to place
  // a deliberate, known error in the prior.
  Eigen::VectorXd x_prior = x0;
  if (config["draw_initial_error"].as<bool>(false)) {
    std::normal_distribution<double> standard_normal(0.0, 1.0);
    Eigen::VectorXd draw(p0.rows());
    for (Eigen::Index i = 0; i < draw.size(); i++) {
      draw(i) = standard_normal(rng);
    }
    x_prior = motion_model->composition_plus(simulated.x_true_initial,
                                             p0.llt().matrixL() * draw);
  }

  return StrapdownINS3DScenario{
      FilterConfig{.x_prior = x_prior, .P_prior = p0, .motion_model = motion_model},
      SmootherConfig{
          .x_prior = x_prior, .P_prior = p0, .motion_model = motion_model},
      std::move(simulated), std::move(sensors)};
}

// The estimators a config asks for, in the order they are run. Each is a
// filter with its smoother: ekf is the EKF with the ERTS, ukf the UKF with the
// URTSS, iekf the IEKF with the ERTS and ieks the IEKF with the IEKS. A config
// without the estimators key runs ekf and ukf, and iekf and ieks where
// run_iekf and run_ieks are set.
std::vector<std::string> read_estimator_names(const YAML::Node &config) {
  if (config["estimators"]) {
    return config["estimators"].as<std::vector<std::string>>();
  }
  std::vector<std::string> names{"ekf", "ukf"};
  if (config["run_iekf"].as<bool>(false)) {
    names.push_back("iekf");
  }
  if (config["run_ieks"].as<bool>(false)) {
    names.push_back("ieks");
  }
  return names;
}

// Runs the estimators the config asks for over the scenario and writes the
// results of each, with its name as the prefix of the files.
void run_strapdown_ins_3d_estimators(const YAML::Node &config,
                                     const StrapdownINS3DScenario &scenario,
                                     const std::filesystem::path &output_dir) {
  const FilterConfig &filter_config = scenario.filter_config;
  const SmootherConfig &smoother_config = scenario.smoother_config;
  const std::vector<Input> &inputs = scenario.simulated.inputs;

  std::filesystem::create_directories(output_dir);
  scenario.simulated.truth_result.to_csv((output_dir / "truth.csv").string());

  for (const std::string &name : read_estimator_names(config)) {
    if (name == "ekf") {
      ExtendedKalmanFilter ekf(filter_config);
      ERTSSmoother erts(smoother_config);
      write_estimator_run(
          output_dir, "ekf_",
          run_estimator(ekf, erts, filter_config, smoother_config, inputs,
                        scenario.sensors));
    } else if (name == "ukf") {
      // the unscented transform works on the error state, so on the covariance
      const TransformConfig transform_config{
          .alpha = config["ukf_alpha"].as<double>(0.3),
          .beta = config["ukf_beta"].as<double>(2.0),
          .kappa = config["ukf_kappa"].as<double>(0.0),
          .dimension = static_cast<int>(filter_config.P_prior.rows())};
      UnscentedKalmanFilter ukf(filter_config, transform_config);
      URTSSmoother urts(smoother_config, transform_config);
      write_estimator_run(
          output_dir, "ukf_",
          run_estimator(ukf, urts, filter_config, smoother_config, inputs,
                        scenario.sensors));
    } else if (name == "iekf") {
      IteratedExtendedKalmanFilter iekf(filter_config, read_lm_config(config));
      ERTSSmoother erts(smoother_config);
      write_estimator_run(
          output_dir, "iekf_",
          run_estimator(iekf, erts, filter_config, smoother_config, inputs,
                        scenario.sensors));
    } else if (name == "ieks") {
      const LevenbergMarquardtConfig lm_config = read_lm_config(config);
      IteratedExtendedKalmanFilter iekf(filter_config, lm_config);
      // the smoother may stop at a looser step than the filter, its iterations
      // each run over the whole trajectory
      LevenbergMarquardtConfig smoother_lm_config = lm_config;
      smoother_lm_config.step_tolerance =
          config["smoother_step_tolerance"].as<double>(lm_config.step_tolerance);
      IteratedExtendedKalmanSmoother ieks(smoother_config, smoother_lm_config);
      write_estimator_run(
          output_dir, "ieks_",
          run_estimator(iekf, ieks, filter_config, smoother_config, inputs,
                        scenario.sensors));
    } else {
      throw std::runtime_error("unknown estimator: " + name);
    }
  }
}

} // namespace

void run_strapdown_ins_3d(const YAML::Node &config,
                          const std::filesystem::path &output_dir) {
  std::mt19937_64 rng(config["seed"].as<std::uint64_t>());
  const int timesteps = config["timesteps"].as<int>();

  const StrapdownINS3DScenario scenario =
      build_strapdown_ins_3d(config, rng, timesteps);
  run_strapdown_ins_3d_estimators(config, scenario, output_dir);

  std::cout << "Wrote " << timesteps << " timesteps to " << output_dir << "\n";
}

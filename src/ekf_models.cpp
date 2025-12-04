#include "ekf_models.hpp"
#include "utilities.h"

#include <cmath>

namespace {

constexpr double DEG2RAD = 3.14159265358979323846 / 180.0;

struct GpsReference {
  double lat_offset;
  double lat_coeff_x;
  double lat_coeff_y;
  double lon_offset;
  double lon_coeff_x;
  double lon_coeff_y;
  double alt_offset;
  double alt_scale;
};

GpsReference makeGpsReference() {
  GpsReference ref;
  ref.lat_offset  = -42.986687523586;
  ref.lat_coeff_x = -2.972521019926e-06;
  ref.lat_coeff_y =  8.524838474678e-06;

  ref.lon_offset  = -23.202502046714;
  ref.lon_coeff_x =  1.165610021276e-05;
  ref.lon_coeff_y =  4.179463997869e-06;

  ref.alt_offset  = 18.30281105493;
  ref.alt_scale   =  1.00816107377;

  return ref;
}

const GpsReference& gpsReference() {
  static const GpsReference ref = makeGpsReference();
  return ref;
}

}  // namespace

/**
   TODO
   Fill in the value of the process covariance matrix. The rows/columns of C are
   in the following order [POS_X POS_Y POS_Z ROT_R ROT_P ROT_Y ].
   \param[out] Q Covariance matrix of the system.
   \param state_in    The current state estimate
   \param v           The input linear velocity
   \param w           The input angular velocity
   \param dt          Delta time
*/
void sys_evaluate_WMWt( double WMWt[6][6], const State& state, double v, double w, double dt ){

  (void)state;

  for( int r=0; r<6; r++ )
    for( int c=0; c<6; c++ )
      WMWt[r][c] = 0.0;

  // Noise grows slightly with speed but retains a large minimum term so that
  // GPS/IMU can always rein in the estimate once the robot slows down.
  const double v_abs = std::fabs(v);
  const double w_abs = std::fabs(w);

  const double sigma_pos = (0.15 + 0.03 * v_abs) * dt;  // [m]
  const double sigma_rot = (0.03 + 0.05 * w_abs) * dt;  // [rad]

  const double var_pos = sigma_pos * sigma_pos;
  const double var_rot = sigma_rot * sigma_rot;

  WMWt[State::POS_X][State::POS_X] = var_pos;
  WMWt[State::POS_Y][State::POS_Y] = var_pos;
  WMWt[State::POS_Z][State::POS_Z] = var_pos * 1.5;  // allow extra vertical drift

  WMWt[State::ROT_R][State::ROT_R] = var_rot;
  WMWt[State::ROT_P][State::ROT_P] = var_rot;
  WMWt[State::ROT_Y][State::ROT_Y] = var_rot;
}

/**
   TODO
   Fill in the value of the measurement covariance matrix. The rows/columns of C
   are in the following order [POS_X POS_Y POS_Z ROT_R ROT_P ROT_Y ]
   \param[out] R Covariance matrix of the sensors.
   \param state_in    The current state estimate
*/
void meas_evaluate_R( double R[6][6], const State& state ){

  (void)state;

  for( int r=0; r<6; r++ )
    for( int c=0; c<6; c++ )
      R[r][c] = 0.0;

  const auto& gps = gpsReference();

  // GPS noise (first three rows/cols: latitude, longitude, altitude).
  // Specify desired metric accuracy, then convert to degrees.
  const double sigma_gps_xy_m = 0.2;   // ≈20 cm ENU std-dev, heavily trust GPS when stopped
  const double sigma_gps_z_m  = 0.5;   // altitude still noisier but bounded

  const double lat_grad_norm = std::sqrt(
      gps.lat_coeff_x * gps.lat_coeff_x +
      gps.lat_coeff_y * gps.lat_coeff_y );
  const double lon_grad_norm = std::sqrt(
      gps.lon_coeff_x * gps.lon_coeff_x +
      gps.lon_coeff_y * gps.lon_coeff_y );

  const double sigma_gps_lat_deg = sigma_gps_xy_m * lat_grad_norm;
  const double sigma_gps_lon_deg = sigma_gps_xy_m * lon_grad_norm;
  const double sigma_gps_alt     = sigma_gps_z_m  * std::fabs(gps.alt_scale);

  const double var_gps_lat = sigma_gps_lat_deg * sigma_gps_lat_deg;
  const double var_gps_lon = sigma_gps_lon_deg * sigma_gps_lon_deg;
  const double var_gps_alt = sigma_gps_alt     * sigma_gps_alt;

  R[State::POS_X][State::POS_X] = var_gps_lat;  // latitude variance
  R[State::POS_Y][State::POS_Y] = var_gps_lon;  // longitude variance
  R[State::POS_Z][State::POS_Z] = var_gps_alt;  // altitude variance

  // IMU noise (roll, pitch, yaw) expressed in radians.
  const double deg2rad = DEG2RAD;
  const double sigma_imu_roll  = 0.3 * deg2rad;  // ≈0.3°
  const double sigma_imu_pitch = 0.3 * deg2rad;
  const double sigma_imu_yaw   = 0.8 * deg2rad;  // yaw still slightly noisier

  const double var_imu_roll  = sigma_imu_roll  * sigma_imu_roll;
  const double var_imu_pitch = sigma_imu_pitch * sigma_imu_pitch;
  const double var_imu_yaw   = sigma_imu_yaw   * sigma_imu_yaw;

  R[State::ROT_R][State::ROT_R] = var_imu_roll;
  R[State::ROT_P][State::ROT_P] = var_imu_pitch;
  R[State::ROT_Y][State::ROT_Y] = var_imu_yaw;
}


/**
   TODO
   Evaluate the system function.
   Compute the process model.
   This function returns the prediction of the next state based on the 
   current state estimate and the commmand input (linear/angular velocities).
   \param state_in    The current state estimate
   \param v           The input linear velocity
   \param w           The input angular velocity
   \param dt          Delta time
*/
State sys_evaluate_f( const State& state_in, double v, double w, double dt ){

  State state_out = state_in;

  // Current roll, pitch, yaw
  const double r = state_in.x[State::ROT_R];
  const double p = state_in.x[State::ROT_P];
  const double y = state_in.x[State::ROT_Y];

  // Cache trigonometric functions
  const double cr = std::cos(r);
  const double sr = std::sin(r);
  const double cp = std::cos(p);
  const double sp = std::sin(p);
  const double cy = std::cos(y);
  const double sy = std::sin(y);

  // Project forward velocity expressed in the body frame into the world frame.
  // For R = Rx(r) * Ry(p) * Rz(y), the body X-axis maps to:
  const double vx = v * (cp * cy);
  const double vy = v * (sp * sr * cy + sy * cr);
  const double vz = v * (-sp * cr * cy + sr * sy);

  // Integrate position with a simple Euler step.
  state_out.x[State::POS_X] += vx * dt;
  state_out.x[State::POS_Y] += vy * dt;
  state_out.x[State::POS_Z] += vz * dt;

  // Roll/pitch are not driven directly by the command input; they stay constant
  // and are corrected by the IMU updates and process noise.
  state_out.x[State::ROT_R] = r;
  state_out.x[State::ROT_P] = p;

  // Yaw evolves using the commanded angular velocity.
  state_out.x[State::ROT_Y] = y + w * dt;

  return state_out;
}

/**
   TODO
   Evaluate the system Jacobian.
   This function evaluates the Jacobian of the system functions g (see 
   sys_evaluate_g). The entry G[i][j] represents ( d g_i / d s_j )
   \param[out] G      The 6x6 Jacobian of the function g
   \param state       The state of the robot
   \param v           The input linear velocity
   \param w           The input angular velocity
   \param dt          Delta time
*/
void sys_evaluate_A( double A[6][6], const State& state, double v, double w, double dt ){
  
  for( int r=0; r<6; r++ )
    for( int c=0; c<6; c++ )
      A[r][c] = 0.0;
  
  // Current orientation
  const double roll  = state.x[State::ROT_R];
  const double pitch = state.x[State::ROT_P];
  const double yaw   = state.x[State::ROT_Y];

  const double cr = std::cos(roll);
  const double sr = std::sin(roll);
  const double cp = std::cos(pitch);
  const double sp = std::sin(pitch);
  const double cy = std::cos(yaw);
  const double sy = std::sin(yaw);

  // Identity terms
  A[State::POS_X][State::POS_X] = 1.0;
  A[State::POS_Y][State::POS_Y] = 1.0;
  A[State::POS_Z][State::POS_Z] = 1.0;
  A[State::ROT_R][State::ROT_R] = 1.0;
  A[State::ROT_P][State::ROT_P] = 1.0;
  A[State::ROT_Y][State::ROT_Y] = 1.0;

  // Partial derivatives of position wrt roll/pitch/yaw (scaled by dt).
  // x' = x + vx * dt,  vx = v * cp * cy
  A[State::POS_X][State::ROT_P] += (-v * sp * cy) * dt;
  A[State::POS_X][State::ROT_Y] += (-v * cp * sy) * dt;

  // y' = y + vy * dt, vy = v * ( sp*sr*cy + sy*cr )
  A[State::POS_Y][State::ROT_R] += v * ( sp*cr*cy - sy*sr ) * dt;
  A[State::POS_Y][State::ROT_P] += v * ( cp*sr*cy ) * dt;
  A[State::POS_Y][State::ROT_Y] += v * ( -sp*sr*sy + cy*cr ) * dt;

  // z' = z + vz * dt, vz = v * ( -sp*cr*cy + sr*sy )
  A[State::POS_Z][State::ROT_R] += v * ( sp*sr*cy + cr*sy ) * dt;
  A[State::POS_Z][State::ROT_P] += v * ( -cp*cr*cy ) * dt;
  A[State::POS_Z][State::ROT_Y] += v * (  sp*cr*sy + sr*cy ) * dt;

}

/**
   TODO
   Evaluate the GPS observation function.
   This function returns the expected satellite fix given the state of the robot
   \param state The state estimate
   \return      A satellite navigation fix (only the latitute, longitude
                and altitude members are used)
*/
sensor_msgs::msg::NavSatFix meas_evaluate_gps( const State& state ){

  sensor_msgs::msg::NavSatFix nsf;

  const double x = state.x[State::POS_X];  // East
  const double y = state.x[State::POS_Y];  // North
  const double z = state.x[State::POS_Z];  // Up

  const auto& gps = gpsReference();

  const double lat = gps.lat_offset + gps.lat_coeff_x * x + gps.lat_coeff_y * y;
  const double lon = gps.lon_offset + gps.lon_coeff_x * x + gps.lon_coeff_y * y;
  const double alt = gps.alt_offset + gps.alt_scale * z;

  nsf.latitude  = lat;
  nsf.longitude = lon;
  nsf.altitude  = alt;

  return nsf;
}

/**
   TODO
   Evaluate the IMU observation function.
   This function computes the expected imu orientation given the state of the 
   robot.
   \param state_in The current state estimate
   \return         A inertial navigation unit measurement (only the orientation
                   member is used).
*/
sensor_msgs::msg::RPY meas_evaluate_imu( const State& state ){
  sensor_msgs::msg::RPY rpy;

  // Direct mapping from state to roll/pitch/yaw.
  rpy.roll  = state.x[State::ROT_R];
  rpy.pitch = state.x[State::ROT_P];
  rpy.yaw   = state.x[State::ROT_Y];

  return rpy;
}

/** 
    TODO
    Observation Jacobian of the GPS
    This function returns the 3x3 observation Jacobian of the GPS. Essentially,
    this is the Jacobian of your meas_evaluate_gps function.
    \param[out] Hgps The 3x3 GPS Jacobian.
    \param[in]  state The state of the robot
*/
void meas_evaluate_Hgps( double Hgps[3][3], const State& state ){

  (void)state;

  for( int r = 0; r < 3; ++r )
    for( int c = 0; c < 3; ++c )
      Hgps[r][c] = 0.0;

  const auto& gps = gpsReference();

  // lat = offset + ax * x + ay * y
  Hgps[0][0] = gps.lat_coeff_x;
  Hgps[0][1] = gps.lat_coeff_y;

  // lon = offset + bx * x + by * y
  Hgps[1][0] = gps.lon_coeff_x;
  Hgps[1][1] = gps.lon_coeff_y;

  // alt = offset + c * z
  Hgps[2][2] = gps.alt_scale;
}

/** 
    Observation Jacobian of the IMU
    This function returns the 3x3 observation Jacobian of the IMU. Essentially,
    this is the Jacobian of your meas_evaluate_imu function.
    \param[out] Himu The 3x3 IMU Jacobian.
    \param[in]  state The state of the robot
*/
void meas_evaluate_Himu( double Himu[3][3], const State& state ){

  (void)state;

  for( int r = 0; r < 3; ++r )
    for( int c = 0; c < 3; ++c )
      Himu[r][c] = 0.0;

  // Measurement model is identity for roll/pitch/yaw.
  Himu[0][0] = 1.0;  // d roll / d r
  Himu[1][1] = 1.0;  // d pitch / d p
  Himu[2][2] = 1.0;  // d yaw / d y

}

#include <Arduino.h>

#include "ICM20948_IMU/ICM_20948.h"
#include "MadgwickAHRS/MadgwickAHRS.h"
#include "TinyGPS+/TinyGPSPlus.h"
#include "utils.h"



#define MG_TO_MS2 0.00980665

#define IMU_SAMPLE_RATE_MS 10
#define GPS_SAMPLE_RATE_MS 100

#define MOTOR_VELOCITY_TO_PWM 200 // conversion factor between m/s velocity and pwm that the robot will use


#define IMU_SDA_PIN 20
#define IMU_SCL_PIN 21
#define IMU_CLOCK_RATE 400000



#define GPS_TX_PIN 0
#define GPS_RX_PIN 1
#define GPS_SERIAL_BAUD_RATE 115200


#define MOTOR_RIGHT_IN1_PIN     2
#define MOTOR_RIGHT_IN2_PIN     3
#define MOTOR_LEFT_IN1_PIN      4
#define MOTOR_LEFT_IN2_PIN      5
#define MOTOR_LEFT_ENABLE_PIN   7
#define MOTOR_RIGHT_ENABLE_PIN  8

#define DISTANCE_BETWEEN_LEFT_AND_RIGHT_WHEELS 0.1  // in meters
#define MAX_MOTOR_SPEED 1.0 // meters/ second




// IMU calibration coefficients from the imu calibration node
// Calibrated value = SCALE_FACTOR * (raw - BIAS)
static const float GYRO_BIAS_DPS[3] = {1.204318f, 1.087758f, -0.380422f};  // degrees per second = dps

static const float ACCELERATION_BIAS_MG[3] = {-8.468189f, -16.215928f, -1.662689f};  // milligravs = mg

static const float ACCELERATION_SCALE_FACTOR[3] = {0.999050f, 0.998098f, 0.984657f};


// Magnetometer calibration coefficients
// Calibrated value = SCALE_FACTOR * (raw - BIAS)
static const float MAGNETIC_BIAS_UT[3] = {0.0f, 0.0f, 0.0f}; // microteslas = uT

static const float MAGNETIC_SCALE_FACTOR[3] = {1.0f, 1.0f, 1.0f};





struct __attribute__((packed)) VelocityPayload {
    float linear_x;
    float angular_z;
};



struct RawImuData {
    float ax, ay, az;  // milligravs (mG)
    float gx, gy, gz;  // degrees per second (dps)
    float mx, my, mz;  // microteslas (uT)
};

struct __attribute__((packed)) ImuPayload {
    float  orientation[4];                    // w, x, y, z
    double orientation_covariance[9];         // row major 3x3 matrix
    float  angular_velocity[3];               // x, y, z
    double angular_velocity_covariance[9];    // row major 3x3 matrix
    float  linear_acceleration[3];            // x, y, z
    double linear_acceleration_covariance[9]; // row major 3x3 matrix
};


struct __attribute__((packed)) GpsPayload {
    double longitude;
    double latitude;
    double altitude;
    double position_covariance[9];            // row-major 3x3
    double linear_velocity[3];                // East (x), North (y), Up (z) in m/s (ENU)
    double linear_velocity_covariance[9];     // row-major 3x3
};



ICM_20948_I2C imu;
Madgwick filter;

TinyGPSPlus gps;
TinyGPSCustom epeNorth(gps, "PQTMEPE", 2);
TinyGPSCustom epeEast(gps, "PQTMEPE", 3);
TinyGPSCustom epeDown(gps, "PQTMEPE", 4);

// $PQTMVEL,<MsgVer>,<Time>,<VelN>,<VelE>,<VelD>,<GrdSpd>,<Spd>,<COG>,<GrdSpdAcc>,<SpdAcc>,<HeadingAcc>*<Checksum>
TinyGPSCustom velNorth(gps, "PQTMVEL", 3);
TinyGPSCustom velEast(gps, "PQTMVEL", 4);
TinyGPSCustom velDown(gps, "PQTMVEL", 5);
TinyGPSCustom velGrdSpd(gps, "PQTMVEL", 6);
TinyGPSCustom velGrdSpdAcc(gps, "PQTMVEL", 9);
TinyGPSCustom velSpdAcc(gps, "PQTMVEL", 10);



bool init_imu() {

    Wire.setSDA(IMU_SDA_PIN);
    Wire.setSCL(IMU_SCL_PIN);

    Wire.begin();
    Wire.setClock(IMU_CLOCK_RATE);

    for (int i = 0; i < 10; i++) {

        if (imu.begin(Wire, 1) == ICM_20948_Stat_Ok) {
            ICM_20948_dlpcfg_t dlpcfg;
            dlpcfg.a = acc_d23bw9_n34bw4;
            dlpcfg.g = gyr_d23bw9_n35bw9;
            imu.setDLPFcfg((ICM_20948_Internal_Acc | ICM_20948_Internal_Gyr), dlpcfg);
            imu.enableDLPF((ICM_20948_Internal_Acc | ICM_20948_Internal_Gyr), true);

            filter.begin(1/(IMU_SAMPLE_RATE_MS / 1000.0));
            return true;
        }
        delay(500);
    }

     return false;
}


void init_gps() {
    Serial1.setRX(GPS_RX_PIN);
    Serial1.setTX(GPS_TX_PIN);
    Serial1.setFIFOSize(512);
    Serial1.begin(GPS_SERIAL_BAUD_RATE);

    // Enable $PQTMEPE (version 2) at 1 message per navigation epoch
    // This controls the covariance matrix outputs
    Serial1.print("$PQTMCFGMSGRATE,W,PQTMEPE,1,2*1D\r\n");

    // Enable $PQTMVEL (version 1) at 1 message per navigation epoch
    // This controls the velocity outputs and velocity accuracy
    Serial1.print("$PQTMCFGMSGRATE,W,PQTMVEL,1,1*11\r\n");
}



void init_motors() {
    pinMode(MOTOR_RIGHT_IN1_PIN,     OUTPUT);
    pinMode(MOTOR_RIGHT_IN2_PIN,     OUTPUT);
    pinMode(MOTOR_LEFT_IN1_PIN,      OUTPUT);
    pinMode(MOTOR_LEFT_IN2_PIN,      OUTPUT);
    pinMode(MOTOR_LEFT_ENABLE_PIN,   OUTPUT);
    pinMode(MOTOR_RIGHT_ENABLE_PIN,  OUTPUT);

    digitalWrite(MOTOR_LEFT_ENABLE_PIN,  HIGH);
    digitalWrite(MOTOR_RIGHT_ENABLE_PIN, HIGH);
}



// assumes that init_imu has returned true
bool read_raw_imu_data(RawImuData &raw_data) {
    static unsigned long last_imu_time_ms = 0;
    unsigned long time_now = millis();
    if (time_now - last_imu_time_ms < IMU_SAMPLE_RATE_MS) return false;
    if (!imu.dataReady()) return false;
    last_imu_time_ms = time_now;

    // ax/ay/az => x, y, z acceleration (mG)
    // gx/gy/gz => x, y, z angular velocity (dps)
    // mx/my/mz => x, y, z magnetic field (uT)
    imu.getAGMT();

    raw_data.ax = imu.accX(); raw_data.ay = imu.accY(); raw_data.az = imu.accZ();
    raw_data.gx = imu.gyrX(); raw_data.gy = imu.gyrY(); raw_data.gz = imu.gyrZ();
    raw_data.mx = imu.magX(); raw_data.my = imu.magY(); raw_data.mz = imu.magZ();

    return true;
}


// assumes that init_imu has returned true
bool read_imu(ImuPayload &imu_data) {
    RawImuData raw;
    if (!read_raw_imu_data(raw)) return false;

    // Apply accelerometer calibration (SCALE_FACTOR * (raw - BIAS))
    float ax = ACCELERATION_SCALE_FACTOR[0] * (raw.ax - ACCELERATION_BIAS_MG[0]);
    float ay = ACCELERATION_SCALE_FACTOR[1] * (raw.ay - ACCELERATION_BIAS_MG[1]);
    float az = ACCELERATION_SCALE_FACTOR[2] * (raw.az - ACCELERATION_BIAS_MG[2]);

    // Apply gyroscope calibration (raw - BIAS)
    float gx = raw.gx - GYRO_BIAS_DPS[0];
    float gy = raw.gy - GYRO_BIAS_DPS[1];
    float gz = raw.gz - GYRO_BIAS_DPS[2];

    // Apply magnetometer calibration (SCALE_FACTOR * (raw - BIAS))
    float mx = MAGNETIC_SCALE_FACTOR[0] * (raw.mx - MAGNETIC_BIAS_UT[0]);
    float my = MAGNETIC_SCALE_FACTOR[1] * (raw.my - MAGNETIC_BIAS_UT[1]);
    float mz = MAGNETIC_SCALE_FACTOR[2] * (raw.mz - MAGNETIC_BIAS_UT[2]);


    // Update the Madgwick filter (ICM-20948 internal AK09916 mag Y and Z axes are inverted relative to accel/gyro).
    // Note: Madgwick outputs orientation in NWU (yaw=0 points Magnetic North)
    filter.update(gx, gy, gz, ax, ay, az, mx, -my, -mz);

    float roll = filter.getRollRadians();
    float pitch = filter.getPitchRadians();
    float yaw = filter.getYawRadians();


    // Populate the output struct
    auto [w, x, y, z] = roll_pitch_yaw_to_quaternion(roll, pitch, yaw);
    imu_data.orientation[0] = w;
    imu_data.orientation[1] = x;
    imu_data.orientation[2] = y;
    imu_data.orientation[3] = z;

    imu_data.angular_velocity[0] = gx * DEG_TO_RAD;
    imu_data.angular_velocity[1] = gy * DEG_TO_RAD;
    imu_data.angular_velocity[2] = gz * DEG_TO_RAD;

    imu_data.linear_acceleration[0] = ax * MG_TO_MS2;  // convert milligrav (1 grav is 9.81 m/s^2) to m/s^2
    imu_data.linear_acceleration[1] = ay * MG_TO_MS2;
    imu_data.linear_acceleration[2] = az * MG_TO_MS2;

    for (int i = 0; i < 9; i++) {
        imu_data.orientation_covariance[i] = 0.0;
        imu_data.angular_velocity_covariance[i] = 0.0;
        imu_data.linear_acceleration_covariance[i] = 0.0;
    }

    // Orientation covariance (rad^2): roll, pitch, yaw
    imu_data.orientation_covariance[0] = 0.0012; // Roll
    imu_data.orientation_covariance[4] = 0.0012; // Pitch
    imu_data.orientation_covariance[8] = 0.02;   // Yaw

    // Angular velocity covariance ((rad/s)^2): x, y, z
    imu_data.angular_velocity_covariance[0] = 0.0005;
    imu_data.angular_velocity_covariance[4] = 0.0005;
    imu_data.angular_velocity_covariance[8] = 0.0005;

    // Linear acceleration covariance ((m/s^2)^2): x, y, z
    imu_data.linear_acceleration_covariance[0] = 0.02;
    imu_data.linear_acceleration_covariance[4] = 0.02;
    imu_data.linear_acceleration_covariance[8] = 0.02;


    return true;
}



bool read_gps(GpsPayload &gps_data) {
    while (Serial1.available() > 0) {
        gps.encode(Serial1.read());
    }

    static unsigned long last_gps_time_ms = 0;
    unsigned long time_now = millis();
    if (time_now - last_gps_time_ms < GPS_SAMPLE_RATE_MS) return false;
    if (!gps.location.isUpdated() || !gps.location.isValid() || gps.location.age() > 2000) return false;
    last_gps_time_ms = time_now;

    gps_data.longitude = gps.location.lng();
    gps_data.latitude = gps.location.lat();

    if (gps.altitude.isValid()) {
        gps_data.altitude = gps.altitude.meters();
    }
    else {
        gps_data.altitude = 0.0;
    }


    for (int i = 0; i < 9; i++) {
        gps_data.position_covariance[i] = 0.0;
        gps_data.linear_velocity_covariance[i] = 0.0;
    }

    if (epeEast.isValid() && epeNorth.isValid() && epeDown.isValid() &&
        epeEast.age() < 2000 && epeNorth.age() < 2000 && epeDown.age() < 2000) {
        double std_e = atof(epeEast.value());
        double std_n = atof(epeNorth.value());
        double std_u = atof(epeDown.value());

        gps_data.position_covariance[0] = std_e * std_e; // East variance
        gps_data.position_covariance[4] = std_n * std_n; // North variance
        gps_data.position_covariance[8] = std_u * std_u; // Up variance
    }
    else {
        // just use a worse error estimate if we can't get the actual covariances
        double hdop = gps.hdop.isValid() ? gps.hdop.hdop() : 5.0;
        double std_h = hdop * 2.5;
        double std_v = std_h * 2.0;

        gps_data.position_covariance[0] = std_h * std_h;
        gps_data.position_covariance[4] = std_h * std_h;
        gps_data.position_covariance[8] = std_v * std_v;
    }



    // Velocity extraction: try Quectel $PQTMVEL message first, then fallback to standard NMEA speed/course
    if (velEast.isValid() && velNorth.isValid() &&
        velEast.age() < 2000 && velNorth.age() < 2000) {
        double v_e = atof(velEast.value());
        double v_n = atof(velNorth.value());
        double v_u = (velDown.isValid() && velDown.age() < 2000) ? -atof(velDown.value()) : 0.0; // NED down to ENU up

        gps_data.linear_velocity[0] = v_e;
        gps_data.linear_velocity[1] = v_n;
        gps_data.linear_velocity[2] = v_u;

        double std_v_h = 0.1; // Default horizontal speed standard deviation (m/s)
        if (velGrdSpdAcc.isValid() && velGrdSpdAcc.age() < 2000) {
            std_v_h = atof(velGrdSpdAcc.value());
        }
        double std_v_u = std_v_h * 2.0;
        if (velSpdAcc.isValid() && velSpdAcc.age() < 2000) {
            std_v_u = atof(velSpdAcc.value());
        }

        gps_data.linear_velocity_covariance[0] = std_v_h * std_v_h; // East velocity variance
        gps_data.linear_velocity_covariance[4] = std_v_h * std_v_h; // North velocity variance
        gps_data.linear_velocity_covariance[8] = std_v_u * std_v_u; // Up velocity variance
    }
    else if (gps.speed.isValid() && gps.speed.age() < 2000) {
        double speed_mps = gps.speed.mps();
        double course_rad = (gps.course.isValid() && gps.course.age() < 2000) ? (gps.course.deg() * DEG_TO_RAD) : 0.0;

        gps_data.linear_velocity[0] = speed_mps * sin(course_rad);
        gps_data.linear_velocity[1] = speed_mps * cos(course_rad);
        gps_data.linear_velocity[2] = 0.0;

        // Conservative fallback variance estimate
        double std_v = 0.15;
        gps_data.linear_velocity_covariance[0] = std_v * std_v;
        gps_data.linear_velocity_covariance[4] = std_v * std_v;
        gps_data.linear_velocity_covariance[8] = (std_v * 2.0) * (std_v * 2.0);
    }
    else {
        gps_data.linear_velocity[0] = 0.0;
        gps_data.linear_velocity[1] = 0.0;
        gps_data.linear_velocity[2] = 0.0;

        // set variance super high if its not available
        gps_data.linear_velocity_covariance[0] = 1000.0;
        gps_data.linear_velocity_covariance[4] = 1000.0;
        gps_data.linear_velocity_covariance[8] = 1000.0;
    }

    return true;
}

void write_gps_rtcm(const uint8_t *data, size_t len) {
    Serial1.write(data, len);
}




void set_robot_desired_velocity(float linear_x, float angular_z) {

    // inverse kinematics to figure out the left and right motor velocities required for skid steer
    float left_motor_velocity = linear_x - ((angular_z * DISTANCE_BETWEEN_LEFT_AND_RIGHT_WHEELS)/2);
    float right_motor_velocity = linear_x + ((angular_z * DISTANCE_BETWEEN_LEFT_AND_RIGHT_WHEELS)/2);

    float max_magnitude = max(abs(left_motor_velocity), abs(right_motor_velocity));
    if (max_magnitude > MAX_MOTOR_SPEED) {
        left_motor_velocity  = (left_motor_velocity / max_magnitude) * MAX_MOTOR_SPEED;
        right_motor_velocity = (right_motor_velocity / max_magnitude) * MAX_MOTOR_SPEED;
    }

    // Normalize to [-255, 255] for the PWM output that we will give the motor controller
    int left_motor_velocity_normalized  = round(255 * (left_motor_velocity / MAX_MOTOR_SPEED));
    int right_motor_velocity_normalized = round(255 * (right_motor_velocity / MAX_MOTOR_SPEED));


    if (left_motor_velocity_normalized > 0) {
        analogWrite(MOTOR_LEFT_IN1_PIN, 0);
        analogWrite(MOTOR_LEFT_IN2_PIN, left_motor_velocity_normalized);
    }
    else {
        analogWrite(MOTOR_LEFT_IN1_PIN, -left_motor_velocity_normalized);
        analogWrite(MOTOR_LEFT_IN2_PIN, 0);
    }


    if (right_motor_velocity_normalized > 0) {
        analogWrite(MOTOR_RIGHT_IN1_PIN, 0);
        analogWrite(MOTOR_RIGHT_IN2_PIN, right_motor_velocity_normalized);
    }
    else {
        analogWrite(MOTOR_RIGHT_IN1_PIN, -right_motor_velocity_normalized);
        analogWrite(MOTOR_RIGHT_IN2_PIN, 0);
    }
}

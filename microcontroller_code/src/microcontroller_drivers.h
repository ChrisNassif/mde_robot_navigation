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





struct __attribute__((packed)) VelocityPayload {
    float linear_x;
    float angular_z;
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
};



bool imuOK = false;
ICM_20948_I2C imu;
Madgwick filter;

TinyGPSPlus gps;
TinyGPSCustom epeNorth(gps, "PQTMEPE", 2);
TinyGPSCustom epeEast(gps, "PQTMEPE", 3);
TinyGPSCustom epeDown(gps, "PQTMEPE", 4);



void initIMU() {

    Wire.setSDA(IMU_SDA_PIN);
    Wire.setSCL(IMU_SCL_PIN);

    Wire.begin();
    Wire.setClock(IMU_CLOCK_RATE);

    for (int i = 0; i < 10; i++) {

        if (imu.begin(Wire, 1) == ICM_20948_Stat_Ok) {
            imuOK = true;
            filter.begin(1/(IMU_SAMPLE_RATE_MS / 1000.0));
            return;
        }
        delay(500);
    }

    imuOK = false;
}


void initGPS() {
    Serial1.setRX(GPS_RX_PIN);
    Serial1.setTX(GPS_TX_PIN);
    Serial1.setFIFOSize(512);
    Serial1.begin(GPS_SERIAL_BAUD_RATE);

    // Enable $PQTMEPE (version 2) at 1 message per navigation epoch
    // This controls the covariance matrix outputs
    Serial1.print("$PQTMCFGMSGRATE,W,PQTMEPE,1,2*1D\r\n");
}


void initMotors() {
    pinMode(MOTOR_RIGHT_IN1_PIN,     OUTPUT);
    pinMode(MOTOR_RIGHT_IN2_PIN,     OUTPUT);
    pinMode(MOTOR_LEFT_IN1_PIN,      OUTPUT);
    pinMode(MOTOR_LEFT_IN2_PIN,      OUTPUT);
    pinMode(MOTOR_LEFT_ENABLE_PIN,   OUTPUT);
    pinMode(MOTOR_RIGHT_ENABLE_PIN,  OUTPUT);

    digitalWrite(MOTOR_LEFT_ENABLE_PIN,  HIGH);
    digitalWrite(MOTOR_RIGHT_ENABLE_PIN, HIGH);
}




bool read_imu(ImuPayload &imu_data) {

    if (!imuOK || !imu.dataReady()) return false;


    // ax/ay/az => x, y, z accleration
    // gx/gy/gz => x, y, z angular acceleration
    // mx/my/mz => x, y, z magnetic field


    // read data from the IMU
    imu.getAGMT();

    float ax = imu.accX();
    float ay = imu.accY();
    float az = imu.accZ();

    float gx = imu.gyrX();
    float gy = imu.gyrY();
    float gz = imu.gyrZ();

    float mx = imu.magX();
    float my = imu.magY();
    float mz = imu.magZ();


    // Update the Madgwick filter
    filter.update(gx, gy, gz, ax, ay, az, mx, -my, -mz); // TODO make sure this is actually correct???

    float roll = filter.getRollRadians();
    float pitch = filter.getPitchRadians();
    float yaw = filter.getYawRadians();


    // Populate the output struct
    auto [w, x, y, z] = rollPitchYawToQuaternion(roll, pitch, yaw);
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

    if (!gps.location.isUpdated() || !gps.location.isValid() || gps.location.age() > 2000) return false;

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
    }

    if (epeEast.isValid() && epeNorth.isValid() && epeDown.isValid()) {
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

    return true;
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

#include <tuple>
#include <math.h>


// returns the values in w, x, y, z order for the quaternion
// see the following resource for more information about quaternions and the formula used here
// https://en.wikipedia.org/wiki/Conversion_between_quaternions_and_Euler_angles#Angles_(in_ZYX_sequence)_to_quaternion_conversion
std::tuple<float, float, float, float> rollPitchYawToQuaternion(float roll, float pitch, float yaw) {
    float cr = cos(roll / 2.0f);
    float sr = sin(roll / 2.0f);

    float cp = cos(pitch / 2.0f);
    float sp = sin(pitch / 2.0f);

    float cy = cos(yaw / 2.0f);
    float sy = sin(yaw / 2.0f);


    return {
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy
    };

}

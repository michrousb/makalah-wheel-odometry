#pragma once
#include <cmath>
struct Quaternion{
    double w{1}, x{0}, y{0}, z{0};
    static Quaternion fromYaw(double theta){
        return {
            std:: cos(theta/2.0),
            0.0,
            0.0,
            std::sin(theta/2.0)
        };
    }
    Quaternion operator*(const Quaternion& b) const {
        return {
            w*b.w - x*b.x - y*b.y - z*b.z,
            w*b.x + x*b.w + y*b.z - z*b.y,
            w*b.y - x*b.z + y*b.w + z*b.x,
            w*b.z + x*b.y - y*b.x + z*b.w
        };
    }
    void normalize(){
        double norm = std::sqrt(w*w + x*x + y*y + z*z);
        w /= norm;
        x /= norm;
        y /= norm;
        z /= norm;
    }
};
#pragma once
#include "matrix.hpp"
#include "quaternion.hpp"
#include <cmath>
#include <stdexcept>

class WheelOdometry {
    double r_, L_;
    Matrix3 T_ = Matrix3::identity();
    Quaternion q_{};

    public:
        WheelOdometry(double radius, double separation) //constructor
            : r_(radius), L_(separation) {
            if (!std::isfinite(r_) || !std::isfinite(L_) ||  r_ <= 0 || L_ <= 0)
                throw std::invalid_argument("Invalid wheel geometry");
            }
    
    void update(double dphiL, double dphiR) {
        double sL = r_ * dphiL;
        double sR = r_ * dphiR;
        //DDR
        double ds = (sL + sR) / 2.0;
        double dtheta = (sR - sL) / L_;

        double h = dtheta / 2.0;
        double sinc;

        if (std::abs(h) < 1e-8){
            sinc = 1-h*h/6;
        } else{
            sinc = std::sin(h)/h;
        }
        //perpindahan lokal robot
        double dx = ds * sinc * std :: cos(h);
        double dy = ds * sinc * std::sin(h);

        T_ = T_ * Matrix3::transform(dx, dy, dtheta);
        q_ = q_ * Quaternion::fromYaw(dtheta);
        q_.normalize();
    }

    double x() const { return T_.m[0][2]; }
    double y() const { return T_.m[1][2]; }
    double yaw() const {
        return std::atan2(T_.m[1][0], T_.m[0][0]);
    }

    Quaternion quaternion() const { return q_; }
    const Matrix3& transform() const { return T_; }

};
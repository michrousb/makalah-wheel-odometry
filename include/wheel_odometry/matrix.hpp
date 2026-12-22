#pragma once
#include <cmath>
struct Matrix3{
    double m[3][3] {};


    static Matrix3 identity(){
        Matrix3 T{};
        for (int i = 0; i<3; i++){
            T.m[i][i] = 1.0;
        }
        return T;
    }

    static Matrix3 transform(double x, double y, double theta){
        Matrix3 T = identity();
        T.m[0][0] = cos(theta);
        T.m[0][1] = -sin(theta);
        T.m[0][2] = x;
        T.m[1][0] = sin(theta);
        T.m[1][1] = cos(theta);
        T.m[1][2] = y;
        return T;
    }
    Matrix3 operator*(const Matrix3& B) const {
        Matrix3 C{};
        for (int i = 0; i<3; i++){
            for (int j = 0; j<3; j++){
                for (int k = 0; k<3; k++){
                    C.m[i][j] += this->m[i][k] * B.m[k][j];
                }
            }
        }
        return C;
    }
};
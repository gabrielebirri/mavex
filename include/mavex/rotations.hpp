#ifndef MAVEX_ROTATIONS
#define MAVEX_ROTATIONS

#include "mavex/core.hpp"
#include <cmath>

namespace mavex {
// rotation about the Z axis by angle (radians)
template <typename T>
Matrix<T, 3, 3> rotZ(T angle) {
    const T c = std::cos(angle);
    const T s = std::sin(angle);

    Matrix<T, 3, 3> R;   // starts as all zeros
    R(0, 0) = c;  R(0, 1) = -s;
    R(1, 0) = s;  R(1, 1) =  c;
                              R(2, 2) = 1;
    return R;
}

// rotation about the X axis
template <typename T>
Matrix<T, 3, 3> rotX(T angle) {
    const T c = std::cos(angle);
    const T s = std::sin(angle);

    Matrix<T, 3, 3> R;
    R(0, 0) = 1;
    R(1, 1) = c;  R(1, 2) = -s;
    R(2, 1) = s;  R(2, 2) =  c;
    return R;
}

// rotation about the Y axis
template <typename T>
Matrix<T, 3, 3> rotY(T angle) {
    const T c = std::cos(angle);
    const T s = std::sin(angle);

    Matrix<T, 3, 3> R;
    R(0, 0) =  c;  R(0, 2) = s;
    R(1, 1) =  1;
    R(2, 0) = -s;  R(2, 2) = c;
    return R;
}
}

#endif
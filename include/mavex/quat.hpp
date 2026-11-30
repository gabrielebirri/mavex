#ifndef MAVEX_QUAT
#define MAVEX_QUAT

/*
 * This header implements some usefun quaternions matematics
 * */

#include <cstddef>
#include <mavex/core.hpp>
namespace mavex::quat {
// Scalar-last JPL quaternion: [x, y, z, w]^T
template <typename T> using Quaternion = Matrix<T, 4, 1>;

// From DCM to the corresponding JPL quaternion [x, y, z, w]^T (avoids
// singularities)
template <typename T> Quaternion<T> DCM2quat(const Matrix<T, 3, 3> &R) {
  Quaternion<T> q;
  const T trace = tr(R);

  // Pick the largest of {trace, R00, R11, R22}: dividing by a large
  // number avoids the precision loss of a tiny square root.
  if (trace >= R(0, 0) && trace >= R(1, 1) && trace >= R(2, 2)) {
    const T s = T(2) * std::sqrt(T(1) + trace); // s = 4w
    q(0, 0) = (R(1, 2) - R(2, 1)) / s;          // x
    q(1, 0) = (R(2, 0) - R(0, 2)) / s;          // y
    q(2, 0) = (R(0, 1) - R(1, 0)) / s;          // z
    q(3, 0) = s / T(4);                         // w
  } else if (R(0, 0) >= R(1, 1) && R(0, 0) >= R(2, 2)) {
    const T s = T(2) * std::sqrt(T(1) + R(0, 0) - R(1, 1) - R(2, 2)); // 4x
    q(0, 0) = s / T(4);
    q(1, 0) = (R(0, 1) + R(1, 0)) / s;
    q(2, 0) = (R(0, 2) + R(2, 0)) / s;
    q(3, 0) = (R(1, 2) - R(2, 1)) / s;
  } else if (R(1, 1) >= R(2, 2)) {
    const T s = T(2) * std::sqrt(T(1) + R(1, 1) - R(0, 0) - R(2, 2)); // 4y
    q(0, 0) = (R(0, 1) + R(1, 0)) / s;
    q(1, 0) = s / T(4);
    q(2, 0) = (R(1, 2) + R(2, 1)) / s;
    q(3, 0) = (R(2, 0) - R(0, 2)) / s;
  } else {
    const T s = T(2) * std::sqrt(T(1) + R(2, 2) - R(0, 0) - R(1, 1)); // 4z
    q(0, 0) = (R(0, 2) + R(2, 0)) / s;
    q(1, 0) = (R(1, 2) + R(2, 1)) / s;
    q(2, 0) = s / T(4);
    q(3, 0) = (R(0, 1) - R(1, 0)) / s;
  }

  // q and -q are the same rotation; pick w >= 0 for a unique answer
  if (q(3, 0) < T(0)) {
    q(0, 0) = -q(0, 0);
    q(1, 0) = -q(1, 0);
    q(2, 0) = -q(2, 0);
    q(3, 0) = -q(3, 0);
  }
  return q;
}

// Quaternion to DCM routine
template <typename T>
constexpr Matrix<T, 3, 3> quat2DCM(const Quaternion<T> &q) {
  const T x = q(0, 0);
  const T y = q(1, 0);
  const T z = q(2, 0);
  const T w = q(3, 0);

  const T xx = x * x, yy = y * y, zz = z * z;
  const T xy = x * y, xz = x * z, yz = y * z;
  const T wx = w * x, wy = w * y, wz = w * z;

  Matrix<T, 3, 3> R;
  R(0, 0) = T(1) - T(2) * (yy + zz);
  R(0, 1) = T(2) * (xy + wz);
  R(0, 2) = T(2) * (xz - wy);

  R(1, 0) = T(2) * (xy - wz);
  R(1, 1) = T(1) - T(2) * (xx + zz);
  R(1, 2) = T(2) * (yz + wx);

  R(2, 0) = T(2) * (xz + wy);
  R(2, 1) = T(2) * (yz - wx);
  R(2, 2) = T(1) - T(2) * (xx + yy);

  return R;
}

// JPL / Shuster multiplication (ij = -k), scalar-last [x, y, z, w]^T:
// [w_q*v_p + w_p*v_q - v_q x v_p,  w_q*w_p - v_q·v_p]^T
// This will be taken as the standard quaternion multiplication
// For the Hamilton style moltiplication see quatMulHamilton
template <typename T>
constexpr Quaternion<T> quatMult(const Quaternion<T> &q,
                                 const Quaternion<T> &p) {
  Quaternion<T> r;
  r(0, 0) = q(3, 0) * p(0, 0) + q(0, 0) * p(3, 0) - q(1, 0) * p(2, 0) +
            q(2, 0) * p(1, 0);
  r(1, 0) = q(3, 0) * p(1, 0) + q(1, 0) * p(3, 0) + q(0, 0) * p(2, 0) -
            q(2, 0) * p(0, 0);
  r(2, 0) = q(3, 0) * p(2, 0) + q(2, 0) * p(3, 0) - q(0, 0) * p(1, 0) +
            q(1, 0) * p(0, 0);
  r(3, 0) = q(3, 0) * p(3, 0) - q(0, 0) * p(0, 0) - q(1, 0) * p(1, 0) -
            q(2, 0) * p(2, 0);
  return r;
}

// Hamilton multiplication (ij = k), scalar-last [x, y, z, w]^T:
// [w_q*v_p + w_p*v_q + v_q x v_p,  w_q*w_p - v_q·v_p]^T
template <typename T>
constexpr Quaternion<T> quatMulHamilton(const Quaternion<T> &q,
                                        const Quaternion<T> &p) {
  Quaternion<T> r;
  r(0, 0) = q(3, 0) * p(0, 0) + q(0, 0) * p(3, 0) + q(1, 0) * p(2, 0) -
            q(2, 0) * p(1, 0);
  r(1, 0) = q(3, 0) * p(1, 0) + q(1, 0) * p(3, 0) - q(0, 0) * p(2, 0) +
            q(2, 0) * p(0, 0);
  r(2, 0) = q(3, 0) * p(2, 0) + q(2, 0) * p(3, 0) + q(0, 0) * p(1, 0) -
            q(1, 0) * p(0, 0);
  r(3, 0) = q(3, 0) * p(3, 0) - q(0, 0) * p(0, 0) - q(1, 0) * p(1, 0) -
            q(2, 0) * p(2, 0);
  return r;
}

} // namespace mavex::quat
#endif

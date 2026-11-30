#include "mavex/rotations.hpp"
#include <iostream>
#include <mavex/const.hpp>
#include <mavex/core.hpp>
#include <mavex/quat.hpp>

int main() {
  constexpr std::size_t n = 3; // must be known at compile time now

  mavex::Matrix<float, n, n> I; // rotation matrix (zero-initialized)
  mavex::Vector<float, n> v;

  for (std::size_t i = 0; i < n; ++i) {
    v(i, 0) = 2.0f;
  }

  I(0, 0) = 2.0f;
  I(1, 1) = 10.0f;
  I(2, 2) = 5.0f;

  std::cout << "Result:\n";
  mavex::disp(I);

  std::cout << "velocity vector: \n";
  mavex::disp(v);

  mavex::Vector<float, n> result = mavex::matrixMult(I, v);

  std::cout << "rotated vector: \n";
  mavex::disp(result);
  std::cout << "rotation: \n";
  mavex::Matrix<float, 3, 3> rotationZ = mavex::rotZ<float>(PI / 4);
  mavex::disp(rotationZ);

  // rotate the v vector and display it
  mavex::Vector<float, 3> v_rotated = mavex::matrixMult(rotationZ, v);
  mavex::disp(v_rotated);

  std::cout << "norm of v" << std::endl;
  float norm = mavex::vecNorm(v);
  std::cout << norm << '\n';

  // normalized vector
  mavex::Vector<float, 3> vr = mavex::normalize(v);
  mavex::disp(vr);
  // verify if the norm is 1
  float vr_norm = mavex::vecNorm(vr);
  std::cout << "vr norm: \n";
  std::cout << vr_norm << std::endl;

  // dot product implementation
  float dotprod = mavex::dot(v, vr);
  std::cout << dotprod << std::endl;

  // vector sum
  mavex::Vector<float, 3> a;
  for (std::size_t i = 0; i < 3; i++) {
    a(i, 0) = 1;
  }
  mavex::Vector<float, 3> b = a + a;

  mavex::disp(b);

  // new populated matrix
  mavex::Matrix<float, 3, 3> C;
  float vals[9] = {1, 2, 3, 4, 5, 6, 7, 8, 9};
  mavex::pm(C, vals);
  mavex::disp(C);
  auto identity = mavex::eye<float, 3>();
  mavex::disp(identity);
  auto multiply = mavex::matrixMult(identity, C);
  mavex::disp(multiply);

  // matrix transpose test
  mavex::transpose(C);
  mavex::disp(C);

  // multi rotation
  float theta = PI / 3;
  auto R1 = mavex::rotZ(theta);
  auto R2 = mavex::rotX(theta);
  auto R3 = mavex::rotZ(theta);
  mavex::transpose(R2);
  auto R23 = mavex::matrixMult((R2), R3);
  auto R323 = mavex::matrixMult(R23, R3);
  std::cout << "Matrix R323 Rotation" << std::endl;
  mavex::disp(R323);

  // dcm to quaternion
  auto DCM = R323;
  mavex::quat::Quaternion<float> quaternion = mavex::quat::DCM2quat(DCM);
  mavex::disp(quaternion);
  auto quatprod = mavex::quat::quatMult(quaternion, quaternion);
  std::cout << "Quaternion multiply" << std::endl;
  mavex::disp(quatprod);
  float quatnorm = mavex::vecNorm(quatprod);
  std::cout << quatnorm << std::endl;

  // quaternion identity matrix check
  std::cout << "Quaternion identity test" << std::endl;
  auto quatidentity = mavex::quat::DCM2quat(identity);
  mavex::disp(quatidentity);

  // cross product implementation
  auto vec1 = mavex::Vector<float, 3>();
  float vals1[3] = {1, 2, 3};
  mavex::pm(vec1, vals1);
  auto vec2 = mavex::Vector<float, 3>();
  float vals2[3] = {4, 5, 6};
  mavex::pm(vec2, vals2);
  // cross
  auto crossprod = mavex::cross(vec1, vec2);
  mavex::disp(crossprod);
}

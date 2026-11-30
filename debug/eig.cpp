#include <mavex/core.hpp>
#include <mavex/eig.hpp>

int main(void) {
  constexpr std::size_t n = 3;
  mavex::Matrix<float, n, n> M;
  float vals[9] = {1, 2, 3, 4, 5, 6, 7, 8, 9};
  mavex::pm(M, vals);
  // the following vector will be changed
  mavex::Vector<float, n> v0;
  float val2[3] = {1, 1.1, 1.2};
  mavex::pm(v0, val2);
  float lambda = mavex::powerMethod(M, v0, 1e-9f);
  std::cout << lambda << std::endl;
  mavex::disp(v0);
  // second eigenvalue
  auto M2 = M - lambda * mavex::eye<float, n>();
  float lambda2 = mavex::powerMethod(M2, v0, 1e-9f);

  std::cout << lambda2 + lambda << std::endl;
  auto M3 = M - lambda2 * mavex::eye<float, n>();

  float lambda3 = mavex::powerMethod(M3, v0, 1e-9f);
  std::cout << lambda3 + lambda2 << std::endl;
}

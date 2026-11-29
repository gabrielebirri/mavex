#ifndef MAVEX_EIG
#define MAVEX_EIG
/*
 * This header implements some useful eigenvectors and eigenvalues
 * calculation methods
 * */

#include <mavex/core.hpp>

namespace mavex {

// Dominant eigenpair via the power method.
// v: starting guess on input, eigenvector on output.
// Returns the eigenvalue.
// NOTE: In this implementation the passed first guess v will be edited to
// converge to the desired dominant eigenvector
template <typename T, std::size_t N>
T powerMethod(const Matrix<T, N, N> &A, Vector<T, N> &v, T tol,
              std::size_t maxIter = 1000) {
  v = normalize(v); // the start vector must have length 1
  T lambda = T(0);

  for (std::size_t iter = 0; iter < maxIter; ++iter) {
    Vector<T, N> w = matrixMult(A, v); // 1. multiply
    lambda = dot(v, w);                // 2. eigenvalue estimate

    T r2 = T(0); // 3. residual ||w - lambda*v||
    for (std::size_t i = 0; i < N; ++i) {
      const T diff = w(i, 0) - lambda * v(i, 0);
      r2 += diff * diff;
    }

    v = normalize(w); // 4. next vector

    if (std::sqrt(r2) < tol)
      break; // converged
  }
  return lambda;
}
} // namespace mavex

#endif // !MAVEX_EIG

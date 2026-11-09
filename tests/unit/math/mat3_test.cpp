// mat3_test.cpp — acceptance tests for T-004: the 3x3 matrix in cad/math/mat3.hpp.
//
// Checks layout, constructors, the fixed formulas for products, transpose, determinant and inverse
// (D-004), and the documented failure cases of inverse().
#include "cad/math/mat3.hpp"
#include "cad/math/vec3.hpp"
#include "cad_test.hpp"

#include <cmath>
#include <cstddef>
#include <limits>
#include <optional>
#include <type_traits>

using cad::math::Mat3;
using cad::math::Vec3;
namespace m = cad::math;

namespace {

static_assert(std::is_trivially_copyable_v<Mat3>);
static_assert(std::is_standard_layout_v<Mat3>);
static_assert(sizeof(Mat3) == 9 * sizeof(double));

constexpr Mat3 kA = Mat3::from_rows(Vec3{2.0, 1.0, 0.0}, Vec3{1.0, 1.0, 0.0}, Vec3{0.0, 0.0, 1.0});
static_assert(m::determinant(kA) == 1.0);
static_assert(Mat3::identity().m[1][1] == 1.0);
static_assert(Mat3::identity().m[0][1] == 0.0);
static_assert(Mat3{}.m[0][0] == 0.0);
static_assert((kA * Vec3{1.0, 0.0, 0.0}).y == 1.0);
static_assert(m::transpose(kA).m[0][1] == 1.0);

Mat3 random_mat(cad_test::Rng& rng) {
  Mat3 r;
  for (std::size_t i = 0; i < 3; ++i)
    for (std::size_t j = 0; j < 3; ++j) r.m[i][j] = rng.uniform(-10.0, 10.0);
  return r;
}

Vec3 row_of(const Mat3& a, std::size_t i) { return Vec3{a.m[i][0], a.m[i][1], a.m[i][2]}; }

}  // namespace

CAD_TEST(default_is_zero_and_identity_is_identity) {
  const Mat3 z{};
  const Mat3 id = Mat3::identity();
  for (std::size_t i = 0; i < 3; ++i) {
    for (std::size_t j = 0; j < 3; ++j) {
      CAD_CHECK_EXACT(z.m[i][j], 0.0);
      CAD_CHECK_EXACT(id.m[i][j], i == j ? 1.0 : 0.0);
    }
  }
}

CAD_TEST(from_rows_and_from_columns_place_entries) {
  const Mat3 r = Mat3::from_rows(Vec3{1.0, 2.0, 3.0}, Vec3{4.0, 5.0, 6.0}, Vec3{7.0, 8.0, 9.0});
  const Mat3 c = Mat3::from_columns(Vec3{1.0, 2.0, 3.0}, Vec3{4.0, 5.0, 6.0}, Vec3{7.0, 8.0, 9.0});
  CAD_CHECK_EXACT(r.m[0][2], 3.0);
  CAD_CHECK_EXACT(r.m[2][0], 7.0);
  CAD_CHECK_EXACT(c.m[0][2], 7.0);
  CAD_CHECK_EXACT(c.m[2][0], 3.0);
  const Vec3 r1 = m::row(r, 1);
  const Vec3 c1 = m::column(r, 1);
  CAD_CHECK_EXACT(r1.x, 4.0);
  CAD_CHECK_EXACT(r1.z, 6.0);
  CAD_CHECK_EXACT(c1.x, 2.0);
  CAD_CHECK_EXACT(c1.z, 8.0);
}

CAD_TEST(matrix_vector_product_is_row_dot_products) {
  cad_test::Rng rng(40);
  for (int n = 0; n < 1000; ++n) {
    const Mat3 a = random_mat(rng);
    const Vec3 v{rng.uniform(-10.0, 10.0), rng.uniform(-10.0, 10.0), rng.uniform(-10.0, 10.0)};
    const Vec3 p = a * v;
    CAD_CHECK_EXACT(p.x, m::dot(row_of(a, 0), v));
    CAD_CHECK_EXACT(p.y, m::dot(row_of(a, 1), v));
    CAD_CHECK_EXACT(p.z, m::dot(row_of(a, 2), v));
  }
}

CAD_TEST(matrix_product_uses_fixed_summation_order) {
  cad_test::Rng rng(41);
  for (int n = 0; n < 1000; ++n) {
    const Mat3 a = random_mat(rng);
    const Mat3 b = random_mat(rng);
    const Mat3 c = a * b;
    for (std::size_t i = 0; i < 3; ++i) {
      for (std::size_t j = 0; j < 3; ++j) {
        const double expected = (a.m[i][0] * b.m[0][j] + a.m[i][1] * b.m[1][j]) + a.m[i][2] * b.m[2][j];
        CAD_CHECK_EXACT(c.m[i][j], expected);
      }
    }
  }
  const Mat3 id = Mat3::identity();
  const Mat3 a = random_mat(rng);
  const Mat3 left = id * a;
  const Mat3 right = a * id;
  for (std::size_t i = 0; i < 3; ++i) {
    for (std::size_t j = 0; j < 3; ++j) {
      CAD_CHECK_EXACT(left.m[i][j], a.m[i][j]);
      CAD_CHECK_EXACT(right.m[i][j], a.m[i][j]);
    }
  }
}

CAD_TEST(transpose_swaps_indices) {
  cad_test::Rng rng(42);
  const Mat3 a = random_mat(rng);
  const Mat3 t = m::transpose(a);
  for (std::size_t i = 0; i < 3; ++i)
    for (std::size_t j = 0; j < 3; ++j) CAD_CHECK_EXACT(t.m[i][j], a.m[j][i]);
}

CAD_TEST(determinant_is_triple_product_of_rows) {
  CAD_CHECK_EXACT(m::determinant(Mat3::identity()), 1.0);
  CAD_CHECK_EXACT(m::determinant(kA), 1.0);
  cad_test::Rng rng(43);
  for (int n = 0; n < 1000; ++n) {
    const Mat3 a = random_mat(rng);
    const double expected = m::dot(row_of(a, 0), m::cross(row_of(a, 1), row_of(a, 2)));
    CAD_CHECK_EXACT(m::determinant(a), expected);
  }
}

CAD_TEST(inverse_uses_cross_products_over_determinant) {
  cad_test::Rng rng(44);
  for (int n = 0; n < 1000; ++n) {
    const Mat3 a = random_mat(rng);
    const double det = m::determinant(a);
    if (std::fabs(det) < 1.0) continue;  // keep the residual check well conditioned
    const std::optional<Mat3> inv = m::inverse(a, 1e-12);
    CAD_REQUIRE(inv.has_value());
    const Vec3 r0 = row_of(a, 0);
    const Vec3 r1 = row_of(a, 1);
    const Vec3 r2 = row_of(a, 2);
    const Mat3 expected = Mat3::from_columns(m::cross(r1, r2) / det, m::cross(r2, r0) / det,
                                             m::cross(r0, r1) / det);
    for (std::size_t i = 0; i < 3; ++i)
      for (std::size_t j = 0; j < 3; ++j) CAD_CHECK_EXACT(inv->m[i][j], expected.m[i][j]);
    // a * inverse(a) is the identity up to rounding; entries of a are <= 10 and |det| >= 1.
    const Mat3 prod = a * *inv;
    CAD_CHECK(m::approx_equal(prod, Mat3::identity(), 1e-10));
  }
}

CAD_TEST(inverse_rejects_singular_and_non_finite) {
  const Mat3 singular = Mat3::from_rows(Vec3{1.0, 2.0, 3.0}, Vec3{2.0, 4.0, 6.0}, Vec3{0.0, 1.0, 0.0});
  CAD_CHECK(!m::inverse(singular, 1e-12).has_value());
  // Powers of two keep the determinant exact: det = 2^-30.
  const Mat3 small =
      Mat3::from_rows(Vec3{0x1.0p-10, 0.0, 0.0}, Vec3{0.0, 0x1.0p-10, 0.0}, Vec3{0.0, 0.0, 0x1.0p-10});
  CAD_CHECK(!m::inverse(small, 0x1.0p-30).has_value());  // |det| <= threshold is rejected
  CAD_CHECK(m::inverse(small, 0x1.0p-31).has_value());
  Mat3 bad = Mat3::identity();
  bad.m[1][2] = std::numeric_limits<double>::quiet_NaN();
  CAD_CHECK(!m::inverse(bad, 1e-12).has_value());
  bad.m[1][2] = std::numeric_limits<double>::infinity();
  CAD_CHECK(!m::inverse(bad, 1e-12).has_value());
}

CAD_TEST(approx_equal_is_max_entry_difference) {
  Mat3 a = Mat3::identity();
  Mat3 b = a;
  b.m[2][1] = 0.25;
  CAD_CHECK(m::approx_equal(a, b, 0.25));
  CAD_CHECK(!m::approx_equal(a, b, 0.24));
  b.m[2][1] = std::numeric_limits<double>::quiet_NaN();
  CAD_CHECK(!m::approx_equal(a, b, 1.0));
}

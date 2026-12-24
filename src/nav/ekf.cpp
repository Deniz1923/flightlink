#include "flightlink/nav/ekf.hpp"

#include <array>
#include <cmath>
#include <utility>

namespace flightlink::nav {

namespace {

using Matrix = std::array<std::array<double, 9>, 9>;

double wrap_angle(double angle) noexcept {
    return std::atan2(std::sin(angle), std::cos(angle));
}

// Gauss-Jordan inversion for matrices up to 3x3.
bool invert_small(const double s[3][3], std::size_t dim, double inv[3][3]) {
    double aug[3][6] = {};
    for (std::size_t r = 0; r < dim; ++r) {
        for (std::size_t c = 0; c < dim; ++c) {
            aug[r][c] = s[r][c];
            aug[r][c + dim] = (r == c) ? 1.0 : 0.0;
        }
    }

    for (std::size_t col = 0; col < dim; ++col) {
        std::size_t pivot = col;
        double best = std::fabs(aug[col][col]);
        for (std::size_t row = col + 1; row < dim; ++row) {
            const double candidate = std::fabs(aug[row][col]);
            if (candidate > best) {
                best = candidate;
                pivot = row;
            }
        }
        if (best < 1e-12) {
            return false;
        }
        if (pivot != col) {
            for (std::size_t c = 0; c < 2 * dim; ++c) {
                std::swap(aug[pivot][c], aug[col][c]);
            }
        }
        const double diag = aug[col][col];
        for (std::size_t c = 0; c < 2 * dim; ++c) {
            aug[col][c] /= diag;
        }
        for (std::size_t row = 0; row < dim; ++row) {
            if (row == col) {
                continue;
            }
            const double factor = aug[row][col];
            if (factor == 0.0) {
                continue;
            }
            for (std::size_t c = 0; c < 2 * dim; ++c) {
                aug[row][c] -= factor * aug[col][c];
            }
        }
    }

    for (std::size_t r = 0; r < dim; ++r) {
        for (std::size_t c = 0; c < dim; ++c) {
            inv[r][c] = aug[r][c + dim];
        }
    }
    return true;
}

// Linear measurement update where H selects `indices` states directly.
void apply_update(
    std::array<double, 9>& x,
    Matrix& p,
    const std::array<std::size_t, 3>& indices,
    const std::array<double, 3>& z,
    const std::array<double, 3>& r_diag,
    std::size_t dim) {
    std::array<double, 3> innovation{};
    double s[3][3] = {};
    for (std::size_t a = 0; a < dim; ++a) {
        innovation[a] = z[a] - x[indices[a]];
        for (std::size_t b = 0; b < dim; ++b) {
            s[a][b] = p[indices[a]][indices[b]] + ((a == b) ? r_diag[a] : 0.0);
        }
    }

    double s_inv[3][3] = {};
    if (!invert_small(s, dim, s_inv)) {
        return;
    }

    // K = P * H^T * S^-1  (9 x dim)
    double k_gain[9][3] = {};
    for (std::size_t i = 0; i < 9; ++i) {
        for (std::size_t a = 0; a < dim; ++a) {
            double sum = 0.0;
            for (std::size_t b = 0; b < dim; ++b) {
                sum += p[i][indices[b]] * s_inv[b][a];
            }
            k_gain[i][a] = sum;
        }
    }

    for (std::size_t i = 0; i < 9; ++i) {
        for (std::size_t a = 0; a < dim; ++a) {
            x[i] += k_gain[i][a] * innovation[a];
        }
    }

    // Joseph update: P = (I - K H) P (I - K H)^T + K R K^T
    Matrix a_mat{};
    for (std::size_t i = 0; i < 9; ++i) {
        for (std::size_t j = 0; j < 9; ++j) {
            double value = (i == j) ? 1.0 : 0.0;
            for (std::size_t c = 0; c < dim; ++c) {
                if (j == indices[c]) {
                    value -= k_gain[i][c];
                }
            }
            a_mat[i][j] = value;
        }
    }

    Matrix ap{};
    for (std::size_t i = 0; i < 9; ++i) {
        for (std::size_t j = 0; j < 9; ++j) {
            double sum = 0.0;
            for (std::size_t c = 0; c < 9; ++c) {
                sum += a_mat[i][c] * p[c][j];
            }
            ap[i][j] = sum;
        }
    }

    Matrix new_p{};
    for (std::size_t i = 0; i < 9; ++i) {
        for (std::size_t j = 0; j < 9; ++j) {
            double sum = 0.0;
            for (std::size_t c = 0; c < 9; ++c) {
                sum += ap[i][c] * a_mat[j][c];
            }
            for (std::size_t c = 0; c < dim; ++c) {
                sum += k_gain[i][c] * r_diag[c] * k_gain[j][c];
            }
            new_p[i][j] = sum;
        }
    }

    for (std::size_t i = 0; i < 9; ++i) {
        for (std::size_t j = i; j < 9; ++j) {
            const double sym = 0.5 * (new_p[i][j] + new_p[j][i]);
            p[i][j] = sym;
            p[j][i] = sym;
        }
        if (p[i][i] < 1e-12) {
            p[i][i] = 1e-12;
        }
    }
}

}  // namespace

ExtendedKalmanFilter::ExtendedKalmanFilter(EkfConfig config) : config_(config) {
    reset();
}

void ExtendedKalmanFilter::reset(const Vec3& initial_pos, const Vec3& initial_vel, double initial_yaw) {
    x_.fill(0.0);
    x_[0] = initial_pos.x;
    x_[1] = initial_pos.y;
    x_[2] = initial_pos.z;
    x_[3] = initial_vel.x;
    x_[4] = initial_vel.y;
    x_[5] = initial_vel.z;
    x_[6] = wrap_angle(initial_yaw);

    for (auto& row : p_) {
        row.fill(0.0);
    }
    p_[0][0] = config_.initial_pos_stddev_m * config_.initial_pos_stddev_m;
    p_[1][1] = p_[0][0];
    p_[2][2] = p_[0][0];
    const double vel_var = config_.initial_vel_stddev_mps * config_.initial_vel_stddev_mps;
    p_[3][3] = vel_var;
    p_[4][4] = vel_var;
    p_[5][5] = vel_var;
    p_[6][6] = config_.initial_yaw_stddev_rad * config_.initial_yaw_stddev_rad;
    const double bias_var =
        config_.initial_accel_bias_stddev_mps2 * config_.initial_accel_bias_stddev_mps2;
    p_[7][7] = bias_var;
    p_[8][8] = bias_var;
}

void ExtendedKalmanFilter::predict(const SensorSample& imu, double dt_s) {
    if (dt_s <= 0.0) {
        return;
    }
    const double dt = dt_s;
    const double ax = imu.accel_mps2.x - x_[7];
    const double ay = imu.accel_mps2.y - x_[8];
    const double az = imu.accel_mps2.z;

    // State propagation (constant acceleration over the step).
    x_[0] += x_[3] * dt + 0.5 * ax * dt * dt;
    x_[1] += x_[4] * dt + 0.5 * ay * dt * dt;
    x_[2] += x_[5] * dt + 0.5 * az * dt * dt;
    x_[3] += ax * dt;
    x_[4] += ay * dt;
    x_[5] += az * dt;
    x_[6] = wrap_angle(x_[6] + imu.gyro_rps.z * dt);

    // Linearized state transition Jacobian F.
    Matrix f{};
    for (std::size_t i = 0; i < 9; ++i) {
        f[i][i] = 1.0;
    }
    f[0][3] = dt;
    f[1][4] = dt;
    f[2][5] = dt;
    f[0][7] = -0.5 * dt * dt;
    f[1][8] = -0.5 * dt * dt;
    f[3][7] = -dt;
    f[4][8] = -dt;

    // P = F P F^T
    Matrix fp{};
    for (std::size_t i = 0; i < 9; ++i) {
        for (std::size_t j = 0; j < 9; ++j) {
            double sum = 0.0;
            for (std::size_t k = 0; k < 9; ++k) {
                sum += f[i][k] * p_[k][j];
            }
            fp[i][j] = sum;
        }
    }
    Matrix next_p{};
    for (std::size_t i = 0; i < 9; ++i) {
        for (std::size_t j = 0; j < 9; ++j) {
            double sum = 0.0;
            for (std::size_t k = 0; k < 9; ++k) {
                sum += fp[i][k] * f[j][k];
            }
            next_p[i][j] = sum;
        }
    }

    // Process noise Q: white acceleration, gyro noise and bias random walk.
    const double sigma_a = config_.accel_noise_stddev_mps2;
    const double qa = sigma_a * sigma_a;
    const double dt2 = dt * dt;
    const double dt3 = dt2 * dt;
    const double dt4 = dt2 * dt2;
    for (std::size_t axis = 0; axis < 3; ++axis) {
        const std::size_t v_idx = axis + 3;
        next_p[axis][axis] += qa * dt4 * 0.25;
        next_p[axis][v_idx] += qa * dt3 * 0.5;
        next_p[v_idx][axis] += qa * dt3 * 0.5;
        next_p[v_idx][v_idx] += qa * dt2;
    }
    const double sigma_g = config_.gyro_noise_stddev_rps;
    next_p[6][6] += sigma_g * sigma_g * dt2;
    const double sigma_b = config_.accel_bias_random_walk;
    next_p[7][7] += sigma_b * sigma_b * dt;
    next_p[8][8] += sigma_b * sigma_b * dt;

    for (std::size_t i = 0; i < 9; ++i) {
        for (std::size_t j = 0; j < 9; ++j) {
            p_[i][j] = next_p[i][j];
        }
    }
}

void ExtendedKalmanFilter::update_gps(const Vec3& gps_pos_m) {
    const double sigma = config_.gps_pos_stddev_m;
    const double variance = sigma * sigma;
    const std::array<std::size_t, 3> indices{0, 1, 2};
    const std::array<double, 3> z{gps_pos_m.x, gps_pos_m.y, gps_pos_m.z};
    const std::array<double, 3> r{variance, variance, variance};
    apply_update(x_, p_, indices, z, r, 3);
}

void ExtendedKalmanFilter::update_baro(double baro_alt_m) {
    const double sigma = config_.baro_alt_stddev_m;
    const double variance = sigma * sigma;
    const std::array<std::size_t, 3> indices{2, 0, 0};
    const std::array<double, 3> z{baro_alt_m, 0.0, 0.0};
    const std::array<double, 3> r{variance, 0.0, 0.0};
    apply_update(x_, p_, indices, z, r, 1);
}

std::array<double, ExtendedKalmanFilter::kStateDim>
ExtendedKalmanFilter::covariance_diagonal() const noexcept {
    std::array<double, kStateDim> diag{};
    for (std::size_t i = 0; i < kStateDim; ++i) {
        diag[i] = p_[i][i];
    }
    return diag;
}

}  // namespace flightlink::nav

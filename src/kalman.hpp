#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <functional>
#include <utility>
#include "geometry.hpp"

template <typename T, std::size_t N>
struct Vec {
    T data[N]{};

    T& operator[](std::size_t i) { return data[i]; }
    const T& operator[](std::size_t i) const { return data[i]; }

    Vec operator+(const Vec& rhs) const {
        Vec out{};
        for (std::size_t i = 0; i < N; ++i) out.data[i] = data[i] + rhs.data[i];
        return out;
    }

    Vec operator-(const Vec& rhs) const {
        Vec out{};
        for (std::size_t i = 0; i < N; ++i) out.data[i] = data[i] - rhs.data[i];
        return out;
    }
};

// Row-major matrix: Mat<T, R, C> has R rows and C columns, indexed as m(r, c)
template <typename T, std::size_t R, std::size_t C>
struct Mat {
    T data[R][C]{};

    T& operator()(std::size_t r, std::size_t c) { return data[r][c]; }
    const T& operator()(std::size_t r, std::size_t c) const { return data[r][c]; }

    Mat operator+(const Mat& rhs) const {
        Mat out{};
        for (std::size_t r = 0; r < R; ++r)
            for (std::size_t c = 0; c < C; ++c)
                out.data[r][c] = data[r][c] + rhs.data[r][c];
        return out;
    }

    Mat operator-(const Mat& rhs) const {
        Mat out{};
        for (std::size_t r = 0; r < R; ++r)
            for (std::size_t c = 0; c < C; ++c)
                out.data[r][c] = data[r][c] - rhs.data[r][c];
        return out;
    }

    template <std::size_t K>
    Mat<T, R, K> operator*(const Mat<T, C, K>& rhs) const {
        Mat<T, R, K> out{};
        for (std::size_t r = 0; r < R; ++r) {
            for (std::size_t c = 0; c < K; ++c) {
                T sum{};
                for (std::size_t k = 0; k < C; ++k) {
                    sum += data[r][k] * rhs.data[k][c];
                }
                out.data[r][c] = sum;
            }
        }
        return out;
    }

    Vec<T, R> operator*(const Vec<T, C>& rhs) const {
        Vec<T, R> out{};
        for (std::size_t r = 0; r < R; ++r) {
            T sum{};
            for (std::size_t c = 0; c < C; ++c) {
                sum += data[r][c] * rhs.data[c];
            }
            out.data[r] = sum;
        }
        return out;
    }
};

template <typename T, std::size_t R, std::size_t C>
Mat<T, C, R> transpose(const Mat<T, R, C>& m) {
    Mat<T, C, R> out{};
    for (std::size_t r = 0; r < R; ++r)
        for (std::size_t c = 0; c < C; ++c)
            out.data[c][r] = m.data[r][c];
    return out;
}

template <std::size_t N, std::size_t ObsN, std::size_t controlN>
class ExtendedKalmanFilter {
public:
    using ControlVec = Vec<double, controlN>;
    using StateVec   = Vec<double, N>;
    using ObsVec     = Vec<double, ObsN>;
    using StateMat   = Mat<double, N, N>;
    using ObsCovMat  = Mat<double, ObsN, ObsN>;
    using ObsJacMat  = Mat<double, ObsN, N>;
    using GainMat    = Mat<double, N, ObsN>;

    using TransFn    = std::function<StateVec(double, const StateVec&, const ControlVec&)>;
    using TransJacFn = std::function<StateMat(double, const StateVec&, const ControlVec&)>;
    using ObsFn      = std::function<ObsVec(const StateVec&)>;
    using ObsJacFn   = std::function<ObsJacMat(const StateVec&)>;

    StateVec state{};
    StateMat stateCov{};      // P
    StateMat predictCov{};    // Q
    ObsCovMat obsCov{};       // R

    ExtendedKalmanFilter(TransFn transFn,
                         TransJacFn transJacFn,
                         ObsFn obsFn,
                         ObsJacFn obsJacFn,
                         const StateVec& initialState = StateVec{},
                         const StateMat& initialCov = identityStateMat(),
                         const StateMat& processNoise = StateMat{},
                         const ObsCovMat& measNoise = ObsCovMat{})
        : state(initialState),
          stateCov(initialCov),
          predictCov(processNoise),
          obsCov(measNoise),
          transFn_(std::move(transFn)),
          transJacFn_(std::move(transJacFn)),
          obsFn_(std::move(obsFn)),
          obsJacFn_(std::move(obsJacFn)) {}

    void predict(double dt, const ControlVec& control) {
        StateMat F = transJacFn_(dt, state, control);
        state = transFn_(dt, state, control);
        stateCov = F * stateCov * transpose(F) + predictCov;
    }

    void correct(const ObsVec& observation) {
        ObsVec predictedObs = obsFn_(state);
        ObsVec innovation = observation - predictedObs;

        ObsJacMat H = obsJacFn_(state);
        Mat<double, N, ObsN> PHT = stateCov * transpose(H);
        ObsCovMat S = H * PHT + obsCov;

        ObsCovMat SInv = invertSmallMat<ObsN>(S);
        GainMat K = PHT * SInv;

        state = state + (K * innovation);

        // Joseph-form covariance update preserves symmetry and positive semi-definiteness:
        // P = (I - K * H) * P * (I - K * H)^T + K * R * K^T
        StateMat I = identityStateMat();
        StateMat I_KH = I - (K * H);
        stateCov = I_KH * stateCov * transpose(I_KH) +
                   (K * obsCov) * transpose(K);
    }

    void update(double dt, const ObsVec& observation, const ControlVec& control = ControlVec{}) {
        predict(dt, control);
        correct(observation);
    }

    static StateMat identityStateMat() {
        StateMat I{};
        for (std::size_t i = 0; i < N; ++i) {
            I(i, i) = 1.0;
        }
        return I;
    }

private:
    TransFn transFn_;
    TransJacFn transJacFn_;
    ObsFn obsFn_;
    ObsJacFn obsJacFn_;

    // Gauss-Jordan inversion with partial pivoting for small ObsN x ObsN matrix
    template <std::size_t M>
    static Mat<double, M, M> invertSmallMat(const Mat<double, M, M>& A) {
        double augA[M][M]{};
        double augI[M][M]{};

        for (std::size_t r = 0; r < M; ++r) {
            for (std::size_t c = 0; c < M; ++c) {
                augA[r][c] = A(r, c);
                augI[r][c] = (r == c) ? 1.0 : 0.0;
            }
        }

        for (std::size_t col = 0; col < M; ++col) {
            std::size_t pivot = col;
            double maxVal = std::fabs(augA[col][col]);
            for (std::size_t r = col + 1; r < M; ++r) {
                double v = std::fabs(augA[r][col]);
                if (v > maxVal) {
                    maxVal = v;
                    pivot = r;
                }
            }

            if (pivot != col) {
                for (std::size_t c = 0; c < M; ++c) {
                    double tmpA = augA[col][c];
                    augA[col][c] = augA[pivot][c];
                    augA[pivot][c] = tmpA;

                    double tmpI = augI[col][c];
                    augI[col][c] = augI[pivot][c];
                    augI[pivot][c] = tmpI;
                }
            }

            double diag = augA[col][col];
            double invDiag = (std::fabs(diag) > 1e-15) ? (1.0 / diag) : 0.0;
            for (std::size_t c = 0; c < M; ++c) {
                augA[col][c] *= invDiag;
                augI[col][c] *= invDiag;
            }

            for (std::size_t r = 0; r < M; ++r) {
                if (r == col) continue;
                double factor = augA[r][col];
                for (std::size_t c = 0; c < M; ++c) {
                    augA[r][c] -= factor * augA[col][c];
                    augI[r][c] -= factor * augI[col][c];
                }
            }
        }

        Mat<double, M, M> inv{};
        for (std::size_t r = 0; r < M; ++r) {
            for (std::size_t c = 0; c < M; ++c) {
                inv(r, c) = augI[r][c];
            }
        }
        return inv;
    }
};

using EKF6x7 = ExtendedKalmanFilter<6, 7, 2>;

inline EKF6x7::StateVec stateTransitionFn(double dt,
                                          const EKF6x7::StateVec& x,
                                          const EKF6x7::ControlVec& u) {
    double rad = toRadian(x[2]);
    double c = std::cos(rad);
    double s = std::sin(rad);

    // Local acceleration rotated to global frame
    double ax =  u[0] * c + u[1] * s;
    double ay = -u[0] * s + u[1] * c;

    double halfDt2 = 0.5 * dt * dt;

    EKF6x7::StateVec next = x;
    next[0] = x[0] + x[3] * dt + ax * halfDt2;
    next[1] = x[1] + x[4] * dt + ay * halfDt2;
    next[2] = x[2] + x[5] * dt;
    next[3] = x[3] + ax * dt;
    next[4] = x[4] + ay * dt;
    next[5] = x[5];
    return next;
}

inline EKF6x7::StateMat stateTransitionJacobianFn(double dt,
                                                  const EKF6x7::StateVec& x,
                                                  const EKF6x7::ControlVec& u) {
    constexpr double DEG2RAD = PI / 180.0;
    double rad = toRadian(x[2]);
    double c = std::cos(rad);
    double s = std::sin(rad);

    double dax_dtheta = (-u[0] * s + u[1] * c) * DEG2RAD;
    double day_dtheta = (-u[0] * c - u[1] * s) * DEG2RAD;

    double halfDt2 = 0.5 * dt * dt;

    EKF6x7::StateMat F = EKF6x7::identityStateMat();

    // Column 2: partials wrt theta (deg), row-major F(row, col)
    F(0, 2) = dax_dtheta * halfDt2; // dx / dtheta
    F(1, 2) = day_dtheta * halfDt2; // dy / dtheta
    F(3, 2) = dax_dtheta * dt;      // dvx / dtheta
    F(4, 2) = day_dtheta * dt;      // dvy / dtheta

    // Columns 3, 4, 5: partials wrt vx, vy, omega
    F(0, 3) = dt;
    F(1, 4) = dt;
    F(2, 5) = dt;

    return F;
}

// 3. Observation function h(x) -> predicted sensor vector (length 7)
inline EKF6x7::ObsVec observationFn(const EKF6x7::StateVec& x) {
    double rad = toRadian(x[2]);
    double c = std::cos(rad);
    double s = std::sin(rad);

    // Global velocity (vx, vy) rotated into robot local frame (+y forward, +x right, CW+)
    double vxLocal =  x[3] * c - x[4] * s;
    double vyLocal =  x[3] * s + x[4] * c;

    EKF6x7::ObsVec z{};
    z[0] = x[0];     // GPS x
    z[1] = x[1];     // GPS y
    z[2] = x[2];     // GPS continuous heading
    z[3] = vxLocal;  // Odometer local x velocity (mm/ms)
    z[4] = vyLocal;  // Odometer local y velocity (mm/ms)
    z[5] = x[5];     // Odometer angular velocity (deg/ms)
    z[6] = x[2];     // IMU continuous heading (deg)
    return z;
}

// 4. Observation Jacobian H = dh/dx (7 x 6, row-major H(row, col))
inline EKF6x7::ObsJacMat observationJacobianFn(const EKF6x7::StateVec& x) {
    constexpr double DEG2RAD = PI / 180.0;
    double rad = toRadian(x[2]);
    double c = std::cos(rad);
    double s = std::sin(rad);

    double vx = x[3];
    double vy = x[4];

    EKF6x7::ObsJacMat H{};

    // Row 0: z[0] = x
    H(0, 0) = 1.0;

    // Row 1: z[1] = y
    H(1, 1) = 1.0;

    // Row 2: z[2] = theta
    H(2, 2) = 1.0;

    // Row 3: z[3] = vx * cos(theta) - vy * sin(theta)
    H(3, 2) = (-vx * s - vy * c) * DEG2RAD; // d(vx_local)/d(theta_deg)
    H(3, 3) = c;                            // d(vx_local)/d(vx)
    H(3, 4) = -s;                           // d(vx_local)/d(vy)

    // Row 4: z[4] = vx * sin(theta) + vy * cos(theta)
    H(4, 2) = (vx * c - vy * s) * DEG2RAD;  // d(vy_local)/d(theta_deg)
    H(4, 3) = s;                            // d(vy_local)/d(vx)
    H(4, 4) = c;                            // d(vy_local)/d(vy)

    // Row 5: z[5] = omega
    H(5, 5) = 1.0;

    // Row 6: z[6] = theta (IMU)
    H(6, 2) = 1.0;

    return H;
}

inline EKF6x7::ObsCovMat buildDiagonalObsCov(const std::array<double, 7>& sigma2) {
    EKF6x7::ObsCovMat R{}; // zero-initialized
    for (std::size_t i = 0; i < 7; ++i) {
        R(i, i) = sigma2[i];
    }
    return R;
}
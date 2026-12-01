#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <functional>
#include "linalg.h"

template <std::size_t N, std::size_t ObsN>
class ExtendedKalmanFilter {
public:
    using StateVec   = linalg::vec<double, N>;
    using ObsVec     = linalg::vec<double, ObsN>;
    using StateMat   = linalg::mat<double, N, N>;
    using ObsCovMat  = linalg::mat<double, ObsN, ObsN>;
    using ObsJacMat  = linalg::mat<double, ObsN, N>;
    using GainMat    = linalg::mat<double, N, ObsN>;

    // f(dt, x) -> x_next (R^N -> R^N)
    using TransFn     = std::function<StateVec(double, const StateVec&)>;
    // df/dx(dt, x_prev) -> F (N x N)
    using TransJacFn  = std::function<StateMat(double, const StateVec&)>;
    // h(x_pred) -> z_hat (R^N -> R^ObsN)
    using ObsFn       = std::function<ObsVec(const StateVec&)>;
    // dh/dx(x_pred) -> H (ObsN x N)
    using ObsJacFn    = std::function<ObsJacMat(const StateVec&)>;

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

    // 1. Time update (prediction): x_{k|k-1}, P_{k|k-1}
    void predict(double dt) {
        StateMat F = transJacFn_(dt, state);
        state = transFn_(dt, state);
        stateCov = F * stateCov * linalg::transpose(F) + predictCov;
    }

    // 2. Measurement update (correction): incorporates observation z_k
    void correct(const ObsVec& observation) {
        ObsVec predictedObs = obsFn_(state);
        ObsVec innovation = observation - predictedObs;

        ObsJacMat H = obsJacFn_(state);
        StateMat PHT = stateCov * linalg::transpose(H);
        ObsCovMat S = H * PHT + obsCov;

        ObsCovMat SInv = invertSmallMat<ObsN>(S);
        GainMat K = PHT * SInv;

        state = state + K * innovation;

        // Joseph-form covariance update preserves symmetry and positive semi-definiteness:
        // P = (I - K * H) * P * (I - K * H)^T + K * R * K^T
        StateMat I = identityStateMat();
        StateMat I_KH = I - K * H;
        stateCov = I_KH * stateCov * linalg::transpose(I_KH) +
                   K * obsCov * linalg::transpose(K);
    }

    // Convenience step: predict then correct
    void update(double dt, const ObsVec& observation) {
        predict(dt);
        correct(observation);
    }

    static StateMat identityStateMat() {
        StateMat I{};
        for (std::size_t i = 0; i < N; ++i) {
            I[i][i] = 1.0;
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
    static linalg::mat<double, M, M> invertSmallMat(const linalg::mat<double, M, M>& A) {
        std::array<std::array<double, M>, M> augA{};
        std::array<std::array<double, M>, M> augI{};

        for (std::size_t r = 0; r < M; ++r) {
            for (std::size_t c = 0; c < M; ++c) {
                augA[r][c] = A[r][c];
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

        linalg::mat<double, M, M> inv{};
        for (std::size_t r = 0; r < M; ++r) {
            for (std::size_t c = 0; c < M; ++c) {
                inv[r][c] = augI[r][c];
            }
        }
        return inv;
    }
};
#ifndef KALMAN_FILTER_H
#define KALMAN_FILTER_H

#include "Matrices.h"

struct KalmanState
{
    float x_hat[4] = {0, 0, 0, 0}; // [z, dz, theta, dtheta]

    // Mise à jour de l'estimation
    void update(float z_meas, float theta_meas, const float u[2])
    {
        float y_err[2] = {z_meas - x_hat[0], theta_meas - x_hat[2]};
        float x_next[4] = {0, 0, 0, 0};

        for (int i = 0; i < 4; i++)
        {
            // Ad * x_hat
            for (int j = 0; j < 4; j++)
                x_next[i] += DroneData::Ad[i][j] * x_hat[j];
            // Bd * u
            for (int j = 0; j < 2; j++)
                x_next[i] += DroneData::Bd[i][j] * u[j];
            // Ld * y_err
            for (int j = 0; j < 2; j++)
                x_next[i] += DroneData::Ld[i][j] * y_err[j];
        }
        for (int i = 0; i < 4; i++)
            x_hat[i] = x_next[i];
    }
};

#endif
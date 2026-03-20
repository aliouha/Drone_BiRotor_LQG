#ifndef CONTROLLER_H
#define CONTROLLER_H

#include "Matrices.h"

struct LQRController
{
    float u[2] = {0, 0}; // [u1, u2]

    void compute(const float x_hat[4], float z_ref)
    {
        // u1 = Nbar * z_ref - (K_row1 * x_hat)
        u[0] = (DroneData::Nbar * z_ref) - (DroneData::K[0][0] * x_hat[0] + DroneData::K[0][1] * x_hat[1]);

        // u2 = - (K_row2 * x_hat) -> pour stabiliser theta à 0
        u[1] = -(DroneData::K[1][2] * x_hat[2] + DroneData::K[1][3] * x_hat[3]);
    }
};

#endif
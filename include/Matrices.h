#ifndef MATRICES_H
#define MATRICES_H

// Période d'échantillonnage : 10ms (100Hz)
#define DT 0.01f

namespace DroneData
{
    // Matrice Ad (4x4)
    static const float Ad[4][4] = {
        {1.0f, 0.01f, 0.0f, 0.0f},
        {0.0f, 1.0f, 0.0f, 0.0f},
        {0.0f, 0.0f, 1.0f, 0.01f},
        {0.0f, 0.0f, 0.0f, 1.00f}};

    // Matrice Bd (4x2)
    static const float Bd[4][2] = {
        {0.0001f, 0.0f},
        {0.0200f, 0.0f},
        {0.0f, 0.0015f},
        {0.0f, 0.3000f}};

    // Gain Kalman Ld (4x2)
    static const float Ld[4][2] = {
        {0.2773f, -0.0f},
        {0.2688f, 0.0f},
        {0.0f, 0.3646f},
        {0.0f, 0.3565f}};

    // Gain LQR K (2x4)
    static const float K[2][4] = {
        {38.7298f, 11.7784f, 0.0f, 0.0f},
        {0.0f, 0.0f, 77.4597f, 14.3235f}};

    static const float Nbar = 38.7298f;
    static const float MG = 4.905f; // Poids pour le stationnaire (m*g)
}

#endif
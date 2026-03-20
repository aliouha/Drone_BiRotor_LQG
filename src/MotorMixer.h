#ifndef MOTOR_MIXER_H
#define MOTOR_MIXER_H

#include <Arduino.h>
#include <Servo.h> // On utilise la librairie Servo pour piloter les ESC standards

// Pins PWM pour les ESC
#define PIN_MOTEUR_GAUCHE 9
#define PIN_MOTEUR_DROIT 10

class MotorMixer
{
private:
    Servo escGauche;
    Servo escDroit;

    // Paramètre de sécurité
    const int PWM_MIN = 1000;  // Arrêt (1ms)
    const int PWM_MAX = 2000;  // Plein gaz (2ms)
    const int PWM_IDLE = 1100; // Vitesse minimale de rotation

public:
    void init()
    {
        escGauche.attach(PIN_MOTEUR_GAUCHE);
        escDroit.attach(PIN_MOTEUR_DROIT);

        // Initialisation ESC (Calibration standard)
        stop();
    }

    // u1: Force verticale, u2: Moment de basculement
    // mg: Force de sustentation (poids du drone)
    void applyForces(float u1, float u2, float mg)
    {
        // 1. Distribution des forces
        // f = (Poids_partagé + Poussée_verticale_partagée) +/- Différentiel_angle
        float f_gauche = (mg / 2.0f) + (u1 / 2.0f) - (u2 / 2.0f);
        float f_droit = (mg / 2.0f) + (u1 / 2.0f) + (u2 / 2.0f);

        // 2. Conversion Force -> PWM (Simplifiée)
        // Dans la réalité, f = k * v^2, mais pour commencer, on fait linéaire
        // On suppose que mg correspond à un signal PWM moyen
        int pwmG = mapForceToPWM(f_gauche);
        int pwmD = mapForceToPWM(f_droit);

        // 3. Sécurité : Bornage (Constrain)
        pwmG = constrain(pwmG, PWM_MIN, PWM_MAX);
        pwmD = constrain(pwmD, PWM_MIN, PWM_MAX);

        escGauche.writeMicroseconds(pwmG);
        escDroit.writeMicroseconds(pwmD);
    }

    void stop()
    {
        escGauche.writeMicroseconds(PWM_MIN);
        escDroit.writeMicroseconds(PWM_MIN);
    }

private:
    int mapForceToPWM(float force)
    {
        // Calibration simple : 0 Newton = PWM_MIN, 10 Newtons = PWM_MAX
        // À ajuster selon tes moteurs réels
        float force_max = 10.0f;
        int pulse = PWM_MIN + (int)((force / force_max) * (PWM_MAX - PWM_MIN));
        return pulse;
    }
};

#endif
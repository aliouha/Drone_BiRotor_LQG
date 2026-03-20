#ifndef SENSORS_H
#define SENSORS_H

#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Wire.h>

// Définition des pins pour l'ultrason (HC-SR04)
#define TRIG_PIN 12
#define ECHO_PIN 13

class DroneSensors
{
private:
    Adafruit_MPU6050 mpu;
    float angle_offset = 0.0f;

public:
    // Initialisation des capteurs
    bool init()
    {
        bool status = true;

        // 1. Initialisation IMU
        if (!mpu.begin())
        {
            status = false;
        }

        // Configuration de la plage (250 deg/s est suffisant pour un drone stable)
        mpu.setGyroRange(MPU6050_RANGE_250_DEG);

        // 2. Configuration Pins Ultrason
        pinMode(TRIG_PIN, OUTPUT);
        pinMode(ECHO_PIN, INPUT);

        return status;
    }

    // Lecture de l'altitude z (en mètres)
    float readAltitude()
    {
        digitalWrite(TRIG_PIN, LOW);
        delayMicroseconds(2);
        digitalWrite(TRIG_PIN, HIGH);
        delayMicroseconds(10);
        digitalWrite(TRIG_PIN, LOW);

        long duration = pulseIn(ECHO_PIN, HIGH, 30000); // Timeout 30ms

        // Calcul : (temps * vitesse du son) / 2
        // Vitesse du son = 343 m/s ou 0.0343 cm/us
        float distance = (duration * 0.0343f) / 2.0f;

        return distance / 100.0f; // Conversion cm vers mètres
    }

    // Lecture de l'angle theta (en radians)
    float readAngle()
    {
        sensors_event_t a, g, temp;
        mpu.getEvent(&a, &g, &temp);

        // On utilise l'accéléromètre pour l'angle d'inclinaison
        // atan2(y, z) donne l'angle en radians
        float theta = atan2(a.acceleration.y, a.acceleration.z);

        return theta;
    }
};

#endif
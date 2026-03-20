#include <Arduino.h>

// On inclut nos briques de calcul (include/)
#include "KalmanFilter.h"
#include "Controller.h"

// On inclut nos briques matérielles (src/)
#include "Sensors.h"
#include "MotorMixer.h"

// Instanciation des objets
DroneSensors sensors;
KalmanState filter;
LQRController controller;
MotorMixer mixer;

// Variables de temps
unsigned long lastMicros = 0;
const unsigned long PERIOD_US = 10000; // 10ms = 10 000 microsecondes

// Consigne d'altitude (10 mètres)
const float Z_TARGET = 10.0f;

void setup()
{
  Serial.begin(115200);

  // Initialisation de la couche matérielle
  if (!sensors.init())
  {
    Serial.println("ERREUR: Capteur MPU6050 introuvable !");
    while (1)
      ; // Bloque si le hardware ne répond pas
  }

  mixer.init();

  Serial.println("Drone Bi-Rotor Initialisé. Prêt pour décollage.");
  lastMicros = micros();
}

void loop()
{
  unsigned long currentMicros = micros();

  // Boucle de contrôle stricte à 100Hz
  if (currentMicros - lastMicros >= PERIOD_US)
  {
    lastMicros = currentMicros;

    // 1. ACQUISITION (Sensors)
    float z_raw = sensors.readAltitude();
    float theta_raw = sensors.readAngle();

    // 2. ESTIMATION (Kalman)
    // On donne la mesure et la commande précédente pour estimer l'état actuel
    filter.update(z_raw, theta_raw, controller.u);

    // 3. CALCUL COMMANDE (LQR)
    // On utilise l'état "propre" (x_hat) pour décider de la force
    controller.compute(filter.x_hat, Z_TARGET);

    // 4. ACTION (MotorMixer)
    // On applique u1, u2 en ajoutant le poids mg pour le stationnaire
    mixer.applyForces(controller.u[0], controller.u[1], DroneData::MG);

    // 5. DEBUG (Télémétrie)
    // Permet de voir sur le Serial Plotter si z_est suit bien Z_TARGET
    Serial.print("Target:");
    Serial.print(Z_TARGET);
    Serial.print(" ");
    Serial.print("Z_Est:");
    Serial.println(filter.x_hat[0]);
  }
}
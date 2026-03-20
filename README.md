# Drone Bi-Rotor LQG — Embedded C++ Implementation

> **LQG Control | STM32 | PlatformIO | MATLAB Validated**

---

## Project Overview — Vue d'ensemble

Ce projet implémente en C++ embarqué la commande LQG (LQR + Filtre de Kalman)
pour un drone bi-rotor, validée au préalable par simulation MATLAB/Simulink.

Le code tourne sur **STM32F446RE** via **PlatformIO** avec le framework Arduino.

---

## MATLAB Validation — Validation Simulation

> 📁 Projet MATLAB : [DroneBI_Rotor](https://github.com/aliouha/DroneBI_Rotor)

Avant l'implémentation embarquée, le système a été entièrement validé sous MATLAB/Simulink :

### Résultats de simulation
```
Signal altimètre bruité  : z_réel  ± 5m oscillation
Signal Kalman estimé     : z_est   ± 0.1m  ✔
Réduction bruit          : > 95%
Consigne z = 20m         : atteinte en ≈ 2s ✔
Angle φ en régime        : ≈ 0 rad ✔
```

### Matrices discrètes (Te = 10ms, ZOH)
```
Ad = [1.0000  0.0100  0.0000  0.0000]
     [0.0000  1.0000  0.0000  0.0000]
     [0.0000  0.0000  1.0000  0.0100]
     [0.0000  0.0000  0.0000  1.0000]

Bd = [0.0001  0.0000]
     [0.0200  0.0000]
     [0.0000  0.0015]
     [0.0000  0.3000]

K  = [38.7298  11.7784   0.0000   0.0000]
     [ 0.0000   0.0000  77.4597  14.3235]

Ld = [0.2773   0.0000]
     [0.2688   0.0000]
     [0.0000   0.3646]
     [0.0000   0.3565]

Nbar = 38.7298
```

---

## Hardware — Matériel

### 🧠 Microcontrôleur

| Composant | Modèle | Détail |
|-----------|--------|--------|
| MCU | STM32F446RE Nucleo | 180MHz, Cortex-M4 |
| Framework | Arduino (PlatformIO) | abstraction HAL |
| Fréquence contrôle | 100Hz (Te=10ms) | boucle temps réel |

### 📡 Capteurs

| Composant | Modèle | Mesure | Interface |
|-----------|--------|--------|-----------|
| IMU | MPU-6050 | φ, φ̇ (gyro+accel) | I2C |
| Altimètre | HC-SR04 | z (ultrason) | GPIO |

### ⚡ Actionneurs

| Composant | Modèle | Rôle |
|-----------|--------|------|
| ESC x2 | 30A BLHeli | Contrôleur moteur brushless |
| Moteur brushless x2 | 2212 920KV | Rotor gauche + droit |
| Hélice x2 | 10x4.5 CW/CCW | Poussée |
| Batterie | LiPo 3S 2200mAh | Alimentation |

### 🔌 Architecture hardware
```
              LiPo 3S (11.1V)
                    │
         ┌──────────┴──────────┐
         │                     │
      BEC 5V               ESC x2
         │               │        │
    STM32F446RE        Motor1   Motor2
         │
    ┌────┼────┐
    │    │    │
 MPU6050 HC-SR04 USB/Serial
 (I2C)  (GPIO)  (Debug)
```

### 💰 Budget estimé

| Composant | Prix |
|-----------|------|
| STM32 Nucleo F446RE | ~15€ |
| MPU-6050 | ~3€ |
| HC-SR04 | ~2€ |
| Moteurs x2 | ~20€ |
| ESC x2 | ~20€ |
| LiPo 3S | ~15€ |
| Hélices + cadre | ~15€ |
| **Total** | **~90€** |

---

## Software — Architecture Code

### PlatformIO Configuration
```ini
[env:nucleo_f446re]
platform  = ststm32
board     = nucleo_f446re
framework = arduino

lib_deps =
    adafruit/Adafruit MPU6050
    adafruit/Adafruit Unified Sensor
```

### Project Structure — Structure du projet
```
Drone_BiRotor_LQG/
├── include/
│   ├── Matrices.h        # Gains MATLAB : Ad, Bd, K, Ld, Nbar
│   ├── KalmanFilter.h    # Filtre de Kalman discret
│   ├── Controller.h      # Loi de commande LQR
│   └── README
├── src/
│   ├── main.cpp          # Boucle principale 100Hz
│   ├── MotorMixer.h      # u1,u2 → T1,T2 → PWM ESC
│   └── Sensors.h         # MPU6050 + HC-SR04
├── test/
├── .gitignore
└── platformio.ini
```

### Control Pipeline — Pipeline de contrôle
```
Boucle 100Hz (Te = 10ms)
│
├── 1. ACQUISITION
│       z_raw     ← HC-SR04 (ultrason)
│       theta_raw ← MPU6050 (IMU)
│
├── 2. ESTIMATION (Kalman)
│       x̂[k+1] = Ad*x̂[k] + Bd*u[k] + Ld*(y[k] - C*x̂[k])
│       x̂ = [z_est, dz_est, phi_est, dphi_est]
│
├── 3. COMMANDE (LQR)
│       u1 = Nbar*z_ref - K[0]*x̂  (altitude)
│       u2 = -K[1]*x̂              (tangage)
│
├── 4. ACTIONNEURS (MotorMixer)
│       T1 = (mg + u1 - u2) / 2
│       T2 = (mg + u1 + u2) / 2
│       PWM_ESC ← T1, T2
│
└── 5. TELEMETRIE (Serial)
        Target | Z_Est | Phi → Serial Plotter
```

---

## How to Build — Compiler et Flasher
```bash
# 1. Cloner le repo
git clone https://github.com/aliouha/Drone_BiRotor_LQG.git

# 2. Ouvrir dans VSCode avec PlatformIO
code Drone_BiRotor_LQG

# 3. Compiler
pio run

# 4. Flasher STM32
pio run --target upload

# 5. Monitor Serial
pio device monitor --baud 115200
```

---

## Serial Plotter Output — Télémétrie
```
Target:10.00 Z_Est:0.00    ← décollage
Target:10.00 Z_Est:5.23    ← montée
Target:10.00 Z_Est:9.87    ← approche
Target:10.00 Z_Est:10.01   ← stabilisé ✔
```

---

## Related Projects — Projets liés

| Projet | Description |
|--------|-------------|
| [DroneBI_Rotor](https://github.com/aliouha/DroneBI_Rotor) | Simulation MATLAB/Simulink |
| [MoteurCC](https://github.com/aliouha/MoteurCC) | Commande MCC + STM32 |
| [PenduleInverseSimulink](https://github.com/aliouha/PenduleInverseSimulink) | Pendule inversé LQG |

---

*Developed with MATLAB R2024a + PlatformIO + VSCode*
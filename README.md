# 🚀 Trajectory Estimator

A C++ implementation of a real-time **3D rocket trajectory estimator** using **Kalman Filtering**.  
The project fuses telemetry data (position, velocity, acceleration) from onboard avionics and ground station sources to produce a smoothed and continuously updated estimate of the rocket’s position and velocity in 3D space.

---

## 🧠 Overview

`trajectoryEstimator` is designed for integration with a **Ground Station Software Suite** to track rocket flight in real-time.  
It leverages **Kalman filters** for noise reduction and predictive modeling, updating the rocket’s trajectory using live telemetry packets.

The estimator is modular and easily extendable to different telemetry formats or sensors.

---

## ⚙️ Features

- **3D Kalman Filter** for state estimation of:
  - Position: (x, y, z)
  - Velocity: (vx, vy, vz)
- **Eigen** for linear algebra and matrix operations
- **Live update loop** for incoming telemetry data
- **Error-tuning** via configurable process and measurement noise constants
- **Integration-ready** for ground station telemetry visualization
- Designed with **object-oriented architecture** for clarity and modularity

---

## 🧩 Architecture

**Core Classes:**

| Class | Description |
|-------|--------------|
| `KalmanFilter3D` | Handles prediction and update cycles for position and velocity estimation. |
| `TrajectoryEstimator` | High-level manager that applies the filter to telemetry packets. |
| `RocketTelemPacket` | Represents incoming telemetry data (timestamp, acceleration, position, velocity). |
| `GroundStationInterface` | Optional interface to connect with data visualization modules. |

---

## 📐 Mathematical Model

The estimator assumes constant acceleration within short time intervals.  
The **state vector** and **observation model** are defined as:

\[
x = 
\begin{bmatrix}
p_x \\ p_y \\ p_z \\ v_x \\ v_y \\ v_z
\end{bmatrix}, \quad
z =
\begin{bmatrix}
p_x \\ p_y \\ p_z
\end{bmatrix}
\]

The Kalman filter follows standard discrete-time equations:

\[
x_k^- = A x_{k-1} + B u_k, \quad
P_k^- = A P_{k-1} A^T + Q
\]

\[
K_k = P_k^- H^T (H P_k^- H^T + R)^{-1}, \quad
x_k = x_k^- + K_k (z_k - H x_k^-)
\]

---

## 🛠️ Dependencies

- **C++17** or newer  
- **Eigen 3** (for matrix operations)  
- **CMake** (for building)

---

## 📦 Build Instructions

```bash
# Clone the repository
git clone https://github.com/rafaelmirzoyan/trajectoryEstimator.git
cd trajectoryEstimator

# Create build directory
mkdir build && cd build

# Configure and build
cmake ..
make

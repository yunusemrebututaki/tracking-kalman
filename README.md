# Kalman Filter-Based Target Tracking

A Python-based target tracking project comparing a **Constant Velocity (CV) Kalman Filter** and a **Constant Turn Rate and Velocity (CTRV) Extended Kalman Filter (EKF)** under different motion and sensor conditions.

The project investigates how motion models affect tracking accuracy, particularly during turning maneuvers and temporary sensor outages. It also evaluates computational performance, memory requirements, and statistical significance through repeated Monte Carlo experiments.

## 1. Project Overview

Two Kalman filtering approaches are implemented and compared:

- **Constant Velocity (CV) Kalman Filter:** Assumes constant velocity and uses a linear state-space model.
- **CTRV-EKF:** Models motion with constant turn rate and velocity using a nonlinear state-space model and an Extended Kalman Filter.

The objective is to investigate the strengths and limitations of each approach under different tracking scenarios.

## 2. State-Space Models

### Constant Velocity Kalman Filter

The state vector is defined as:

\[
x = [p_x,\ p_y,\ v_x,\ v_y]^T
\]

Where:

- \(p_x, p_y\): Position coordinates
- \(v_x, v_y\): Velocity components

The filter uses a constant velocity motion model with a linear state transition matrix.

### CTRV Extended Kalman Filter

The CTRV state vector is defined as:

\[
x = [p_x,\ p_y,\ v,\ \theta,\ \omega]^T
\]

Where:

- \(p_x, p_y\): Position coordinates
- \(v\): Speed
- \(\theta\): Heading angle
- \(\omega\): Turn rate

The nonlinear motion model is linearized using the Jacobian matrix during the EKF prediction step.

Both filters use position measurements and the same measurement noise covariance.

## 3. Simulation Setup

The simulation uses the following parameters:

| Parameter | Value |
|---|---:|
| Time step | 0.1 s |
| Number of simulation steps | 200 |
| Initial position | (0, 0) m |
| Initial velocity | (20, 0) m/s |
| Measurement noise standard deviation | 3 m |
| Turn rate | 0.2 rad/s |
| Turn start step | 100 |
| Turn end step | 140 |
| Sensor outage start step | 80 |
| Sensor outage end step | 100 |
| Monte Carlo repetitions | 30 |

The same initial speed and direction information is provided to both filters. This is a simulation assumption and should be considered when interpreting the results.

## 4. Test Scenarios

Three scenarios are evaluated.

### Scenario A: Straight-Line Motion

The target moves with constant velocity.

This scenario evaluates the performance of both filters when the Constant Velocity model matches the target motion.

### Scenario B: Turning Motion

The target performs a turning maneuver with a constant turn rate.

This scenario evaluates the ability of the CTRV-EKF to represent nonlinear turning motion compared with the linear Constant Velocity model.

### Scenario C: Sensor Outage

The target follows the turning trajectory while position measurements are temporarily unavailable.

The sensor outage occurs between simulation steps 80 and 99, immediately before the turning maneuver.

This scenario evaluates how both filters behave when measurements are temporarily missing.

## 5. Evaluation Metrics

The filters are evaluated using the following metrics:

- Root Mean Square Error (RMSE)
- Mean Absolute Error (MAE)
- Maximum Position Error
- Monte Carlo mean RMSE
- Monte Carlo standard deviation
- Average execution time per filter step
- 95th percentile execution time
- Estimated NumPy array memory usage

Statistical analysis includes:

- Paired t-test
- Wilcoxon signed-rank test
- Shapiro-Wilk normality test
- 95% confidence intervals
- Cohen's dz effect size

The statistical tests are used to evaluate the differences between the two filters across repeated experiments.

## 6. Monte Carlo Results

Each scenario is evaluated using 30 independent experiments.

The following table presents the mean RMSE results.

| Scenario | CV Kalman RMSE (m) | CTRV-EKF RMSE (m) | CTRV Improvement |
|---|---:|---:|---:|
| A - Straight Motion | 1.2474 | 2.2852 | -83.20% |
| B - Turning Motion | 5.6210 | 2.2981 | 59.12% |
| C - Sensor Outage | 5.6122 | 3.8070 | 32.16% |

### Interpretation

- **Scenario A:** The Constant Velocity filter performs better because its motion model matches the target trajectory.
- **Scenario B:** The CTRV-EKF achieves lower RMSE because its motion model represents turning behavior more effectively.
- **Scenario C:** The CTRV-EKF achieves lower mean RMSE, but its results show considerably higher run-to-run variability.

These results indicate that filter performance depends on the target motion model and measurement conditions. The CTRV-EKF is not universally superior to the Constant Velocity filter.

## 7. Result Visualizations

### Monte Carlo Comparison

Mean RMSE comparison across the three scenarios.

![Monte Carlo Comparison](results/monte_carlo_karsilastirma.png)

### Monte Carlo Standard Deviation

Comparison of RMSE variability across repeated experiments.

![Monte Carlo Standard Deviation](results/monte_carlo_standart_sapma.png)

### Scenario-Based Filter Comparison

Comparison of filter performance under different motion and sensor conditions.

![Filter Scenario Comparison](results/filtre_senaryo_karsilastirma.png)

Additional analysis figures are available in the `results/` directory.

## 8. Computational Performance

Execution time is measured using Python's `time.perf_counter_ns()`.

The measurements include filter prediction and measurement correction operations, excluding initialization and data generation.

The experiments use warm-up iterations followed by repeated timing measurements.

The CTRV-EKF requires more computation per step than the Constant Velocity filter due to its nonlinear motion model and Jacobian calculations.

These measurements represent execution performance on a desktop Python environment. They do not constitute embedded hardware benchmarks.

## 9. Memory Usage

The estimated NumPy array memory requirements are:

| Filter | NumPy Array Memory |
|---|---:|
| Constant Velocity Kalman Filter | 640 bytes |
| CTRV-EKF | 752 bytes |

The CTRV-EKF uses approximately 17.5% more NumPy array memory.

These values represent the memory occupied by the measured NumPy arrays. They do not include Python object overhead, temporary arrays, interpreter memory, or external library memory.

## 10. Project Structure

```text
tracking-kalman/
│
├── README.md
├── requirements.txt
├── .gitignore
│
├── docs/
│   └── notlar.md
│
├── results/
│   ├── acisal_hiz_analizi.png
│   ├── acisal_hiz_analizi_detayli.png
│   ├── ctrv_analiz.png
│   ├── ctrv_belirsizlik_analizi.png
│   ├── ctrv_kalman_karsilastirma.png
│   ├── filtre_karsilastirma.png
│   ├── filtre_senaryo_karsilastirma.png
│   ├── kalman_senaryo_karsilastirma.png
│   ├── monte_carlo_karsilastirma.png
│   └── monte_carlo_standart_sapma.png
│
└── src/
    ├── kalman_ctrv.py
    ├── kalman_sabit_hiz.py
    ├── metrics.py
    ├── parametreler.py
    ├── run_experiments.py
    ├── sensor.py
    ├── simulation.py
    ├── test_ctrv_analiz.py
    ├── test_ctrv_q_analizi.py
    ├── test_monte_carlo.py
    ├── test_sensor.py
    ├── test_simulation.py
    │
    └── results/
        ├── ctrv_analiz.png
        ├── filtre_senaryo_karsilastirma.png
        ├── monte_carlo_karsilastirma.png
        └── monte_carlo_standart_sapma.png
```

## 11. Installation and Usage

### Clone the Repository

```bash
git clone https://github.com/yunusemrebututaki/tracking-kalman.git
cd tracking-kalman
```

### Install Dependencies

```bash
py -m pip install -r requirements.txt
```

### Run the Experiments

```bash
cd src
py run_experiments.py
```

The experiment script executes the tracking simulations, evaluates both filters, and generates result visualizations.

### Run Individual Analysis Scripts

For additional analyses:

```bash
py test_ctrv_analiz.py
py test_ctrv_q_analizi.py
py test_monte_carlo.py
py test_sensor.py
py test_simulation.py
```

Run these commands from the `src` directory.

## 12. Limitations

The project has several limitations:

- The experiments use predefined simulated trajectories rather than real-world tracking data.
- The initial speed and direction are assumed to be known.
- The process noise parameters are selected empirically.
- The CTRV-EKF performance depends on the selected process noise covariance.
- The sensor outage is simulated and does not represent every possible real sensor failure.
- Computational performance is evaluated on a desktop Python environment rather than embedded hardware.
- The results are based on a limited set of motion scenarios and simulation parameters.

Therefore, the results should be interpreted within the scope of the implemented simulation environment.

## 13. Technologies

- Python
- NumPy
- SciPy
- Matplotlib
- Kalman Filtering
- Extended Kalman Filtering
- Monte Carlo Simulation
- Statistical Analysis

## 14. License

No license has been specified for this repository yet.
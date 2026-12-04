# Kalman Filter-Based Target Tracking

Target tracking is relevant to automotive systems that follow surrounding vehicles, radar-based defense applications, and autonomous navigation. This project uses simulation to compare two Kalman-filter-based approaches and examine how their performance changes with target motion and temporary sensor outages.

A Python-based study comparing a **Constant Velocity (CV) Kalman Filter** and a **Constant Turn Rate and Velocity (CTRV) Extended Kalman Filter (EKF)** under different motion and sensor conditions.

## Target Tracking Visualization

The figure below shows the simulated target trajectory, noisy sensor measurements, and the estimates produced by both filters. It includes a temporary measurement outage followed by a turning maneuver.

![Target tracking trajectory](results/target_tracking_trajectory.png)

The animation shows how both estimates evolve over time.

![Target tracking animation](results/target_tracking_animation.gif)

## 1. Project Overview

Two Kalman filtering approaches are implemented and compared:

- **Constant Velocity (CV) Kalman Filter:** Assumes constant velocity and uses a linear state-space model.
- **CTRV-EKF:** Models motion with constant turn rate and velocity using a nonlinear state-space model and an Extended Kalman Filter.

The objective is to investigate the strengths and limitations of each approach under different tracking scenarios. The project also evaluates computational performance and statistical differences through repeated Monte Carlo experiments.

## 2. State-Space Models

### Constant Velocity Kalman Filter

The state vector is:

$$
x = [p_x,\ p_y,\ v_x,\ v_y]^T
$$

where:

- $p_x, p_y$: Position coordinates
- $v_x, v_y$: Velocity components

The filter uses a constant-velocity motion model with a linear state transition matrix.

### CTRV Extended Kalman Filter

The CTRV state vector is:

$$
x = [p_x,\ p_y,\ v,\ \theta,\ \omega]^T
$$

where:

- $p_x, p_y$: Position coordinates
- $v$: Speed
- $\theta$: Heading angle
- $\omega$: Turn rate

The nonlinear motion model is linearized using the Jacobian matrix during the EKF prediction step.

Both filters use position measurements and the same measurement-noise covariance. The initial speed and direction are assumed to be known and are provided to both filters.

## 3. Simulation Setup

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
| Sensor outage end step | 99 |
| Monte Carlo repetitions | 30 |

The sensor outage affects steps 80–99. The turning maneuver starts at step 100 and ends at step 140.

## 4. Test Scenarios

### Scenario A: Straight-Line Motion

The target moves with constant velocity. This scenario evaluates both filters when the Constant Velocity model matches the target motion.

### Scenario B: Turning Motion

The target performs a turning maneuver with a constant turn rate. This scenario evaluates the ability of the CTRV-EKF to represent nonlinear turning motion compared with the linear Constant Velocity model.

### Scenario C: Sensor Outage

The target follows the turning trajectory while position measurements are temporarily unavailable between steps 80 and 99. The turning maneuver begins immediately after the outage, at step 100.

This scenario evaluates how both filters behave when measurements are temporarily missing and the target subsequently changes direction.

## 5. Evaluation Metrics

The filters are evaluated using:

- Root Mean Square Error (RMSE)
- Mean Absolute Error (MAE)
- Maximum position error
- Monte Carlo mean RMSE
- Monte Carlo RMSE standard deviation
- Average execution time per filter step
- Median execution time per filter step
- 95th percentile (p95) execution time

Statistical analysis includes a paired t-test, Wilcoxon signed-rank test, Shapiro-Wilk normality test, 95% confidence intervals, and Cohen's $d_z$ effect size.

## 6. Monte Carlo Results

Each scenario is evaluated using 30 experiments with different sensor-noise random seeds. The table presents the mean RMSE across those experiments.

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

## 7. Statistical Analysis

The statistical tests use paired RMSE results from the same 30 Monte Carlo runs. The paired difference is defined as:

$$
d = RMSE_{CV} - RMSE_{CTRV}
$$

A positive mean difference favors CTRV-EKF; a negative mean difference favors the CV Kalman Filter.

| Scenario | Mean paired difference (m) | 95% CI (m) | Paired t-test p | Wilcoxon p | Shapiro-Wilk p | Cohen's $d_z$ |
|---|---:|---:|---:|---:|---:|---:|
| A - Straight Motion | -1.0378 | [-1.0920, -0.9836] | 1.15e-26 | 1.86e-09 | 0.824481 | -7.1515 |
| B - Turning Motion | 3.3229 | [3.2173, 3.4286] | 7.76e-33 | 1.86e-09 | 0.195418 | 11.7409 |
| C - Sensor Outage | 1.8051 | [1.0823, 2.5280] | 1.88e-05 | 1.60e-05 | 5.83e-05 | 0.9325 |

The Shapiro-Wilk test does not reject the normality assumption for the paired differences in Scenarios A and B. It rejects that assumption in Scenario C. Both the paired t-test and Wilcoxon signed-rank test are reported to show the results from parametric and non-parametric paired comparisons.

At a 0.05 significance level, both paired tests indicate a statistically significant difference between the filters in all three scenarios. The direction of the difference changes with the scenario: CV performs better in straight-line motion, while CTRV-EKF performs better in the turning and sensor-outage scenarios.

## 8. Result Visualizations

### Monte Carlo Mean RMSE

![Monte Carlo comparison](results/monte_carlo_comparison.png)

### Monte Carlo Standard Deviation

![Monte Carlo standard deviation](results/monte_carlo_standard_deviation.png)

### Scenario-Based Filter Comparison

![Filter scenario comparison](results/filter_scenario_comparison.png)

Additional analysis figures are available in the `results/` directory.

## 9. Computational Performance

Execution time is measured using Python's `time.perf_counter_ns()`.

The measurements include filter prediction and measurement-correction operations, excluding filter initialization and data generation. Five warm-up runs are performed before 50 measured repetitions.

The script reports average, median, p95, and maximum per-step execution times, as well as average total execution time for each scenario. The CTRV-EKF generally requires more computation per step because of its nonlinear motion model and Jacobian calculations.

These measurements are specific to the machine and Python environment used for execution. They are not embedded-hardware benchmarks.

## 10. Project Structure

```text
tracking-kalman/
│
├── README.md
├── requirements.txt
├── .gitignore
│
├── docs/
│   └── interview_notes.md
│
├── results/
│   ├── target_tracking_trajectory.png
│   ├── target_tracking_animation.gif
│   ├── monte_carlo_comparison.png
│   ├── monte_carlo_standard_deviation.png
│   ├── filter_scenario_comparison.png
│   ├── filter_comparison.png
│   ├── kalman_scenario_comparison.png
│   ├── ctrv_kalman_comparison.png
│   ├── ctrv_analysis.png
│   ├── ctrv_uncertainty_analysis.png
│   ├── turn_rate_analysis.png
│   └── turn_rate_detailed_analysis.png
│
└── src/
    ├── kalman_ctrv.py
    ├── kalman_constant_velocity.py
    ├── metrics.py
    ├── parameters.py
    ├── run_experiments.py
    ├── generate_tracking_visuals.py
    ├── sensor.py
    ├── simulation.py
    ├── analysis_ctrv.py
    ├── analysis_ctrv_process_noise.py
    ├── analysis_monte_carlo.py
    ├── test_sensor.py
    └── test_simulation.py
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

### Run the Main Experiments

```bash
cd src
py run_experiments.py
```

The experiment script runs the three tracking scenarios, performs the 30-run Monte Carlo comparison and statistical analysis, measures execution time, and generates the result plots in the repository-level `results/` directory.

### Generate the Trajectory Figure and GIF

Run this command from the `src` directory:

```bash
py generate_tracking_visuals.py
```

### Run Additional Analysis Scripts

Run these commands from the `src` directory:

```bash
py analysis_ctrv.py
py analysis_ctrv_process_noise.py
py analysis_monte_carlo.py
```

### Run Sensor and Scenario Checks

```bash
py test_sensor.py
py test_simulation.py
```

## 12. Limitations

The project has several limitations:

- The experiments use predefined simulated trajectories rather than real-world tracking data.
- The initial speed and direction are assumed to be known.
- Process-noise parameters are selected empirically rather than through an optimization procedure.
- CTRV-EKF performance depends on the selected process-noise covariance.
- The sensor outage is simulated and does not represent every possible real sensor failure.
- Computational performance is evaluated on a desktop Python environment rather than embedded hardware.
- The results are based on a limited set of motion scenarios and simulation parameters.

Therefore, the results should be interpreted within the scope of the implemented simulation environment.

## 13. Technologies

- Python
- NumPy
- SciPy
- Matplotlib
- Pillow
- Kalman Filtering
- Extended Kalman Filtering
- Monte Carlo Simulation
- Statistical Analysis

## 14. License

No license has been specified for this repository yet.

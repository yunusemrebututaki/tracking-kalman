import os

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import FuncAnimation, PillowWriter

from kalman_ctrv import KalmanCTRV
from kalman_constant_velocity import KalmanFilter
from parameters import baslangic_hiz, dt
from sensor import sensor_olcumu
from simulation import senaryo_c


def run_filter(filter_instance, measurements):
    estimates = [filter_instance.x.copy()]

    for measurement in measurements[1:]:
        filter_instance.tahmin_et()

        if not np.isnan(measurement).any():
            filter_instance.duzelt(measurement)

        estimates.append(filter_instance.x.copy())

    return np.asarray(estimates)


def generate_visuals():
    project_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    results_dir = os.path.join(project_root, "results")
    os.makedirs(results_dir, exist_ok=True)

    ground_truth = senaryo_c()
    measurements = sensor_olcumu(ground_truth, kaybolma=True)

    cv_filter = KalmanFilter(measurements[0])
    cv_filter.x[2] = baslangic_hiz[0]
    cv_filter.x[3] = baslangic_hiz[1]

    ctrv_filter = KalmanCTRV(measurements[0])

    cv_estimates = run_filter(cv_filter, measurements)
    ctrv_estimates = run_filter(ctrv_filter, measurements)

    truth_xy = ground_truth[:, :2]
    cv_xy = cv_estimates[:, :2]
    ctrv_xy = ctrv_estimates[:, :2]
    time = np.arange(len(truth_xy)) * dt

    # Static trajectory comparison
    figure, axis = plt.subplots(figsize=(9, 7))
    axis.plot(
        truth_xy[:, 0],
        truth_xy[:, 1],
        linewidth=2.5,
        label="Ground truth"
    )

    valid_measurements = ~np.isnan(measurements[:, 0])
    axis.scatter(
        measurements[valid_measurements, 0],
        measurements[valid_measurements, 1],
        s=22,
        alpha=0.42,
        label="Sensor measurements"
    )

    axis.plot(
        cv_xy[:, 0],
        cv_xy[:, 1],
        "--",
        linewidth=2,
        label="CV Kalman estimate"
    )

    axis.plot(
        ctrv_xy[:, 0],
        ctrv_xy[:, 1],
        "-.",
        linewidth=2,
        label="CTRV-EKF estimate"
    )

    axis.scatter(
        [truth_xy[0, 0]],
        [truth_xy[0, 1]],
        marker="o",
        s=70,
        label="Start"
    )

    axis.scatter(
        [truth_xy[-1, 0]],
        [truth_xy[-1, 1]],
        marker="X",
        s=85,
        label="End"
    )

    axis.set_title("Target Tracking: Sensor Outage Followed by a Turn")
    axis.set_xlabel("X position (m)")
    axis.set_ylabel("Y position (m)")
    axis.grid(True, alpha=0.3)
    axis.set_aspect("equal", adjustable="datalim")
    axis.legend(loc="best", fontsize=9)

    axis.text(
        0.02,
        0.98,
        "No measurements: 8.0-9.9 s\\nTurn begins: 10.0 s",
        transform=axis.transAxes,
        va="top",
        ha="left",
        bbox={
            "boxstyle": "round,pad=0.4",
            "facecolor": "white",
            "alpha": 0.85
        }
    )

    figure.tight_layout()
    figure.savefig(
        os.path.join(results_dir, "target_tracking_trajectory.png"),
        dpi=220,
        bbox_inches="tight"
    )
    plt.close(figure)

    # Animated trajectory comparison
    figure, axis = plt.subplots(figsize=(7, 6))
    axis.plot(
        truth_xy[:, 0],
        truth_xy[:, 1],
        ":",
        linewidth=1.6,
        alpha=0.65,
        label="Ground truth path"
    )

    measurement_scatter = axis.scatter(
        [],
        [],
        s=15,
        alpha=0.45,
        label="Measurements"
    )

    cv_line, = axis.plot([], [], "--", linewidth=2, label="CV Kalman")
    ctrv_line, = axis.plot([], [], "-.", linewidth=2, label="CTRV-EKF")
    cv_marker, = axis.plot([], [], "o", markersize=5)
    ctrv_marker, = axis.plot([], [], "o", markersize=5)
    truth_marker, = axis.plot(
        [],
        [],
        "*",
        markersize=10,
        label="Current true position"
    )

    status = axis.text(
        0.02,
        0.98,
        "",
        transform=axis.transAxes,
        va="top",
        ha="left",
        bbox={
            "boxstyle": "round,pad=0.35",
            "facecolor": "white",
            "alpha": 0.85
        }
    )

    axis.set_xlim(
        truth_xy[:, 0].min() - 8,
        truth_xy[:, 0].max() + 8
    )
    axis.set_ylim(
        truth_xy[:, 1].min() - 8,
        truth_xy[:, 1].max() + 8
    )
    axis.set_aspect("equal", adjustable="box")
    axis.set_xlabel("X position (m)")
    axis.set_ylabel("Y position (m)")
    axis.set_title("CV Kalman vs CTRV-EKF Target Tracking")
    axis.grid(True, alpha=0.3)
    axis.legend(loc="lower right", fontsize=8)

    frame_indices = np.linspace(2, len(truth_xy), 80, dtype=int)

    def update(frame_number):
        index = frame_indices[frame_number]
        current_measurements = measurements[:index]
        valid = ~np.isnan(current_measurements[:, 0])

        measurement_scatter.set_offsets(current_measurements[valid])
        cv_line.set_data(cv_xy[:index, 0], cv_xy[:index, 1])
        ctrv_line.set_data(ctrv_xy[:index, 0], ctrv_xy[:index, 1])

        cv_marker.set_data([cv_xy[index - 1, 0]], [cv_xy[index - 1, 1]])
        ctrv_marker.set_data(
            [ctrv_xy[index - 1, 0]],
            [ctrv_xy[index - 1, 1]]
        )
        truth_marker.set_data(
            [truth_xy[index - 1, 0]],
            [truth_xy[index - 1, 1]]
        )

        current_time = time[index - 1]
        outage_label = (
            " | SENSOR OUTAGE"
            if 8.0 <= current_time < 10.0
            else ""
        )
        turn_label = (
            " | TURNING"
            if 10.0 <= current_time <= 14.0
            else ""
        )

        status.set_text(
            f"Time: {current_time:4.1f} s"
            f"{outage_label}{turn_label}"
        )

        return (
            measurement_scatter,
            cv_line,
            ctrv_line,
            cv_marker,
            ctrv_marker,
            truth_marker,
            status
        )

    animation = FuncAnimation(
        figure,
        update,
        frames=len(frame_indices),
        interval=100,
        blit=False
    )

    animation.save(
        os.path.join(results_dir, "target_tracking_animation.gif"),
        writer=PillowWriter(fps=10),
        dpi=85
    )
    plt.close(figure)

    print("Generated:")
    print(" - results/target_tracking_trajectory.png")
    print(" - results/target_tracking_animation.gif")


if __name__ == "__main__":
    generate_visuals()

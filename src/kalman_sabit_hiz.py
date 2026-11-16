import numpy as np

from parametreler import (
    dt,
    Q_siddeti,
    P_baslangic,
    sensor_hatasi
)


class KalmanFilter:

    def __init__(self, ilk_olcum):

        # Durum vektörü: [x, y, vx, vy]
        self.x = np.array([
            ilk_olcum[0],
            ilk_olcum[1],
            0.0,
            0.0
        ], dtype=float)

        # Başlangıç belirsizlik matrisi
        self.P = np.eye(4) * P_baslangic

        # Hareket modeli matrisi
        self.F = np.array([
            [1, 0, dt, 0],
            [0, 1, 0, dt],
            [0, 0, 1, 0],
            [0, 0, 0, 1]
        ], dtype=float)

        # Sensör ölçüm matrisi
        self.H = np.array([
            [1, 0, 0, 0],
            [0, 1, 0, 0]
        ], dtype=float)

        # Hareket belirsizliği matrisi
        q = Q_siddeti

        self.Q = q * np.array([
            [dt**4/4, 0, dt**3/2, 0],
            [0, dt**4/4, 0, dt**3/2],
            [dt**3/2, 0, dt**2, 0],
            [0, dt**3/2, 0, dt**2]
        ])

        # Sensör belirsizliği matrisi
        self.R = np.eye(2) * sensor_hatasi**2

        # Birim matris
        self.I = np.eye(4)

    # ======================================
    # TAHMİN ADIMI
    # ======================================

    def tahmin_et(self):

        self.x = self.F @ self.x

        self.P = (
            self.F @ self.P @ self.F.T
            + self.Q
        )

        return self.x.copy()

    # ======================================
    # DÜZELTME ADIMI
    # ======================================

    def duzelt(self, olcum):

        olcum = np.asarray(olcum, dtype=float)

        # Ölçüm farkı
        y = olcum - self.H @ self.x

        # Ölçüm belirsizliği
        S = self.H @ self.P @ self.H.T + self.R

        # Kalman kazancı
        K = np.linalg.solve(
            S,
            self.H @ self.P
        ).T

        # Durum tahminini güncelle
        self.x = self.x + K @ y

        # Belirsizlik matrisini güncelle
        # Joseph formu sayısal kararlılığı artırır.
        A = self.I - K @ self.H

        self.P = (
            A @ self.P @ A.T
            + K @ self.R @ K.T
        )

        return self.x.copy()
import numpy as np

from parametreler import dt, sensor_hatasi, baslangic_hiz


class KalmanCTRV:

    def __init__(self, ilk_olcum):

        vx, vy = baslangic_hiz

        hiz = np.sqrt(vx**2 + vy**2)
        yon = np.arctan2(vy, vx)

        self.x = np.array([
            ilk_olcum[0],
            ilk_olcum[1],
            hiz,
            yon,
            0.0
        ], dtype=float)

        # Başlangıç belirsizlik matrisi
        # Sabit Hızlı Kalman ile konum ve hız belirsizliği
        # açısından daha tutarlı karşılaştırma için düzenlendi.
        self.P = np.diag([
            100.0,  # x konum varyansı
            100.0,  # y konum varyansı
            100.0,  # hız varyansı
            0.25,   # yön varyansı
            0.1     # açısal hız varyansı
        ])

        self.H = np.array([
            [1, 0, 0, 0, 0],
            [0, 1, 0, 0, 0]
        ], dtype=float)

        self.R = np.eye(2) * sensor_hatasi**2

        # Açısal hız süreç gürültüsü Q[4,4] = 0.010
        self.Q = np.diag([
            0.01, 0.01, 1.0, 0.1, 0.01
        ])

        self.I = np.eye(5)

    def hareket_modeli(self, durum):

        x, y, v, theta, omega = durum
        yeni_durum = durum.copy()

        if abs(omega) > 1e-5:

            aci = theta + omega * dt

            yeni_durum[0] = (
                x + (v / omega) *
                (np.sin(aci) - np.sin(theta))
            )

            yeni_durum[1] = (
                y + (v / omega) *
                (-np.cos(aci) + np.cos(theta))
            )

        else:

            yeni_durum[0] = x + v * np.cos(theta) * dt
            yeni_durum[1] = y + v * np.sin(theta) * dt

        yeni_durum[3] = theta + omega * dt

        return yeni_durum

    def jacobian_hesapla(self):

        _, _, v, theta, omega = self.x

        F = np.eye(5)

        if abs(omega) > 1e-5:

            aci = theta + omega * dt

            F[0, 2] = (
                np.sin(aci) - np.sin(theta)
            ) / omega

            F[0, 3] = (
                v / omega *
                (np.cos(aci) - np.cos(theta))
            )

            F[1, 2] = (
                -np.cos(aci) + np.cos(theta)
            ) / omega

            F[1, 3] = (
                v / omega *
                (np.sin(aci) - np.sin(theta))
            )

            F[0, 4] = (
                v * (
                    omega * dt * np.cos(aci)
                    - np.sin(aci)
                    + np.sin(theta)
                ) / omega**2
            )

            F[1, 4] = (
                v * (
                    omega * dt * np.sin(aci)
                    + np.cos(aci)
                    - np.cos(theta)
                ) / omega**2
            )

        else:

            F[0, 2] = np.cos(theta) * dt
            F[0, 3] = -v * np.sin(theta) * dt

            F[1, 2] = np.sin(theta) * dt
            F[1, 3] = v * np.cos(theta) * dt

            F[0, 4] = -v * np.sin(theta) * dt**2 / 2
            F[1, 4] = v * np.cos(theta) * dt**2 / 2

        F[3, 4] = dt

        return F

    def tahmin_et(self):

        F = self.jacobian_hesapla()

        self.x = self.hareket_modeli(self.x)

        self.P = F @ self.P @ F.T + self.Q

        return self.x.copy()

    def duzelt(self, olcum):

        olcum = np.asarray(olcum)

        y = olcum - self.H @ self.x

        S = self.H @ self.P @ self.H.T + self.R

        K = np.linalg.solve(
            S,
            self.H @ self.P
        ).T

        self.x = self.x + K @ y

        A = self.I - K @ self.H

        self.P = (
            A @ self.P @ A.T
            + K @ self.R @ K.T
        )

        return self.x.copy()
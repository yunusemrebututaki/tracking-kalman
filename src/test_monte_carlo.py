import numpy as np

from simulation import senaryo_a, senaryo_b, senaryo_c
from kalman_ctrv import KalmanCTRV

from parametreler import (
    sensor_hatasi,
    kaybolma_baslangic,
    kaybolma_bitis
)


DENEY_SAYISI = 30
Q_DEGERLERI = [0.010, 0.050]

senaryolar = {
    "Duz Hareket": senaryo_a(),
    "Donus": senaryo_b(),
    "Sensor Kaybi": senaryo_c()
}


def filtreyi_calistir(kalman, olcumler):

    tahminler = [kalman.x.copy()]

    for i in range(1, len(olcumler)):

        kalman.tahmin_et()

        if not np.isnan(olcumler[i]).any():
            kalman.duzelt(olcumler[i])

        tahminler.append(kalman.x.copy())

    return np.array(tahminler)


def rmse_hesapla(gercek, tahmin):

    hatalar = np.linalg.norm(
        gercek[:, :2] - tahmin[:, :2],
        axis=1
    )

    return np.sqrt(np.mean(hatalar ** 2))


tum_sonuclar = {}

print("\nCTRV-EKF Q PARAMETRESİ - TÜM SENARYOLAR")
print("=" * 90)


for senaryo_adi, gercek in senaryolar.items():

    gercek_konum = gercek[:, :2]

    tum_sonuclar[senaryo_adi] = {}

    for q_degeri in Q_DEGERLERI:

        rmse_listesi = []
        kayip_rmse_listesi = []

        for deney in range(DENEY_SAYISI):

            rng = np.random.default_rng(42 + deney)

            gurultu = rng.normal(
                0,
                sensor_hatasi,
                size=gercek_konum.shape
            )

            olcumler = gercek_konum + gurultu

            if senaryo_adi == "Sensor Kaybi":

                olcumler[
                    kaybolma_baslangic:kaybolma_bitis
                ] = np.nan

            kalman = KalmanCTRV(olcumler[0])
            kalman.Q[4, 4] = q_degeri

            tahminler = filtreyi_calistir(
                kalman,
                olcumler
            )

            rmse = rmse_hesapla(
                gercek,
                tahminler
            )

            rmse_listesi.append(rmse)

            if senaryo_adi == "Sensor Kaybi":

                hatalar = np.linalg.norm(
                    gercek_konum - tahminler[:, :2],
                    axis=1
                )

                kayip_rmse = np.sqrt(
                    np.mean(
                        hatalar[
                            kaybolma_baslangic:kaybolma_bitis
                        ] ** 2
                    )
                )

                kayip_rmse_listesi.append(kayip_rmse)

        rmse_listesi = np.array(rmse_listesi)

        tum_sonuclar[senaryo_adi][q_degeri] = {
            "ortalama": np.mean(rmse_listesi),
            "std": np.std(rmse_listesi),
            "minimum": np.min(rmse_listesi),
            "maksimum": np.max(rmse_listesi)
        }

        if senaryo_adi == "Sensor Kaybi":

            tum_sonuclar[senaryo_adi][q_degeri][
                "kayip_ortalama"
            ] = np.mean(kayip_rmse_listesi)


for senaryo_adi, q_sonuclari in tum_sonuclar.items():

    print(f"\n{senaryo_adi.upper()}")
    print("-" * 90)

    print(
        f"{'Metrik':<22}"
        f"{'Q=0.010':>18}"
        f"{'Q=0.050':>18}"
    )

    metrikler = [
        ("Ortalama RMSE", "ortalama"),
        ("RMSE Std", "std"),
        ("Minimum RMSE", "minimum"),
        ("Maksimum RMSE", "maksimum")
    ]

    if senaryo_adi == "Sensor Kaybi":
        metrikler.append(
            ("Kayıp RMSE", "kayip_ortalama")
        )

    for metrik_adi, anahtar in metrikler:

        q1 = q_sonuclari[0.010][anahtar]
        q2 = q_sonuclari[0.050][anahtar]

        print(
            f"{metrik_adi:<22}"
            f"{q1:>18.4f}"
            f"{q2:>18.4f}"
        )


print("\nQ PARAMETRESİ KARŞILAŞTIRMASI TAMAMLANDI.")
import numpy as np

from simulation import senaryo_b
from sensor import sensor_olcumu
from kalman_ctrv import KalmanCTRV
from metrics import metrikleri_hesapla
from parametreler import (
    donus_baslangic_adimi,
    donus_bitis_adimi,
    donus_hizi
)


# ==========================================
# 1. ORTAK DENEY VERİLERİ
# ==========================================

gercek = senaryo_b()
olcumler = sensor_olcumu(gercek)

q_degerleri = [
    0.001,
    0.005,
    0.010,
    0.020,
    0.025,
    0.030,
    0.035,
    0.040,
    0.045,
    0.050
]

sonuclar = []


# ==========================================
# 2. FARKLI Q DEĞERLERİNİ DENE
# ==========================================

for q_omega in q_degerleri:

    kalman = KalmanCTRV(olcumler[0])

    kalman.Q[4, 4] = q_omega

    tahminler = [kalman.x.copy()]

    for i in range(1, len(olcumler)):

        kalman.tahmin_et()

        if not np.isnan(olcumler[i]).any():
            kalman.duzelt(olcumler[i])

        tahminler.append(kalman.x.copy())

    tahminler = np.array(tahminler)

    # Konum performansı
    metrikler = metrikleri_hesapla(
        gercek,
        tahminler
    )

    omega = tahminler[:, 4]

    # Dönüşün orta bölümü
    donus = omega[
        donus_baslangic_adimi + 5:
        donus_bitis_adimi - 5
    ]

    donus_ortalama = np.mean(donus)

    # Gerçek açısal hızdan sapma
    donus_mae = np.mean(
        np.abs(donus - donus_hizi)
    )

    # Dönüş sonrası
    sonrasi = omega[
        donus_bitis_adimi + 10:
    ]

    sonuclar.append({
        "q": q_omega,
        "rmse": metrikler["RMSE"],
        "donus_ortalama": donus_ortalama,
        "donus_mae": donus_mae,
        "sonrasi_ortalama": np.mean(sonrasi),
        "sonrasi_std": np.std(sonrasi)
    })


# ==========================================
# 3. SONUÇ TABLOSU
# ==========================================

print("\nCTRV-EKF Q PARAMETRESİ ANALİZİ")
print("=" * 105)

print(
    f"{'Q Omega':<12}"
    f"{'RMSE':>12}"
    f"{'Dönüş Ort.':>16}"
    f"{'Dönüş MAE':>16}"
    f"{'Sonrası Ort.':>20}"
    f"{'Sonrası Std.':>20}"
)

print("-" * 105)

for sonuc in sonuclar:

    print(
        f"{sonuc['q']:<12.3f}"
        f"{sonuc['rmse']:>12.4f}"
        f"{sonuc['donus_ortalama']:>16.4f}"
        f"{sonuc['donus_mae']:>16.4f}"
        f"{sonuc['sonrasi_ortalama']:>20.4f}"
        f"{sonuc['sonrasi_std']:>20.4f}"
    )


print("\nGerçek dönüş açısal hızı:", donus_hizi)
print("Gerçek dönüş sonrası açısal hız: 0.0 rad/s")
print("\nQ PARAMETRESİ ANALİZİ TAMAMLANDI.")
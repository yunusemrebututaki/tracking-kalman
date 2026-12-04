import os
import numpy as np
import matplotlib.pyplot as plt

from simulation import senaryo_b
from sensor import sensor_olcumu
from kalman_ctrv import KalmanCTRV
from parameters import (
    dt,
    donus_baslangic_adimi,
    donus_bitis_adimi,
    donus_hizi
)


# ==========================================
# 1. VERİLERİ ÜRET
# ==========================================

gercek = senaryo_b()
olcumler = sensor_olcumu(gercek)


# ==========================================
# 2. CTRV-EKF
# ==========================================

kalman = KalmanCTRV(olcumler[0])

tahminler = [kalman.x.copy()]
omega_belirsizlikleri = [kalman.P[4, 4]]

for i in range(1, len(olcumler)):

    kalman.tahmin_et()

    if not np.isnan(olcumler[i]).any():
        kalman.duzelt(olcumler[i])

    tahminler.append(kalman.x.copy())
    omega_belirsizlikleri.append(kalman.P[4, 4])


tahminler = np.array(tahminler)
omega_belirsizlikleri = np.array(omega_belirsizlikleri)


# ==========================================
# 3. AÇISAL HIZ ANALİZİ
# ==========================================

zaman = np.arange(len(gercek)) * dt

tahmin_omega = tahminler[:, 4]

gercek_omega = np.zeros(len(gercek))

gercek_omega[
    donus_baslangic_adimi:
    donus_bitis_adimi + 1
] = donus_hizi

donus_ortasi = tahmin_omega[
    donus_baslangic_adimi + 5:
    donus_bitis_adimi - 5
]

donus_sonrasi = tahmin_omega[
    donus_bitis_adimi + 10:
]

donus_mae = np.mean(
    np.abs(donus_ortasi - donus_hizi)
)


# ==========================================
# 4. SONUÇLARI YAZDIR
# ==========================================

print("\nCTRV-EKF AÇISAL HIZ VE BELİRSİZLİK ANALİZİ")
print("=" * 65)

print("\nAÇISAL HIZ ANALİZİ")
print("-" * 65)

print("Gerçek dönüş hızı:", donus_hizi)

print(
    "Dönüşün ilk bölümü ortalaması:",
    np.mean(
        tahmin_omega[
            donus_baslangic_adimi:
            donus_baslangic_adimi + 10
        ]
    )
)

print(
    "Dönüşün orta bölümü ortalaması:",
    np.mean(donus_ortasi)
)

print("Dönüş orta bölümü MAE:", donus_mae)

print(
    "Dönüşün son bölümü ortalaması:",
    np.mean(
        tahmin_omega[
            donus_bitis_adimi - 10:
            donus_bitis_adimi + 1
        ]
    )
)

print("Dönüş sonrası ortalama:", np.mean(donus_sonrasi))
print("Dönüş sonrası standart sapma:", np.std(donus_sonrasi))


# ==========================================
# 5. BELİRSİZLİK ANALİZİ
# ==========================================

print("\nAÇISAL HIZ BELİRSİZLİK ANALİZİ")
print("-" * 65)

adimlar = [0, 50, 80, 100, 110, 120, 130, 140, 150, 170, 199]

print(f"{'Adım':<10}{'Omega':>15}{'Varyans':>15}")
print("-" * 40)

for adim in adimlar:

    print(
        f"{adim:<10}"
        f"{tahminler[adim, 4]:>15.5f}"
        f"{omega_belirsizlikleri[adim]:>15.5f}"
    )


# ==========================================
# 6. GRAFİKLER
# ==========================================

fig, axes = plt.subplots(2, 1, figsize=(12, 9))


# Gerçek ve tahmin edilen açısal hız

axes[0].plot(
    zaman,
    gercek_omega,
    label="Gerçek Açısal Hız",
    linewidth=2
)

axes[0].plot(
    zaman,
    tahmin_omega,
    "--",
    label="CTRV-EKF Tahmini"
)

axes[0].axvline(
    donus_baslangic_adimi * dt,
    linestyle=":",
    label="Dönüş Başlangıcı"
)

axes[0].axvline(
    donus_bitis_adimi * dt,
    linestyle=":",
    label="Dönüş Bitişi"
)

axes[0].set_title("CTRV-EKF Açısal Hız Performansı")
axes[0].set_ylabel("Açısal Hız (rad/s)")
axes[0].grid(True)
axes[0].legend()


# Açısal hız varyansı

axes[1].plot(
    zaman,
    omega_belirsizlikleri,
    label="Açısal Hız Varyansı"
)

axes[1].axvline(
    donus_baslangic_adimi * dt,
    linestyle=":"
)

axes[1].axvline(
    donus_bitis_adimi * dt,
    linestyle=":"
)

axes[1].set_title("CTRV-EKF Açısal Hız Tahmin Belirsizliği")
axes[1].set_xlabel("Zaman (s)")
axes[1].set_ylabel("Varyans")
axes[1].grid(True)
axes[1].legend()


plt.tight_layout()

project_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
results_dir = os.path.join(project_root, "results")
os.makedirs(results_dir, exist_ok=True)

plt.savefig(
    os.path.join(results_dir, "ctrv_analysis.png"),
    dpi=300
)

plt.show()
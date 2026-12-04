import os
import time
import numpy as np
import matplotlib.pyplot as plt

from scipy import stats

from simulation import senaryo_a, senaryo_b, senaryo_c
from sensor import sensor_olcumu
from kalman_constant_velocity import KalmanFilter
from kalman_ctrv import KalmanCTRV

from parameters import (
    sensor_hatasi,
    baslangic_hiz,
    kaybolma_baslangic,
    kaybolma_bitis
)


# ==================================================
# GENEL AYARLAR
# ==================================================

DENEY_SAYISI = 30
RASTGELE_TOHUM = 42

PERFORMANS_ISINMA = 5
PERFORMANS_TEKRAR = 50

PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RESULTS_DIR = os.path.join(PROJECT_ROOT, "results")
os.makedirs(RESULTS_DIR, exist_ok=True)


# ==================================================
# PERFORMANS METRİKLERİ
# ==================================================

def metrik_hesapla(gercek, tahmin):

    hata = np.linalg.norm(
        gercek[:, :2] - tahmin[:, :2],
        axis=1
    )

    return {
        "RMSE": np.sqrt(np.mean(hata ** 2)),
        "MAE": np.mean(hata),
        "Maksimum Hata": np.max(hata)
    }


# ==================================================
# FİLTRELERİ ÇALIŞTIR
# ==================================================

def filtreyi_calistir(kalman, olcumler):

    tahminler = [kalman.x.copy()]

    for i in range(1, len(olcumler)):

        kalman.tahmin_et()

        if not np.isnan(olcumler[i]).any():
            kalman.duzelt(olcumler[i])

        tahminler.append(kalman.x.copy())

    return np.array(tahminler)


def iki_filtreyi_calistir(olcumler):

    # Sabit hızlı Kalman
    sabit = KalmanFilter(olcumler[0])

    sabit.x[2] = baslangic_hiz[0]
    sabit.x[3] = baslangic_hiz[1]

    tahmin_sabit = filtreyi_calistir(
        sabit,
        olcumler
    )

    # CTRV-EKF
    ctrv = KalmanCTRV(olcumler[0])

    tahmin_ctrv = filtreyi_calistir(
        ctrv,
        olcumler
    )

    return tahmin_sabit, tahmin_ctrv


# ==================================================
# TEK FİLTRE İÇİN PERFORMANS ÖLÇÜMÜ
# ==================================================

def filtre_performans_olc(filtre_tipi, olcumler):

    adim_sureleri = []
    toplam_sureler = []

    for tekrar in range(PERFORMANS_ISINMA + PERFORMANS_TEKRAR):

        # Her tekrarda filtre yeniden oluşturulur.
        kalman = filtre_tipi(olcumler[0])

        # Sabit Kalman başlangıç hızı
        if filtre_tipi is KalmanFilter:

            kalman.x[2] = baslangic_hiz[0]
            kalman.x[3] = baslangic_hiz[1]

        tekrar_sureleri = []

        for i in range(1, len(olcumler)):

            baslangic = time.perf_counter_ns()

            kalman.tahmin_et()

            if not np.isnan(olcumler[i]).any():
                kalman.duzelt(olcumler[i])

            bitis = time.perf_counter_ns()

            sure_ms = (bitis - baslangic) / 1_000_000

            tekrar_sureleri.append(sure_ms)

        toplam_ms = np.sum(tekrar_sureleri)

        # Isınma tekrarlarını sonuçlara dahil etme.
        if tekrar >= PERFORMANS_ISINMA:

            adim_sureleri.extend(tekrar_sureleri)
            toplam_sureler.append(toplam_ms)

    adim_sureleri = np.array(adim_sureleri)
    toplam_sureler = np.array(toplam_sureler)

    return {
        "ortalama_ms": np.mean(adim_sureleri),
        "medyan_ms": np.median(adim_sureleri),
        "p95_ms": np.percentile(adim_sureleri, 95),
        "maksimum_ms": np.max(adim_sureleri),
        "toplam_ortalama_ms": np.mean(toplam_sureler)
    }


# ==================================================
# SENARYOLAR
# ==================================================

senaryolar = {
    "Senaryo A - Düz Hareket": senaryo_a(),
    "Senaryo B - Dönüş": senaryo_b(),
    "Senaryo C - Sensör Kaybı": senaryo_c()
}


# ==================================================
# TEK ÖLÇÜM DİZİSİYLE FİLTRE KARŞILAŞTIRMASI
# ==================================================

print("\nFİLTRE KARŞILAŞTIRMA SONUÇLARI")
print("=" * 75)

sonuclar = {}

for isim, gercek in senaryolar.items():

    kaybolma = isim.startswith("Senaryo C")

    olcumler = sensor_olcumu(
        gercek,
        kaybolma=kaybolma
    )

    tahmin_sabit, tahmin_ctrv = iki_filtreyi_calistir(
        olcumler
    )

    metrik_sabit = metrik_hesapla(
        gercek,
        tahmin_sabit
    )

    metrik_ctrv = metrik_hesapla(
        gercek,
        tahmin_ctrv
    )

    sonuclar[isim] = {
        "gercek": gercek,
        "olcumler": olcumler,
        "sabit": tahmin_sabit,
        "ctrv": tahmin_ctrv,
        "metrik_sabit": metrik_sabit,
        "metrik_ctrv": metrik_ctrv
    }

    print(f"\n{isim}")
    print("-" * 75)

    print(
        f"{'Metrik':<22}"
        f"{'Sabit Kalman':>18}"
        f"{'CTRV-EKF':>18}"
    )

    for metrik in ["RMSE", "MAE", "Maksimum Hata"]:

        print(
            f"{metrik:<22}"
            f"{metrik_sabit[metrik]:>18.4f}"
            f"{metrik_ctrv[metrik]:>18.4f}"
        )


# ==================================================
# MONTE CARLO DENEYLERİ
# ==================================================

print("\n\nMONTE CARLO DENEY SONUÇLARI")
print("=" * 90)

monte_carlo_sonuclari = {}

for isim, gercek in senaryolar.items():

    sabit_rmse = []
    ctrv_rmse = []

    sabit_mae = []
    ctrv_mae = []

    for deney in range(DENEY_SAYISI):

        rng = np.random.default_rng(
            RASTGELE_TOHUM + deney
        )

        gercek_konum = gercek[:, :2]

        gurultu = rng.normal(
            0,
            sensor_hatasi,
            size=gercek_konum.shape
        )

        olcumler = gercek_konum + gurultu

        if isim.startswith("Senaryo C"):

            olcumler[
                kaybolma_baslangic:kaybolma_bitis
            ] = np.nan

        tahmin1, tahmin2 = iki_filtreyi_calistir(
            olcumler
        )

        metrik1 = metrik_hesapla(
            gercek,
            tahmin1
        )

        metrik2 = metrik_hesapla(
            gercek,
            tahmin2
        )

        sabit_rmse.append(metrik1["RMSE"])
        ctrv_rmse.append(metrik2["RMSE"])

        sabit_mae.append(metrik1["MAE"])
        ctrv_mae.append(metrik2["MAE"])

    sabit_rmse = np.array(sabit_rmse)
    ctrv_rmse = np.array(ctrv_rmse)

    sabit_mae = np.array(sabit_mae)
    ctrv_mae = np.array(ctrv_mae)

    iyilesme = (
        (np.mean(sabit_rmse) - np.mean(ctrv_rmse))
        / np.mean(sabit_rmse)
    ) * 100

    monte_carlo_sonuclari[isim] = {
        "sabit_rmse": sabit_rmse,
        "ctrv_rmse": ctrv_rmse,
        "sabit_mae": sabit_mae,
        "ctrv_mae": ctrv_mae,
        "iyilesme": iyilesme
    }

    print(f"\n{isim}")
    print("-" * 90)

    print(
        f"{'Metrik':<25}"
        f"{'Sabit Kalman':>18}"
        f"{'CTRV-EKF':>18}"
    )

    print(
        f"{'Ortalama RMSE':<25}"
        f"{np.mean(sabit_rmse):>18.4f}"
        f"{np.mean(ctrv_rmse):>18.4f}"
    )

    print(
        f"{'RMSE Standart Sapma':<25}"
        f"{np.std(sabit_rmse):>18.4f}"
        f"{np.std(ctrv_rmse):>18.4f}"
    )

    print(
        f"{'Ortalama MAE':<25}"
        f"{np.mean(sabit_mae):>18.4f}"
        f"{np.mean(ctrv_mae):>18.4f}"
    )

    print(f"\nRMSE iyileşmesi: %{iyilesme:.2f}")


# ==================================================
# İSTATİSTİKSEL ANLAMLILIK ANALİZİ
# ==================================================

print("\n\nİSTATİSTİKSEL ANLAMLILIK ANALİZİ")
print("=" * 100)

for isim, sonuc in monte_carlo_sonuclari.items():

    sabit = sonuc["sabit_rmse"]
    ctrv = sonuc["ctrv_rmse"]

    fark = sabit - ctrv

    ortalama_fark = np.mean(fark)
    std_fark = np.std(fark, ddof=1)

    shapiro_istatistik, shapiro_p = stats.shapiro(fark)

    t_istatistik, t_p = stats.ttest_rel(
        sabit,
        ctrv
    )

    if np.allclose(fark, 0):

        wilcoxon_istatistik = 0.0
        wilcoxon_p = 1.0

    else:

        wilcoxon_istatistik, wilcoxon_p = stats.wilcoxon(
            sabit,
            ctrv,
            alternative="two-sided"
        )

    n = len(fark)

    standart_hata = std_fark / np.sqrt(n)

    kritik_t = stats.t.ppf(
        0.975,
        df=n - 1
    )

    alt_sinir = ortalama_fark - kritik_t * standart_hata
    ust_sinir = ortalama_fark + kritik_t * standart_hata

    if std_fark > 0:
        cohens_dz = ortalama_fark / std_fark
    else:
        cohens_dz = 0.0

    print(f"\n{isim}")
    print("-" * 100)

    print(f"Ortalama eşleştirilmiş RMSE farkı: {ortalama_fark:.4f} m")
    print(f"Farkların standart sapması:       {std_fark:.4f} m")

    print(
        f"%95 güven aralığı:                "
        f"[{alt_sinir:.4f}, {ust_sinir:.4f}] m"
    )

    print(f"\nShapiro-Wilk p-değeri:             {shapiro_p:.6f}")
    print(f"Eşleştirilmiş t-testi p-değeri:    {t_p:.8f}")
    print(f"Wilcoxon testi p-değeri:           {wilcoxon_p:.8f}")

    print(f"Cohen's dz:                        {cohens_dz:.4f}")

    if shapiro_p >= 0.05:
        print("Normallik: Normal dağılım varsayımı reddedilemedi.")
    else:
        print("Normallik: Normal dağılım varsayımı reddedildi.")

    if t_p < 0.05:
        print("t-testi: İstatistiksel olarak anlamlı fark var.")
    else:
        print("t-testi: İstatistiksel olarak anlamlı fark gösterilemedi.")

    if wilcoxon_p < 0.05:
        print("Wilcoxon: İstatistiksel olarak anlamlı fark var.")
    else:
        print("Wilcoxon: İstatistiksel olarak anlamlı fark gösterilemedi.")


# ==================================================
# HESAPLAMA PERFORMANSI ANALİZİ
# ==================================================

print("\n\nHESAPLAMA PERFORMANSI ANALİZİ")
print("=" * 100)

performans_sonuclari = {}

for isim, gercek in senaryolar.items():

    kaybolma = isim.startswith("Senaryo C")

    olcumler = sensor_olcumu(
        gercek,
        kaybolma=kaybolma
    )

    sabit_performans = filtre_performans_olc(
        KalmanFilter,
        olcumler
    )

    ctrv_performans = filtre_performans_olc(
        KalmanCTRV,
        olcumler
    )

    performans_sonuclari[isim] = {
        "sabit": sabit_performans,
        "ctrv": ctrv_performans
    }

    print(f"\n{isim}")
    print("-" * 100)

    print(
        f"{'Metrik':<30}"
        f"{'Sabit Kalman':>20}"
        f"{'CTRV-EKF':>20}"
    )

    metrikler = [
        ("Ortalama işlem süresi", "ortalama_ms"),
        ("Medyan işlem süresi", "medyan_ms"),
        ("p95 işlem süresi", "p95_ms"),
        ("Maksimum işlem süresi", "maksimum_ms"),
        ("Ortalama toplam süre", "toplam_ortalama_ms")
    ]

    for metrik_adi, anahtar in metrikler:

        print(
            f"{metrik_adi:<30}"
            f"{sabit_performans[anahtar]:>20.6f}"
            f"{ctrv_performans[anahtar]:>20.6f}"
        )

print("\nPerformans ölçüm yöntemi:")
print(f"Isınma tekrarı: {PERFORMANS_ISINMA}")
print(f"Ölçüm tekrarı: {PERFORMANS_TEKRAR}")
print("Zamanlayıcı: time.perf_counter_ns()")
print("Başlangıç ve filtre oluşturma süreleri ölçüme dahil değildir.")


# ==================================================
# YÖRÜNGE KARŞILAŞTIRMA GRAFİĞİ
# ==================================================

fig, axes = plt.subplots(
    1,
    3,
    figsize=(19, 6)
)

for ax, (isim, sonuc) in zip(axes, sonuclar.items()):

    gercek = sonuc["gercek"]
    olcumler = sonuc["olcumler"]

    ax.plot(
        gercek[:, 0],
        gercek[:, 1],
        label="Gerçek Hareket"
    )

    ax.scatter(
        olcumler[:, 0],
        olcumler[:, 1],
        s=8,
        alpha=0.25,
        label="Sensör Ölçümü"
    )

    ax.plot(
        sonuc["sabit"][:, 0],
        sonuc["sabit"][:, 1],
        "--",
        label="Sabit Kalman"
    )

    ax.plot(
        sonuc["ctrv"][:, 0],
        sonuc["ctrv"][:, 1],
        "-.",
        label="CTRV-EKF"
    )

    ax.set_title(isim)
    ax.set_xlabel("X Konumu (m)")
    ax.set_ylabel("Y Konumu (m)")
    ax.grid(True)
    ax.axis("equal")
    ax.legend(fontsize=8)

plt.suptitle("Kalman Filtreleri - Senaryo Karşılaştırması")
plt.tight_layout()

plt.savefig(
    os.path.join(RESULTS_DIR, "filter_scenario_comparison.png"),
    dpi=300
)

plt.close()


# ==================================================
# MONTE CARLO RMSE GRAFİĞİ
# ==================================================

isimler = list(monte_carlo_sonuclari.keys())

sabit_ortalamalar = [
    np.mean(monte_carlo_sonuclari[i]["sabit_rmse"])
    for i in isimler
]

ctrv_ortalamalar = [
    np.mean(monte_carlo_sonuclari[i]["ctrv_rmse"])
    for i in isimler
]

x = np.arange(len(isimler))
genislik = 0.35

fig, ax = plt.subplots(figsize=(10, 6))

ax.bar(
    x - genislik / 2,
    sabit_ortalamalar,
    genislik,
    label="Sabit Kalman"
)

ax.bar(
    x + genislik / 2,
    ctrv_ortalamalar,
    genislik,
    label="CTRV-EKF"
)

ax.set_ylabel("Ortalama RMSE (m)")
ax.set_title("Monte Carlo - Senaryolara Göre RMSE")
ax.set_xticks(x)
ax.set_xticklabels(
    ["Düz Hareket", "Dönüş", "Sensör Kaybı"]
)

ax.grid(axis="y")
ax.legend()

plt.tight_layout()

plt.savefig(
    os.path.join(RESULTS_DIR, "monte_carlo_comparison.png"),
    dpi=300
)

plt.close()


# ==================================================
# MONTE CARLO STANDART SAPMA GRAFİĞİ
# ==================================================

sabit_standart_sapmalar = [
    np.std(monte_carlo_sonuclari[i]["sabit_rmse"])
    for i in isimler
]

ctrv_standart_sapmalar = [
    np.std(monte_carlo_sonuclari[i]["ctrv_rmse"])
    for i in isimler
]

fig, ax = plt.subplots(figsize=(11, 6))

ax.bar(
    x - genislik / 2,
    sabit_ortalamalar,
    genislik,
    yerr=sabit_standart_sapmalar,
    capsize=6,
    label="Sabit Kalman"
)

ax.bar(
    x + genislik / 2,
    ctrv_ortalamalar,
    genislik,
    yerr=ctrv_standart_sapmalar,
    capsize=6,
    label="CTRV-EKF"
)

ax.set_ylabel("Ortalama RMSE (m)")
ax.set_title(
    "Monte Carlo - Ortalama RMSE ve Standart Sapma"
)

ax.set_xticks(x)
ax.set_xticklabels(
    ["Düz Hareket", "Dönüş", "Sensör Kaybı"]
)

ax.set_ylim(0, 6.5)

ax.grid(axis="y")
ax.legend()

plt.tight_layout()

plt.savefig(
    os.path.join(RESULTS_DIR, "monte_carlo_standard_deviation.png"),
    dpi=300
)

plt.close()


# ==================================================
# SONUÇ
# ==================================================

print("\n\nDENEYLER TAMAMLANDI.")
print("Grafikler results klasörüne kaydedildi.")
print("1. filter_scenario_comparison.png")
print("2. monte_carlo_comparison.png")
print("3. monte_carlo_standard_deviation.png")
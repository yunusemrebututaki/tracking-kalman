import matplotlib.pyplot as plt

from simulation import senaryo_a, senaryo_b, senaryo_c


# ==========================================
# 1. ÜÇ SENARYOYU ÜRET
# ==========================================

a = senaryo_a()
b = senaryo_b()
c = senaryo_c()


# ==========================================
# 2. GRAFİKLERİ OLUŞTUR
# ==========================================

fig, axes = plt.subplots(1, 3, figsize=(18, 5))


# Senaryo A - Düz hareket

axes[0].plot(a[:, 0], a[:, 1])
axes[0].set_title("Senaryo A - Düz Hareket")


# Senaryo B - Dönüş hareketi

axes[1].plot(b[:, 0], b[:, 1])
axes[1].set_title("Senaryo B - Dönüş Hareketi")


# Senaryo C - Sensör ölçüm kaybı

axes[2].plot(c[:, 0], c[:, 1])
axes[2].set_title("Senaryo C - Sensör Ölçüm Kaybı")


# ==========================================
# 3. ORTAK GRAFİK AYARLARI
# ==========================================

for ax in axes:
    ax.set_xlabel("X Konumu (m)")
    ax.set_ylabel("Y Konumu (m)")
    ax.grid(True)
    ax.axis("equal")


plt.tight_layout()
plt.show()
import numpy as np

from parametreler import (
    dt,
    adim_sayisi,
    baslangic_konum,
    baslangic_hiz,
    donus_baslangic_adimi,
    donus_bitis_adimi,
    donus_hizi
)


# ==========================================
# SENARYO A: DÜZ HAREKET
# ==========================================

def senaryo_a():

    durumlar = np.zeros((adim_sayisi, 4))

    durumlar[0] = [
        baslangic_konum[0],
        baslangic_konum[1],
        baslangic_hiz[0],
        baslangic_hiz[1]
    ]

    for i in range(1, adim_sayisi):

        onceki = durumlar[i - 1]

        x = onceki[0] + onceki[2] * dt
        y = onceki[1] + onceki[3] * dt

        vx = onceki[2]
        vy = onceki[3]

        durumlar[i] = [x, y, vx, vy]

    return durumlar


# ==========================================
# SENARYO B: DÖNÜŞ YAPAN HEDEF
# ==========================================

def senaryo_b():

    durumlar = np.zeros((adim_sayisi, 4))

    durumlar[0] = [
        baslangic_konum[0],
        baslangic_konum[1],
        baslangic_hiz[0],
        baslangic_hiz[1]
    ]

    for i in range(1, adim_sayisi):

        onceki = durumlar[i - 1]

        vx = onceki[2]
        vy = onceki[3]

        if donus_baslangic_adimi <= i <= donus_bitis_adimi:

            aci = donus_hizi * dt

            yeni_vx = vx * np.cos(aci) - vy * np.sin(aci)
            yeni_vy = vx * np.sin(aci) + vy * np.cos(aci)

            vx = yeni_vx
            vy = yeni_vy

        x = onceki[0] + vx * dt
        y = onceki[1] + vy * dt

        durumlar[i] = [x, y, vx, vy]

    return durumlar


# ==========================================
# SENARYO C: SENSÖR ÖLÇÜM KAYBI
# Gerçek hedef hareketi Senaryo B ile aynıdır.
# Sensör ölçümleri sensor.py içerisinde kaybolur.
# ==========================================

def senaryo_c():

    return senaryo_b()
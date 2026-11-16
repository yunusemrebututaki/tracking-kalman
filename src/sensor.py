import numpy as np

from parametreler import (
    sensor_hatasi,
    kaybolma_baslangic,
    kaybolma_bitis,
    seed
)


# ==========================================
# SENSÖR ÖLÇÜMÜ
# ==========================================

def sensor_olcumu(gercek_durumlar, kaybolma=False):

    # Aynı deneyde aynı rastgele sonuçları üret
    rng = np.random.default_rng(seed)

    # Gerçek konumları al (x ve y)
    gercek_konumlar = gercek_durumlar[:, :2]

    # Sensör hatası ekle
    hatalar = rng.normal(
        loc=0,
        scale=sensor_hatasi,
        size=gercek_konumlar.shape
    )

    olcumler = gercek_konumlar + hatalar

    # Senaryo C için ölçüm kaybı
    if kaybolma:

        olcumler[
            kaybolma_baslangic:kaybolma_bitis
        ] = np.nan

    return olcumler
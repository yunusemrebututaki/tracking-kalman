import numpy as np


# ==========================================
# KONUM HATALARINI HESAPLA
# ==========================================

def konum_hatalari_hesapla(gercek_durumlar, tahminler):

    gercek_konumlar = gercek_durumlar[:, :2]
    tahmin_konumlari = tahminler[:, :2]

    farklar = tahmin_konumlari - gercek_konumlar

    hatalar = np.linalg.norm(farklar, axis=1)

    return hatalar


# ==========================================
# RMSE
# ==========================================

def rmse_hesapla(hatalar):

    return np.sqrt(np.mean(hatalar**2))


# ==========================================
# MAE
# ==========================================

def mae_hesapla(hatalar):

    return np.mean(np.abs(hatalar))


# ==========================================
# MAKSİMUM HATA
# ==========================================

def maksimum_hata_hesapla(hatalar):

    return np.max(hatalar)


# ==========================================
# ORTALAMA HATA
# ==========================================

def ortalama_hata_hesapla(hatalar):

    return np.mean(hatalar)


# ==========================================
# TÜM METRİKLERİ HESAPLA
# ==========================================

def metrikleri_hesapla(gercek_durumlar, tahminler):

    hatalar = konum_hatalari_hesapla(
        gercek_durumlar,
        tahminler
    )

    return {
        "RMSE": rmse_hesapla(hatalar),
        "MAE": mae_hesapla(hatalar),
        "Maksimum Hata": maksimum_hata_hesapla(hatalar),
        "Ortalama Hata": ortalama_hata_hesapla(hatalar)
    }
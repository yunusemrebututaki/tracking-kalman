import numpy as np

# ==========================================
# ZAMAN AYARLARI
# ==========================================

dt = 0.1
adim_sayisi = 200

# ==========================================
# HEDEFİN BAŞLANGIÇ DEĞERLERİ
# ==========================================

baslangic_konum = (0.0, 0.0)
baslangic_hiz = (20.0, 0.0)

# ==========================================
# DÖNÜŞ YAPAN HEDEF (SENARYO B)
# ==========================================

donus_baslangic_adimi = 100
donus_bitis_adimi = 140
donus_hizi = 0.2  # rad/s

# ==========================================
# SENSÖR AYARLARI
# ==========================================

sensor_hatasi = 3.0  # metre (standart sapma)

kaybolma_baslangic = 80
kaybolma_bitis = 100

# ==========================================
# KALMAN FİLTRESİ AYARLARI
# ==========================================

Q_siddeti = 0.5
P_baslangic = 100.0

# ==========================================
# TEKRAR ÜRETİLEBİLİRLİK
# ==========================================

seed = 42
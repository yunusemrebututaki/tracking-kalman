import numpy as np

from simulation import senaryo_a, senaryo_b, senaryo_c
from sensor import sensor_olcumu


# Gerçek hareketleri üret
a = senaryo_a()
b = senaryo_b()
c = senaryo_c()


# Sensör ölçümlerini üret
olcum_a = sensor_olcumu(a)
olcum_b = sensor_olcumu(b)
olcum_c = sensor_olcumu(c, kaybolma=True)


# Sonuçları ekrana yazdır
print("SENARYO A")
print("Gerçek konum:", a[0, :2])
print("Sensör ölçümü:", olcum_a[0])
print()

print("SENARYO B")
print("Gerçek konum:", b[100, :2])
print("Sensör ölçümü:", olcum_b[100])
print()

print("SENARYO C")
print("79. adım:", olcum_c[79])
print("80. adım:", olcum_c[80])
print("90. adım:", olcum_c[90])
print("99. adım:", olcum_c[99])
print("100. adım:", olcum_c[100])
print()

print("KAYIP KONTROLÜ")

kayip_adimlar = np.isnan(olcum_c[:, 0])

print("Toplam kayıp adım:", np.sum(kayip_adimlar))
print("80-99 arası tamamen kayıp mı?:",
      np.all(kayip_adimlar[80:100]))
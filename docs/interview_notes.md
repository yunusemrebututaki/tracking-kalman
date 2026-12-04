# Teknik Mülakat Notları

Bu notlar, projede gerçekten uygulanan yöntemleri ve sonuçları kendi cümlelerimle açıklayabilmek için hazırlandı. Deneyler simülasyon ortamındadır; gerçek araç veya radar donanımında doğrulama yapılmamıştır.

## 1. Kalman filtresi nedir ve nasıl çalışır?

Kalman filtresi, sistemin mevcut durumunu (örneğin konum ve hız) geçmiş tahminler ile sensör ölçümlerini birleştirerek kestiren bir algoritmadır.

İki temel adımı vardır:

1. **Tahmin (prediction):** Önceki durum tahmini hareket modeliyle bir sonraki zamana taşınır. Belirsizlik kovaryansı da model ve süreç gürültüsüne göre güncellenir.
2. **Düzeltme (update/correction):** Yeni sensör ölçümü varsa tahmin ile ölçüm arasındaki fark hesaplanır. Kalman kazancı, ölçüme ne kadar güvenileceğini belirler ve durum tahmini düzeltilir.

Sensör ölçümü yoksa düzeltme adımı atlanır; filtre yalnızca hareket modeline göre tahmin yapmaya devam eder. Projedeki sensör kaybı senaryosu bunu inceler.

## 2. CV modeli ile CTRV modeli arasındaki fark nedir?

- **CV (Constant Velocity):** Hedefin hız bileşenlerinin sabit kaldığını varsayar. Durum vektörü `[x, y, vx, vy]` şeklindedir. Hareket modeli doğrusaldır.
- **CTRV (Constant Turn Rate and Velocity):** Hedefin süratinin ve açısal dönüş hızının sabit olduğu varsayımına dayanır. Durum vektörü `[x, y, v, theta, omega]` şeklindedir. Hedefin yönü zamanla değişebilir; hareket modeli doğrusal değildir.

Düz hareket için CV daha basit ve uygun bir modeldir. Dönüş yapan hedef için CTRV'nin hareket varsayımı daha uygundur.

## 3. CTRV modelinde neden EKF kullanılıyor?

CTRV'nin konum güncellemesi sinüs, kosinüs ve açısal hız içerir. Bu nedenle durum geçişi doğrusal değildir.

Standart doğrusal Kalman filtresi doğrusal durum modeli varsayar. Extended Kalman Filter (EKF), doğrusal olmayan modeli mevcut tahmin çevresinde birinci dereceden yaklaşıklar ve kovaryansı bu yerel doğrusal modele göre taşır.

Bu projede doğrusal olmayan CTRV hareket modeli, EKF tahmin adımında kullanılır.

## 4. Jacobian matrisi ne işe yarar?

Jacobian, doğrusal olmayan hareket fonksiyonunun durum değişkenlerine göre kısmi türevlerinden oluşur.

EKF'de Jacobian, mevcut durum tahmini çevresinde hareket modelinin yerel doğrusal yaklaşımını oluşturur. Tahmin kovaryansı şu yapıyla güncellenir:

`P(k|k-1) = F(k) P(k-1|k-1) F(k)^T + Q`

Burada `F(k)` hareket modelinin Jacobian'ıdır. Böylece durum tahminindeki belirsizliğin doğrusal olmayan model altında nasıl yayıldığı yaklaşık olarak hesaplanır.

## 5. Q ve R matrisleri neyi temsil eder?

- **Q (process-noise covariance):** Hareket modelinin açıklayamadığı ivme veya manevra gibi süreç belirsizliklerini temsil eder. Q büyüdükçe filtre modele daha az, yeni ölçümlere görece daha fazla güvenecek şekilde davranabilir.
- **R (measurement-noise covariance):** Sensör ölçümlerindeki belirsizliği temsil eder. R büyüdükçe filtre ölçümlere daha az ağırlık verir.

Projede konum ölçüm gürültüsünün standart sapması 3 m olarak belirlenmiştir. Bu nedenle iki boyutlu konum ölçümü için `R = 9 I` kullanılır.

## 6. Q matrisini nasıl seçtin?

Q değerleri bu projede deneysel/ampirik olarak seçilmiştir; matematiksel olarak optimum oldukları iddia edilmemektedir.

CV filtresinde süreç gürültüsü, sabit ivmeli beyaz gürültü varsayımına dayalı ayrık kovaryans matrisiyle modellenmiştir ve şiddet parametresi `Q_siddeti = 0.5` kullanılır.

CTRV-EKF'de süreç gürültüsü köşegen bir Q matrisiyle tanımlanmıştır:

`diag([0.01, 0.01, 1.0, 0.1, 0.01])`

Açısal hız bileşeninin Q değeri 0.010'dur. Ek analiz betikleri farklı açısal hız Q değerlerinin sonuçlarını karşılaştırır. Bu analiz bir duyarlılık incelemesidir; kapsamlı bir optimizasyon veya gerçek sistem kalibrasyonu değildir.

## 7. Senaryo A'da CV filtresi neden daha iyi çıktı?

Senaryo A'da hedef düz bir çizgide ve sabit hızla hareket eder. Bu hareket, CV modelinin varsayımıyla doğrudan örtüşür.

CTRV-EKF daha genel bir modeldir ve yön/açısal hız gibi ek durum değişkenlerini tahmin eder. Hedef hiç dönmüyorken bu ek esnekliğe ihtiyaç yoktur. Bu nedenle bu senaryoda daha basit CV modeli daha düşük RMSE üretmiştir.

Bu sonuç CTRV-EKF'nin başarısız olduğu anlamına gelmez; model seçiminin hedef hareketine uygun olması gerektiğini gösterir.

## 8. Dönüş senaryosunda CTRV-EKF neden daha başarılı?

Senaryo B'de hedefin yönü sabit açısal hızla değişir. CV modeli hız bileşenlerinin sabit kalacağını varsaydığından dönüşü doğrudan temsil edemez.

CTRV modeli ise sürat ve açısal dönüş hızını durum vektöründe taşır. Bu nedenle hedefin dönüş hareketine daha uygun bir model sunar ve deneylerde daha düşük ortalama RMSE elde eder.

## 9. Sensör verisi kesildiğinde filtre nasıl davranıyor?

Sensör ölçümü bulunmayan adımlarda düzeltme/update adımı uygulanmaz. Filtre, son durum tahmini ve hareket modeliyle ileri tahmin yapar; kovaryans belirsizliği zamanla büyüyebilir.

Senaryo C'de ölçümler 80–99. adımlarda yoktur. Dönüş 100. adımda başlar. Bu nedenle senaryo, ölçüm kaybı sonrasında yeniden ölçüm alınırken hedefin dönüşe başlamasını da içerir. Sonuçlar tüm senaryonun RMSE değerini kapsar; yalnızca kayıp aralığının hatası değildir.

## 10. Monte Carlo analizi neden yapıldı?

Tek bir rastgele sensör gürültüsü dizisi, filtrelerin performansını değerlendirmek için yeterli olmayabilir. Monte Carlo yaklaşımında aynı senaryo farklı rastgele gürültü tohumlarıyla tekrar çalıştırılır.

Bu projede her senaryo 30 kez çalıştırılır. Ortalama RMSE genel performansı, standart sapma ise deneyden deneye değişkenliği gösterir. Böylece tek bir ölçüm dizisine bağlı kalmadan daha dengeli bir karşılaştırma yapılır.

## 11. İstatistiksel testler neyi gösteriyor?

- **Paired t-test:** Aynı Monte Carlo koşularında elde edilen iki filtre RMSE değerinin eşleştirilmiş farklarının ortalamasını test eder.
- **Wilcoxon signed-rank:** Eşleştirilmiş farkların normal dağıldığı varsayımına ihtiyaç duymayan parametrik olmayan bir alternatiftir.
- **Shapiro-Wilk:** Eşleştirilmiş farkların normal dağılımla uyumunu kontrol eder.
- **95% confidence interval:** Ortalama eşleştirilmiş fark için belirsizlik aralığını verir.
- **Cohen's dz:** Eşleştirilmiş farkın standartlaştırılmış etki büyüklüğünü ifade eder.

README'deki fark `CV RMSE - CTRV RMSE` olarak tanımlanmıştır. Bu nedenle pozitif değer CTRV-EKF lehine, negatif değer CV lehine sonuç anlamına gelir.

Senaryo C'de Shapiro-Wilk normallik varsayımını reddeder. Bu nedenle Wilcoxon sonucu özellikle önemlidir. Projede hem t-testi hem Wilcoxon sonucu şeffaf biçimde raporlanır.

## 12. Projenin sınırlamaları neler?

- Deneyler gerçek araç/radar verisiyle değil, önceden tanımlanmış simülasyon yörüngeleriyle yapılmıştır.
- Başlangıç hızı ve yönü iki filtreye de biliniyor kabul edilmiştir.
- Süreç gürültüsü parametreleri ampirik olarak seçilmiştir.
- Yalnızca üç senaryo değerlendirilmiştir.
- Zaman ölçümleri masaüstü Python ortamına aittir; gömülü donanım performansını temsil etmez.

Bu nedenle sonuçlar gerçek bir hedef takip sisteminin performans garantisi olarak sunulmamalıdır.

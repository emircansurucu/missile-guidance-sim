# Füze Güdüm Simülasyonu

MATLAB'de yazdığım 3B füze-hedef angajman simülasyonu. Üç klasik güdüm yasasını (PN, APN, OGL) gerçekçi seeker, güdüm filtresi ve otopilot modelleriyle birlikte kuruyor. Kaçırma mesafesini istatistiksel olarak değerlendirmek için Monte Carlo ve CEP hesabı da var.

**Referans:** P. Zarchan, *Tactical and Strategic Missile Guidance*, AIAA.
**Birimler:** ft, ft/s, ft/s² (Zarchan konvansiyonu), g = 32.2 ft/s².

## Neden bu proje

Ders kitaplarında güdüm yasaları genelde ideal koşullarda anlatılıyor: kusursuz sensör, sıfır gecikme, gürültüsüz ölçüm. Gerçek sistem öyle çalışmıyor. Seeker ölçümü gürültülü, otopilotun gecikmesi var, aktüatör doyuma gidiyor, hedef de tahmin edilemez şekilde manevra yapıyor.

Bu simülasyonu tam da bu farkı görmek için yazdım. Her angajman baştan sona şu zinciri geçiyor: seeker LOS açısını gürültü ve gimbal limitleriyle ölçüyor, filtre bu gürültülü ölçümden LOS hızını kestiriyor, güdüm yasası bir ivme komutu üretiyor, otopilot bunu gecikme ve doygunlukla uyguluyor. Amaç, her alt sistemin kaçırma mesafesini nasıl etkilediğini görmek ve yasaları gerçekçi koşullarda karşılaştırmak.

## Ne yapıyor

Sabit hızlı bir füze ile manevra yapan bir hedef arasındaki 3B angajmanı modelliyor. Her adımda şu sıra işliyor:

1. **Hedef** sabit hızla ilerliyor, seçilebilir bir manevra yapıyor (dikey çekiş, yatay ya da dikey salınım). Manevra hedefin uçuş açısını değiştirip zamanla değişen bir LOS hızı yaratıyor; füzenin takip etmesi gereken sinyal bu.
2. **Angajman geometrisi** menzil, kapanma hızı, LOS açıları, iki kanaldaki LOS hızları ve kalan süreyi (tgo) hesaplıyor. 3B LOS hızları bağıl konum ile bağıl hızın vektörel çarpımından çıkıp azimut/elevasyon bileşenlerine ayrılıyor.
3. **Seeker** hedefi izleyen fiziksel sensörü modelliyor: birinci derece gimbal gecikmesi, FOV limiti (hedef koniden çıkarsa kilit kaybı) ve LOS açısı üzerinde gürültü.
4. **Güdüm filtresi** gürültülü LOS açısından temiz bir LOS hızı kestirimi çıkarıyor. İki kanallı alpha-beta filtresi olarak kurdum; alpha parametresi gürültü bastırma ile tepki hızı arasındaki dengeyi belirliyor. İsteğe bağlı olarak alpha-beta yerine 3 durumlu Kalman filtresi de var, o ayrıca hedef ivmesini (nT) kestiriyor.
5. **Güdüm yasası** yanal ivme komutunu üretiyor:
   - **PN (Oransal Seyrüsefer):** `a = N' · Vc · λ̇`. Hedef manevrasını hiç kullanmıyor. Basit ve gürbüz ama manevra yapan hedefe karşı angajmanın sonunda yüksek ivme istiyor.
   - **APN (Artırılmış PN):** `a = N' · Vc · λ̇ + (N'/2) · nT`. Hedef manevrasını telafi eden ileri-besleme terimi ekliyor. İvme profilini düzleştirip carpma anındaki tepe ivmeyi azaltıyor. Ek terim sadece manevra yönünde (pullup için elevasyon kanalında) uygulanıyor.
   - **OGL (Optimal Güdüm Yasası):** İvme karesinin integralini (toplam enerji) sıfır kaçırma kısıtı altında minimize etmekten çıkıyor. Sonuç `a = 3 · ZEM / tgo²`; ZEM, hiçbir düzeltme yapılmazsa oluşacak kaçırma mesafesi. N'=3 ile OGL, N'=3'lük APN'e denk düşüyor.
6. **Füze dinamiği** komut ivmeye birinci derece otopilot gecikmesi koyuyor, sonra toplam ivmeyi yapısal g limitiyle sınırlıyor. İdeal simülasyonda güdüm komutu carpma anına doğru çok büyüyor; doygunluk bunu gerçekçi tutuyor.
7. **Füze kinematiği** yönelim açılarını ve konumu gerçekleşen ivmeye göre güncelliyor. Kapanma hızı negatife dönünce döngü bitiyor; o andaki menzil kaçırma mesafesi oluyor.

## Dosya yapısı

```
missile_guidance_sim/
├── main.m                   Tüm analiz senaryolarını çalıştırır
├── sim_engine.m             Tek angajmanın ana döngüsü
├── target_update.m          Hedef dinamiği (sabit hız + manevra)
├── engagement_geometry.m    3B bağıl büyüklükler (R, Vc, LOS açı/hız, tgo)
├── seeker_model.m           Gimbal gecikmesi, FOV, gürültü
├── guidance_filter.m        Alpha-beta filtresi (azimut + elevasyon)
├── kalman_guidance_filter.m 3 durumlu Kalman (y, ẏ, nT)
├── guidance_law.m           PN / APN / OGL
├── missile_dynamics.m       Otopilot gecikmesi + ivme doygunluğu
├── missile_update.m         Füze kinematik ilerletme
├── monte_carlo_run.m        Parametre rastgeleleyerek Monte Carlo
├── plot_results.m           Standart analiz grafikleri
└── README.md
```

Her modül girdisi/çıktısı belli, bağımsız bir fonksiyon. Böylece bir bileşeni değiştirmek (mesela alpha-beta yerine Kalman koymak) ya da yeni bir yasa eklemek gerisine dokunmadan olabiliyor.

## main.m'deki analiz bölümleri

**Bölüm 1 - Yasa karşılaştırması:** PN, APN ve OGL'yi aynı senaryoda (3g hedef manevrası, -20° yönelme hatası) çalıştırıp yörünge, ivme profili ve menzil grafiklerini yan yana koyuyor. Her yasanın ivme çabasını angajman boyunca nasıl dağıttığını gösteriyor.

**Bölüm 2 - Seeker gürültüsü:** APN ile üç durum: ideal seeker (gürültüsüz), orta filtreli gürültülü seeker (alpha=0.5) ve agresif filtreli gürültülü seeker (alpha=0.9). Agresif filtre gürültünün daha çoğunu ivme komutuna geçiriyor; orta filtre daha temiz komut veriyor ama biraz daha gecikmeli.

**Bölüm 3 - Otopilot gecikmesi:** Gürültüyü kapatıp otopilot zaman sabitini 0, 0.1, 0.3 ve 0.5 s ile tarıyor. Böylece sadece aktüasyon gecikmesinin ivme profiline ve kaçırmaya etkisi izole oluyor.

**Bölüm 4 - Monte Carlo:** Yasa başına 200 rastgele angajman. Yönelme hatası Gauss, hedef manevrası düzgün dağılım, otopilot zaman sabiti küçük bir tolerans bandıyla rastgeleleniyor. APN ve OGL için nT kestirimi gerçek değeri takip ediyor (iyi tasarlanmış bir kestirici varsayımı). Çıktı: histogram, boxplot ve her yasa için CEP.

**Bölüm 5 - 3B görselleştirme:** Azimut ve elevasyonda yönelme hatası olan, 5g dikey çekiş yapan hedefe karşı tek bir APN angajmanı. 3B yörünge, 2B izdüşüm, menzil, komut/gerçekleşen ivme ve LOS hızı grafikleri.

**Bölüm 6 - Kalman vs Alpha-Beta:** Aynı APN angajmanında iki filtre. Alpha-beta nT'yi dışarıdan (bilinen) alıyor, Kalman ise nT'yi kendisi kestiriyor. Kalman'ın hedef ivmesini zamanla nasıl öğrendiğini gösteren nT kestirim grafiği var.

**Bölüm 7 - Parazitik etkiler:** Radome kırılma hatası ve glint gürültüsünün ivmeye etkisi. Temiz durum, sadece radome, sadece glint ve ikisi birlikte karşılaştırılıyor. İkisi de varsayılan olarak kapalı; bu bölümde açılıyor.

## Nasıl çalıştırılır

MATLAB'i aç, `missile_guidance_sim` klasörüne gel ve `main.m`'i çalıştır. Yedi bölüm sırayla çalışıp bir dizi figür üretiyor. Monte Carlo bölümü makineye göre yaklaşık yarım-bir dakika sürüyor. Tüm parametreler `main.m` başındaki `cfg` yapısında.

## Varsayılan konfigürasyon

Geometri Zarchan'ın örneklerine yakın: füze orijinde 3000 ft/s, hedef 40000 ft ileride, füzeye doğru 1000 ft/s ile kafa kafaya geliyor. Füzenin yapısal ivme limiti 30g, otopilot zaman sabiti 0.2 s. Seeker 30° yarı açılı FOV, 0.1 s gimbal zaman sabiti ve 1 mrad RMS ölçüm gürültüsüyle çalışıyor. Alpha-beta filtresi 100 Hz'de örnekliyor; alpha=0.5, beta ise optimal bağıntıdan (beta = alpha²/(2-alpha)) geliyor. Navigasyon oranı PN ve APN için N'=4; OGL kendi doğal N'=3'ünü kullanıyor.

Monte Carlo'da yönelme hatası ortalaması -20°, std 5° Gauss; hedef manevrası 3g etrafında ±2g düzgün dağılım; otopilot zaman sabiti üretim toleransını modellemek için ±0.05 s değişiyor. Varsayılan yasa başına 200 koşu.

## Bağımlılıklar

MATLAB (temel kurulum yeterli, ek toolbox gerekmiyor).

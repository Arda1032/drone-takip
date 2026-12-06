# Normal Görev

https://github.com/user-attachments/assets/ec5880ef-1a4a-40d4-9c20-38cf84c557b5

### Terminal Çıktısı

```text
arda@arda-Lenovo-ThinkBook-16p-Gen-4:~/Kuasar/gorev6$ cd ~/Kuasar/gorev6 && python3 main.py
[BAGLANTI] True | iki istemci heartbeat ve taze telemetri ile doğrulandı
[KAMERA] True | ilk geçerli kare alındı (gz.transport13 + gz.msgs10)
[PENCERE] True | CANLI_PENCERE_ACILDI
[KAYIT] True | gorev_kaydi.csv açıldı
[HEDEF] True | ALT_SUREC_HAZIR(hedef_gercek.csv) | senaryo=normal (tetik bekliyor)
[KALKIS] True | IRTIFA_DOGRULANDI(14.510000228881836 m)
[GIMBAL] True | KABUL
[ADIM 0] TARAMA h=15.21 yatay=- | TARAMA_WP(0) mesafe=10.0m vn=2.0 ve=0.0 vd=0.105
[ADIM 40] TARAMA h=15.09 yatay=- | TARAMA_WP(0) mesafe=8.575m vn=2.0 ve=0.0 vd=0.045
[ADIM 80] TARAMA h=15.03 yatay=- | TARAMA_WP(0) mesafe=5.135m vn=2.0 ve=0.0 vd=0.015
[ADIM 120] TARAMA h=15.01 yatay=- | TARAMA_WP(0) mesafe=1.729m vn=1.037 ve=0.0 vd=0.005
[TARAMA] TARAMA_WP_TAMAM(0)
[ADIM 160] TARAMA h=15.0 yatay=- | TARAMA_WP(1) mesafe=15.014m vn=-1.21 ve=1.592 vd=0.0
[ADIM 200] TARAMA h=15.01 yatay=- | TARAMA_WP(1) mesafe=11.779m vn=-1.198 ve=1.601 vd=0.005
[ADIM 240] TARAMA h=15.0 yatay=- | TARAMA_WP(1) mesafe=8.456m vn=-1.195 ve=1.604 vd=0.0
[ADIM 280] TARAMA h=15.0 yatay=- | TARAMA_WP(1) mesafe=4.9m vn=-1.195 ve=1.604 vd=0.0
[ADIM 320] TARAMA h=15.0 yatay=- | TARAMA_WP(1) mesafe=1.921m vn=-0.695 ve=0.92 vd=0.0
[TARAMA] TARAMA_WP_TAMAM(1)
[TETIK] Platform hareketi başlatıldı (TARAMA, TETIK_OLUSTURULDU: hedef_tetik.flag)
[ADIM 360] TARAMA h=14.99 yatay=- | TARAMA_WP(2) mesafe=22.913m vn=-2.0 ve=0.037 vd=-0.005
[ADIM 400] TARAMA h=15.0 yatay=- | TARAMA_WP(2) mesafe=19.393m vn=-2.0 ve=0.029 vd=0.0
[ADIM 440] TARAMA h=15.0 yatay=- | TARAMA_WP(2) mesafe=15.942m vn=-2.0 ve=0.026 vd=0.0
[DEBUG-YUKSEK] True | DEBUG_KAYDEDILDI: debug_tespit_yuksek.png
[DURUM] TARAMA -> TAKIP (HEDEF_TARAMADA_BULUNDU(3 kare))
[ADIM 480] TAKIP h=15.0 yatay=14.555 | TAKIP hedef_hiz=0.458 vn=-2.186 ve=0.252 vd=0.0
[ADIM 520] TAKIP h=15.0 yatay=11.029 | TAKIP hedef_hiz=0.917 vn=-2.041 ve=0.822 vd=0.0
[ADIM 560] TAKIP h=15.0 yatay=7.911 | TAKIP hedef_hiz=1.042 vn=-1.844 ve=1.199 vd=0.0
[ADIM 600] TAKIP h=15.0 yatay=4.895 | TAKIP hedef_hiz=0.834 vn=-1.511 ve=1.599 vd=0.0
[ADIM 640] TAKIP h=15.0 yatay=2.462 | TAKIP hedef_hiz=1.022 vn=-0.936 ve=1.887 vd=0.0
[ADIM 680] TAKIP h=14.27 yatay=0.876 | ALCALIYOR hedef_hiz=1.024 vn=-0.203 ve=1.412 vd=1.0
[ADIM 720] TAKIP h=12.47 yatay=0.454 | ALCALIYOR hedef_hiz=1.203 vn=-0.026 ve=1.429 vd=1.0
[ADIM 760] TAKIP h=10.97 yatay=0.431 | ALCALIYOR hedef_hiz=1.089 vn=0.165 ve=1.288 vd=1.0
[ADIM 800] TAKIP h=9.23 yatay=0.46 | ALCALIYOR hedef_hiz=0.986 vn=0.502 ve=1.094 vd=1.0
[ADIM 840] TAKIP h=7.48 yatay=0.435 | ALCALIYOR hedef_hiz=1.123 vn=0.734 ve=1.103 vd=1.0
[ADIM 880] TAKIP h=5.98 yatay=0.405 | ALCALIYOR hedef_hiz=0.765 vn=0.731 ve=0.611 vd=1.0
[ADIM 920] TAKIP h=4.25 yatay=0.504 | ALCALIYOR hedef_hiz=1.02 vn=1.064 ve=0.674 vd=0.625
[ADIM 960] TAKIP h=3.4 yatay=0.472 | ALCALIYOR hedef_hiz=1.069 vn=1.211 ve=0.451 vd=0.2
[DEBUG-ALCAK] True | DEBUG_KAYDEDILDI: debug_tespit_alcak.png
[ADIM 1000] TAKIP h=3.16 yatay=0.405 | TAKIP hedef_hiz=0.748 vn=0.927 ve=0.107 vd=0.08
[ADIM 1040] TAKIP h=3.05 yatay=0.308 | TAKIP hedef_hiz=0.616 vn=0.744 ve=-0.043 vd=0.025
[ADIM 1080] TAKIP h=3.02 yatay=0.39 | DURMA_BIRIKIYOR(0.25 sn) vn=-0.151 ve=-0.03 vd=0.01
[ADIM 1120] TAKIP h=3.0 yatay=0.234 | DURMA_BIRIKIYOR(2.25 sn) vn=-0.116 ve=0.024 vd=0.0
[DURUM] TAKIP -> SON_ORTALAMA (PLATFORM_DURDU(cipa=-15.966,34.994))
[ADIM 1160] SON_ORTALAMA h=2.71 yatay=0.081 | SON_ORTALAMA(h=2.71, v=0.087) vn=-0.04 ve=-0.006 vd=0.355
[ADIM 1200] SON_ORTALAMA h=2.22 yatay=0.039 | SON_ORTALAMA(h=2.22, v=0.002) vn=0.0 ve=0.0 vd=0.11
[DEBUG-SON-ALCAK] True | DEBUG_KAYDEDILDI: debug_tespit_son_alcak.png
[DURUM] SON_ORTALAMA -> INIS (INIS_KRITERLERI_ONAYLANDI)
[INIS-ONAY] GORSEL DOGRULAMALI - KOR INIS DEGIL (yatay hata <= tolerans, irtifa bandında, drone hızı düşük; kesintisiz onay süresi doldu)
[GOREV] True | INIS KRITERLERI ONAYLANDI
  Ortalama komut Hz          : 20.0
  Durum geçişleri            :
    t=15981.919 TARAMA -> TAKIP (HEDEF_TARAMADA_BULUNDU(3 kare))
    t=16015.619 TAKIP -> SON_ORTALAMA (PLATFORM_DURDU(cipa=-15.966,34.994))
    t=16020.969 SON_ORTALAMA -> INIS (INIS_KRITERLERI_ONAYLANDI)
  Alçakta ort/maks yatay hata: 0.267 / 0.561 m
  Tespit adımı / üçgen ret   : 784 / 528
  Minimum irtifa             : 2.09 m
  Süre (sn) / adım           : 61.658 / 1234
[INIS] True | DISARM + IRTIFA DOGRULANDI
[DISARM-MESAFE] son görsel hedef ölçümüne yatay mesafe: 0.024 m
[DISARM-MESAFE] durma çıpasına yatay mesafe: 0.019 m
  Son iniş NED (x, y)        : (-15.985, 34.996) m
  Son irtifa                 : 0.21 m
  İniş süresi                : 9.504 sn
[KAYIT-INIS] True | YAZILDI
[HEDEF KAPAT] True | ALT_SUREC_ZATEN_BITMIS
[TETIK TEMIZLE] True | TEMIZ(hedef_tetik.flag)
[PENCERE KAPAT] True | CANLI_PENCERE_KAPATILDI
[KAYIT KAPAT] True | KAYIT_KAPATILDI(1235 satır)
[KAMERA KAPAT] True | KAMERA_KAPATILDI
[KAPAT] True | BAGLANTILAR_KAPATILDI
GÖREV SONUCU: BAŞARILI
```

### Analiz

```text
=============================
AŞAMA 5 - GÖREV ANALİZ RAPORU
=============================
Toplam süre / adım          : 87.155 sn / 1234
Ortalama komut Hz           : 20.005 (min 10.0)
Tespit oranı / üçgen ret    : %63.533 / 528.0
Eşleşmeyen / telemetri yok  : 0 / 0
Durum geçişleri:
  t=37.583 TARAMA -> TAKIP
  t=71.283 TAKIP -> SON_ORTALAMA
  t=76.633 SON_ORTALAMA -> INIS
Durum süreleri (sn):
  TARAMA: 22.6
  TAKIP: 33.7
  SON_ORTALAMA: 5.35
Alçak irtifa takip (adım 160, eşleşen 160):
  Yer-gerçeği ort/RMS/maks    : 0.469 / 0.499 / 0.802 m
  Kamera ort/maks             : 0.398 / 0.561 m
  Kestirici hız hatası ort    : 0.113 m/s
Kamera vs gerçek fark ort   : 0.17 m
İNİŞ: dx=0.015 dy=0.004 m (platform çerçevesi), merkez hatası=0.015 m, son irtifa=0.21 m
  platform_icinde=True, hata<=eşik(0.5)=True
Kriterler:
  hz_yeterli: True
  inis_disarm_mevcut: True
  platform_icinde: True
  inis_hatasi_esik_altinda: True
  alcak_takip_metrigi_var: True
  grafikler_yazildi: True
  ozet_json_yazildi: True
ANALİZ SONUCU: BAŞARILI
```

---

# Kaçış Senaryosu

https://github.com/user-attachments/assets/02b2e9a2-594c-4d16-9c44-edfc65ab3c08

### Terminal Çıktısı

```text
arda@arda-Lenovo-ThinkBook-16p-Gen-4:~/Kuasar/gorev6$ python3 main.py --senaryo kayip
[BAGLANTI] True | iki istemci heartbeat ve taze telemetri ile doğrulandı
[KAMERA] True | ilk geçerli kare alındı (gz.transport13 + gz.msgs10)
[PENCERE] True | CANLI_PENCERE_ACILDI
[KAYIT] True | gorev_kaydi.csv açıldı
[HEDEF] True | ALT_SUREC_HAZIR(hedef_gercek.csv) | senaryo=kayip (tetik bekliyor)
[KALKIS] True | IRTIFA_DOGRULANDI(14.729999542236328 m)
[GIMBAL] True | KABUL
[ADIM 0] TARAMA h=15.2 yatay=- | TARAMA_WP(0) mesafe=10.011m vn=2.0 ve=0.0 vd=0.1
[ADIM 40] TARAMA h=15.07 yatay=- | TARAMA_WP(0) mesafe=8.219m vn=2.0 ve=0.0 vd=0.035
[ADIM 80] TARAMA h=15.02 yatay=- | TARAMA_WP(0) mesafe=4.813m vn=2.0 ve=0.004 vd=0.01
[ADIM 120] TARAMA h=15.01 yatay=- | TARAMA_WP(0) mesafe=1.885m vn=1.131 ve=0.0 vd=0.005
[TARAMA] TARAMA_WP_TAMAM(0)
[ADIM 160] TARAMA h=14.99 yatay=- | TARAMA_WP(1) mesafe=14.745m vn=-1.196 ve=1.603 vd=-0.005
[ADIM 200] TARAMA h=15.01 yatay=- | TARAMA_WP(1) mesafe=11.391m vn=-1.202 ve=1.598 vd=0.005
[ADIM 240] TARAMA h=15.0 yatay=- | TARAMA_WP(1) mesafe=7.522m vn=-1.187 ve=1.61 vd=0.0
[ADIM 280] TARAMA h=15.0 yatay=- | TARAMA_WP(1) mesafe=4.499m vn=-1.198 ve=1.602 vd=0.0
[TARAMA] TARAMA_WP_TAMAM(1)
[TETIK] Platform hareketi başlatıldı (TARAMA, TETIK_OLUSTURULDU: hedef_tetik.flag)
[ADIM 320] TARAMA h=15.01 yatay=- | TARAMA_WP(2) mesafe=24.719m vn=-1.999 ve=0.076 vd=0.005
[ADIM 360] TARAMA h=14.99 yatay=- | TARAMA_WP(2) mesafe=22.355m vn=-2.0 ve=0.031 vd=-0.005
[ADIM 400] TARAMA h=15.0 yatay=- | TARAMA_WP(2) mesafe=18.869m vn=-2.0 ve=0.019 vd=0.0
[ADIM 440] TARAMA h=15.0 yatay=- | TARAMA_WP(2) mesafe=15.407m vn=-2.0 ve=0.019 vd=0.0
[DEBUG-YUKSEK] True | DEBUG_KAYDEDILDI: debug_tespit_yuksek.png
[DURUM] TARAMA -> TAKIP (HEDEF_TARAMADA_BULUNDU(3 kare))
[ADIM 480] TAKIP h=15.0 yatay=13.679 | TAKIP hedef_hiz=0.937 vn=-2.147 ve=0.479 vd=0.0
[ADIM 520] TAKIP h=15.0 yatay=10.291 | TAKIP hedef_hiz=1.098 vn=-2.02 ve=0.872 vd=0.0
[ADIM 560] TAKIP h=15.0 yatay=7.207 | TAKIP hedef_hiz=0.776 vn=-1.84 ve=1.207 vd=0.0
[ADIM 600] TAKIP h=15.0 yatay=4.434 | TAKIP hedef_hiz=0.804 vn=-1.439 ve=1.664 vd=0.0
[ADIM 640] TAKIP h=15.0 yatay=2.084 | ALCALIYOR hedef_hiz=1.081 vn=-0.745 ve=1.841 vd=1.0
[ADIM 680] TAKIP h=13.94 yatay=0.756 | ALCALIYOR hedef_hiz=1.093 vn=-0.029 ve=1.441 vd=1.0
[ADIM 720] TAKIP h=12.15 yatay=0.093 | ALCALIYOR hedef_hiz=0.414 vn=0.05 ve=0.411 vd=1.0
[ADIM 760] TAKIP h=10.41 yatay=0.016 | ALCALIYOR hedef_hiz=1.021 vn=-0.154 ve=1.009 vd=1.0
[ADIM 800] TAKIP h=8.66 yatay=0.293 | ALCALIYOR hedef_hiz=1.565 vn=-0.076 ve=1.709 vd=1.0
[ADIM 840] TAKIP h=6.91 yatay=0.528 | ALCALIYOR hedef_hiz=1.184 vn=0.032 ve=1.447 vd=1.0
[ADIM 880] TAKIP h=5.41 yatay=0.457 | ALCALIYOR hedef_hiz=0.892 vn=-0.013 ve=1.121 vd=1.0
[ADIM 920] TAKIP h=4.38 yatay=3.425 | TAKIP hedef_hiz=2.404 vn=0.002 ve=2.2 vd=0.0
[DURUM] TAKIP -> KAYIP_KURTARMA (HEDEF_YOK)
[ADIM 960] KAYIP_KURTARMA h=4.42 yatay=- | KISA_KAYIP_FREN(0.95 sn) vn=0.0 ve=0.0 vd=0.0
[ADIM 1000] KAYIP_KURTARMA h=5.25 yatay=- | ARAMA_YUKSELIYOR(2.95 sn) vn=0.0 ve=0.0 vd=-1.0
[ADIM 1040] KAYIP_KURTARMA h=7.05 yatay=- | ARAMA_YUKSELIYOR(4.95 sn) vn=0.0 ve=0.0 vd=-1.0
[ADIM 1080] KAYIP_KURTARMA h=8.8 yatay=- | ARAMA_YUKSELIYOR(6.95 sn) vn=0.0 ve=0.0 vd=-1.0
[ADIM 1120] KAYIP_KURTARMA h=10.55 yatay=- | ARAMA_YUKSELIYOR(8.95 sn) vn=0.0 ve=0.0 vd=-1.0
[ADIM 1160] KAYIP_KURTARMA h=12.3 yatay=- | ARAMA_YUKSELIYOR(10.95 sn) vn=0.0 ve=0.0 vd=-1.0
[ADIM 1200] KAYIP_KURTARMA h=14.05 yatay=- | ARAMA_YUKSELIYOR(12.95 sn) vn=0.0 ve=0.0 vd=-1.0
[ADIM 1240] KAYIP_KURTARMA h=15.67 yatay=- | ARAMA_TAVANDA_BEKLE(14.95 sn) vn=0.0 ve=0.0 vd=0.0
[KOR-INIS-ENGELLENDI] Hedef görsel olarak doğrulanamadı (ARAMA_TIMEOUT_HEDEF_BULUNAMADI): kör iniş yapılmayacak, RTL'ye geçiliyor
[GOREV] False | RTL_GEREKLI(ARAMA_TIMEOUT_HEDEF_BULUNAMADI)
[ACIL RTL] True | RTL_TAMAM_DISARM_DOGRULANDI
[HEDEF KAPAT] True | ALT_SUREC_ZATEN_BITMIS
[TETIK TEMIZLE] True | TEMIZ(hedef_tetik.flag)
[PENCERE KAPAT] True | CANLI_PENCERE_KAPATILDI
[KAYIT KAPAT] True | KAYIT_KAPATILDI(1243 satır)
[KAMERA KAPAT] True | KAMERA_KAPATILDI
[KAPAT] True | BAGLANTILAR_KAPATILDI
GÖREV SONUCU: BAŞARISIZ
```

### Analiz

```text
=============================
AŞAMA 5 - GÖREV ANALİZ RAPORU
=============================
Toplam süre / adım          : 77.806 sn / 1243
Ortalama komut Hz           : 20.008 (min 10.0)
Tespit oranı / üçgen ret    : %39.903 / 509.0
Eşleşmeyen / telemetri yok  : 0 / 
https://github.com/user-attachments/assets/e0886e41-c8a5-4185-87fa-ba1cbe755d6f

Durum geçişleri:
  t=38.056 TARAMA -> TAKIP
  t=62.756 TAKIP -> KAYIP_KURTARMA
Durum süreleri (sn):
  TARAMA: 22.35
  TAKIP: 24.7
  KAYIP_KURTARMA: 15.05
Alçak irtifa takip (adım 0, eşleşen 0):
  Yer-gerçeği ort/RMS/maks    : - m
  Kamera ort/maks             : - m
  Kestirici hız hatası ort    : - m/s
Kamera vs gerçek fark ort   : 0.249 m
İNİŞ: doğrulanamadı -> INIS_DISARM_SATIRI_YOK
Kriterler:
  hz_yeterli: True
  inis_disarm_mevcut: False
  platform_icinde: False
  inis_hatasi_esik_altinda: False
  alcak_takip_metrigi_var: False
  grafikler_yazildi: True
  ozet_json_yazildi: True
ANALİZ SONUCU: BAŞARISIZ
``


`

<<<<<<< HEAD

| Senaryo | Takip Ort (m) | Takip Maks (m) | Kayıp (adet) | Kayıp Süre (sn) | İniş Hatası (m) |
| :--- | :---: | :---: | :---: | :---: | :---: |
| `ucus_05` (0.5 m/s) | 0.213 | 0.324 | 3 | 4.850 | 0.032 |
| `ucus_10` (1.0 m/s) | 0.391 | 0.598 | 2 | 3.600 | 0.023 |
| `ucus_anlik_kacis` | 0.376 | 4.752 | 2 | 6.250 | 0.007 |
=======
```
>>>>>>> f0f2d22 (PID tuning, kayip kurtarma duzeltmeleri ve 3 senaryo test sonuclari eklendi)

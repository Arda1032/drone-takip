# Otonom Hareketli Platform Takibi ve İniş (Görev 6)

Gazebo Harmonic ve ArduPilot SITL ortamında çalışan sistem; belirlenen alanı otonom tarayıp kırmızı kare platformu (kırmızı üçgen yanıltıcıyı reddederek) tespit ettikten sonra piksel tabanlı çift eksenli PID (PID_X / PID_Y) + 2D Alpha-Beta hedef hız kestiricisi (ileri besleme) ile MAV_FRAME_BODY_NED hız komutları üretir, kayıp durumunda ölü-hesap + yükselme ile hedefi yeniden yakalar ve platform durduğunda ~1 m irtifaya inip görsel merkezleme (MERKEZ_TOLERANS_PX = 40.0, MERKEZ_SABIT_KARE = 10) doğrulamasıyla inişi tamamlar.

- Durum Akışı: TARAMA -> TAKIP -> KAYIP_KURTARMA -> SON_ORTALAMA -> INIS
- Nihai Kazançlar: PID_X = [0.0045, 0.00002, 0.00004] | PID_Y = [0.010, 0.0001, 0.0004]

---

# PID Kazanç Ayarlama Süreci

Sabit hedefte yapılan 10 denemelik manuel ayarlama adımları kronolojik olarak aşağıdadır:

| Adım | PID_X (Kp, Ki, Kd) | PID_Y (Kp, Ki, Kd) | Gözlem ve Sonuç |
| :---: | :--- | :--- | :--- |
| 1 | [0.0045, 0.0, 0.0004] | [0.0045, 0.000001, 0.0004] | İlk iniş tamamlandı ancak yanal eksende belirgin yalpalama görüldü. |
| 2 | [0.0045, 0.00002, 0.0004] | [0.0045, 0.00001, 0.0004] | Ki artırıldı; integral birikimi kaynaklı sağ-sol salınım arttı. |
| 3 | [0.045, 0.00002, 0.0004] | [0.045, 0.00001, 0.0004] | Kp 10 kat artırıldı; alçak irtifada (1/h piksel kazancı nedeniyle) şiddetli salınım oluştu. |
| 4 | [0.045, 0.0, 0.0004] | [0.045, 0.00001, 0.0004] | PID_X integrali sıfırlandı; yüksek Kp nedeniyle salınım sürdü. |
| 5 | [0.045, 0.00002, 0.00004] | [0.045, 0.00001, 0.0004] | PID_X türevi azaltıldı; yüksek Kp salınımı devam etti. |
| 6 | [0.0045, 0.00002, 0.00004] | [0.045, 0.00001, 0.00004] | PID_X dengeli hale getirildi (0.0045, 2e-5, 4e-5), PID_Y testlerine geçildi. |
| 7 | [0.0045, 0.00002, 0.00004] | [0.0045, 0.0001, 0.00004] | PID_Y düşük Kd ile hedefi hafif geçip yavaş ortaladı. |
| 8 | [0.0045, 0.00002, 0.00004] | [0.045, 0.0001, 0.0004] | PID_Y yüksek Kp + yüksek Kd alçak irtifada ileri-geri salınıma yol açtı. |
| 9 | [0.0045, 0.00002, 0.00004] | [0.035, 0.0001, 0.0004] -> [0.030, 0.0001, 0.0004] | PID_Y Kp kademeli düşürülerek alçak irtifa kararlılığı iyileştirildi. |
| 10 (Nihai) | [0.0045, 0.00002, 0.00004] | [0.010, 0.0001, 0.0004] | Sabit hedefte ve 0.5 m/s hareketli hedefte ilk denemede kararlı takip ve iniş sağlandı. |

### Seçim Gerekçesi

- Yanal eksen (PID_X): Ki değerinin aşırı büyümesi integral birikimi (windup) ile sağ-sol yalpalamaya, Kp değerinin 0.045 seviyesine çıkarılması ise alçak irtifada (1/h ölçek büyümesi) agresif salınıma yol açtığı için orta kazançta (Kp = 0.0045, Ki = 0.00002, Kd = 0.00004) sabitlendi.
- İleri/geri eksen (PID_Y): İkinci sabit hedef inişinden sonra alçalma sırasındaki yavaş tepkiyi düzeltmek için Kd ayarı denendi; çok düşük Kd hedefin aşılmasına, yüksek Kp + Kd ise alçakta ileri-geri kararsızlığa sebep olduğu için Kp = 0.010, Ki = 0.0001, Kd = 0.0004 ile hem sönümlü hem hızlı yaklaşma elde edildi ve 0.5 m/s hareketli platformda doğrulandı.

---

# Normal Görev - 0.5 m/s PID

VIDEO: pid_takip



https://github.com/user-attachments/assets/e0b3cdb1-ccfb-434a-b472-2eab6de1b316



### Terminal Çıktısı

```text
arda@arda-Lenovo-ThinkBook-16p-Gen-4:~/Kuasar/gorev6$ python3 main.py && mkdir -p ucus_05_PID && cp gorev_kaydi.csv hedef_gercek.csv ucus_05_PID/
[KONTROLCU] tip=PID | PID_X=[0.0045, 2e-05, 4e-05] | PID_Y=[0.01, 0.0001, 0.0004] | merkez=40.0 px / 10 kare
[TARAMA-PLAN] 40.0x40.0 m | ortusme=30% | yer_genisligi=35.042 m | serit_araligi=24.529 m | noktalar=[[-2.735, -10.0], [-2.735, 30.0], [-27.265, 30.0], [-27.265, -10.0]]
[BAGLANTI] True | iki istemci heartbeat ve taze telemetri ile doğrulandı
[KAMERA] True | ilk geçerli kare alındı (gz.transport13 + gz.msgs10)
[PENCERE] True | CANLI_PENCERE_ACILDI
[KAYIT] True | gorev_kaydi.csv açıldı
[HEDEF] True | ALT_SUREC_HAZIR(hedef_gercek.csv) | senaryo=normal (tetik bekliyor)
[KALKIS] True | IRTIFA_DOGRULANDI(14.729999542236328 m)
[GIMBAL] True | KABUL
[ADIM 0] TARAMA h=15.22 hata=- | TARAMA_WP(0) mesafe=10.364m ileri=-0.523 sag=-1.93 vd=0.11
[ADIM 40] TARAMA h=15.1 hata=- | TARAMA_WP(0) mesafe=9.231m ileri=0.92 sag=-1.776 vd=0.05
[DEBUG-YUKSEK] True | DEBUG_KAYDEDILDI: debug_tespit_yuksek.png
[ADIM 80] TARAMA h=15.05 hata=- | TARAMA_WP(0) mesafe=6.73m ileri=1.949 sag=0.447 vd=0.025
[ADIM 120] TARAMA h=15.02 hata=- | TARAMA_WP(0) mesafe=4.404m ileri=1.998 sag=0.087 vd=0.01
[TARAMA] TARAMA_WP_TAMAM(0)
[ADIM 160] TARAMA h=15.01 hata=- | TARAMA_WP(1) mesafe=38.552m ileri=-1.96 sag=-0.398 vd=0.005
[ADIM 200] TARAMA h=15.0 hata=- | TARAMA_WP(1) mesafe=39.042m ileri=-1.87 sag=-0.71 vd=0.0
[ADIM 240] TARAMA h=15.0 hata=- | TARAMA_WP(1) mesafe=36.204m ileri=0.661 sag=-1.888 vd=0.0
[ADIM 280] TARAMA h=15.0 hata=- | TARAMA_WP(1) mesafe=33.492m ileri=1.943 sag=0.472 vd=0.0
[ADIM 320] TARAMA h=15.0 hata=- | TARAMA_WP(1) mesafe=31.01m ileri=1.997 sag=0.115 vd=0.0
[ADIM 360] TARAMA h=15.0 hata=- | TARAMA_WP(1) mesafe=28.464m ileri=1.999 sag=0.064 vd=0.0
[ADIM 400] TARAMA h=15.0 hata=- | TARAMA_WP(1) mesafe=25.486m ileri=2.0 sag=0.043 vd=0.0
[ADIM 440] TARAMA h=15.0 hata=- | TARAMA_WP(1) mesafe=22.978m ileri=2.0 sag=0.027 vd=0.0
[ADIM 480] TARAMA h=15.0 hata=- | TARAMA_WP(1) mesafe=20.48m ileri=2.0 sag=0.018 vd=0.0
[ADIM 520] TARAMA h=15.0 hata=- | TARAMA_WP(1) mesafe=17.483m ileri=2.0 sag=0.012 vd=0.0
[ADIM 560] TARAMA h=15.0 hata=- | TARAMA_WP(1) mesafe=14.976m ileri=2.0 sag=0.006 vd=0.0
[ADIM 600] TARAMA h=15.0 hata=- | TARAMA_WP(1) mesafe=11.969m ileri=2.0 sag=0.003 vd=0.0
[ADIM 640] TARAMA h=15.0 hata=- | TARAMA_WP(1) mesafe=9.48m ileri=2.0 sag=-0.002 vd=0.0
[ADIM 680] TARAMA h=15.0 hata=- | TARAMA_WP(1) mesafe=6.483m ileri=2.0 sag=-0.002 vd=0.0
[ADIM 720] TARAMA h=15.0 hata=- | TARAMA_WP(1) mesafe=3.485m ileri=2.0 sag=-0.001 vd=0.0
[TARAMA] TARAMA_WP_TAMAM(1)
[TETIK] Platform hareketi başlatıldı (TARAMA, TETIK_OLUSTURULDU: hedef_tetik.flag)
[ADIM 760] TARAMA h=15.0 hata=- | TARAMA_WP(2) mesafe=24.598m ileri=0.164 sag=1.993 vd=0.0
[ADIM 800] TARAMA h=14.99 hata=- | TARAMA_WP(2) mesafe=23.798m ileri=1.717 sag=1.026 vd=-0.005
[ADIM 840] TARAMA h=15.0 hata=- | TARAMA_WP(2) mesafe=20.784m ileri=1.992 sag=-0.183 vd=0.0
[ADIM 880] TARAMA h=15.0 hata=376.8px | TARAMA_WP(2) mesafe=18.416m ileri=2.0 sag=-0.036 vd=0.0
[DURUM] TARAMA -> TAKIP (HEDEF_TARAMADA_BULUNDU(3 kare))
[DURUM] TAKIP -> KAYIP_KURTARMA (HEDEF_YOK)
[ADIM 920] KAYIP_KURTARMA h=15.0 hata=- | TAHMINI_TAKIP(1.481 sn) ileri=2.2 sag=0.016 vd=0.0
[ADIM 960] KAYIP_KURTARMA h=15.23 hata=- | ARAMA_YUKSELIYOR(3.49 sn, hedef_h=18.0 m) ileri=2.198 sag=-0.1 vd=-1.0
[DURUM] KAYIP_KURTARMA -> TAKIP (HEDEF_YENIDEN_YAKALANDI)
[ADIM 1000] TAKIP h=16.45 hata=213.9px | TAKIP hedef_hiz=0.057 ileri=1.8 sag=-0.11 vd=0.0
[ADIM 1040] TAKIP h=17.08 hata=164.0px | TAKIP hedef_hiz=0.37 ileri=1.408 sag=-0.27 vd=0.0
[ADIM 1080] TAKIP h=17.04 hata=133.7px | TAKIP hedef_hiz=0.456 ileri=1.09 sag=-0.208 vd=0.0
[ADIM 1120] TAKIP h=17.05 hata=108.3px | TAKIP hedef_hiz=0.459 ileri=0.77 sag=-0.121 vd=0.0
[ADIM 1160] TAKIP h=17.05 hata=90.9px | TAKIP hedef_hiz=0.531 ileri=0.689 sag=-0.111 vd=0.0
[ADIM 1200] TAKIP h=17.05 hata=79.6px | TAKIP hedef_hiz=0.522 ileri=0.547 sag=-0.036 vd=0.0
[ADIM 1240] TAKIP h=17.05 hata=70.1px | TAKIP hedef_hiz=0.525 ileri=0.484 sag=-0.021 vd=0.0
[ADIM 1280] TAKIP h=17.05 hata=61.5px | TAKIP hedef_hiz=0.532 ileri=0.498 sag=-0.034 vd=0.0
[ADIM 1320] TAKIP h=17.05 hata=54.0px | TAKIP hedef_hiz=0.493 ileri=0.444 sag=-0.079 vd=0.0
[ADIM 1360] TAKIP h=17.05 hata=47.3px | TAKIP hedef_hiz=0.498 ileri=0.471 sag=-0.105 vd=0.0
[ADIM 1400] TAKIP h=17.05 hata=41.3px | TAKIP hedef_hiz=0.49 ileri=0.487 sag=-0.112 vd=0.0
[ADIM 1440] TAKIP h=16.79 hata=34.8px | ALCALIYOR hedef_hiz=0.473 ileri=0.423 sag=-0.059 vd=0.5
[ADIM 1480] TAKIP h=16.14 hata=31.7px | ALCALIYOR hedef_hiz=0.499 ileri=0.513 sag=-0.019 vd=0.5
[ADIM 1520] TAKIP h=15.52 hata=27.6px | ALCALIYOR hedef_hiz=0.513 ileri=0.541 sag=0.017 vd=0.5
[ADIM 1560] TAKIP h=14.77 hata=23.9px | ALCALIYOR hedef_hiz=0.532 ileri=0.579 sag=-0.043 vd=0.5
[ADIM 1600] TAKIP h=14.14 hata=20.5px | ALCALIYOR hedef_hiz=0.499 ileri=0.565 sag=-0.007 vd=0.5
[ADIM 1640] TAKIP h=13.4 hata=16.0px | ALCALIYOR hedef_hiz=0.48 ileri=0.548 sag=-0.032 vd=0.5
[ADIM 1680] TAKIP h=12.65 hata=12.1px | ALCALIYOR hedef_hiz=0.478 ileri=0.56 sag=-0.021 vd=0.5
[ADIM 1720] TAKIP h=12.02 hata=8.4px | ALCALIYOR hedef_hiz=0.52 ileri=0.623 sag=-0.035 vd=0.5
[ADIM 1760] TAKIP h=11.27 hata=5.2px | ALCALIYOR hedef_hiz=0.492 ileri=0.604 sag=-0.018 vd=0.5
[ADIM 1800] TAKIP h=10.64 hata=6.5px | ALCALIYOR hedef_hiz=0.517 ileri=0.679 sag=-0.022 vd=0.5
[ADIM 1840] TAKIP h=10.02 hata=8.0px | ALCALIYOR hedef_hiz=0.497 ileri=0.677 sag=-0.034 vd=0.5
[ADIM 1880] TAKIP h=9.39 hata=12.2px | ALCALIYOR hedef_hiz=0.501 ileri=0.721 sag=-0.039 vd=0.5
[ADIM 1920] TAKIP h=8.64 hata=12.3px | ALCALIYOR hedef_hiz=0.494 ileri=0.712 sag=-0.028 vd=0.5
[ADIM 1960] TAKIP h=7.89 hata=16.1px | ALCALIYOR hedef_hiz=0.531 ileri=0.783 sag=-0.028 vd=0.5
[ADIM 2000] TAKIP h=7.27 hata=17.6px | ALCALIYOR hedef_hiz=0.457 ileri=0.718 sag=-0.041 vd=0.5
[ADIM 2040] TAKIP h=6.52 hata=20.4px | ALCALIYOR hedef_hiz=0.518 ileri=0.805 sag=-0.033 vd=0.5
[ADIM 2080] TAKIP h=5.9 hata=22.1px | ALCALIYOR hedef_hiz=0.488 ileri=0.789 sag=-0.032 vd=0.5
[ADIM 2120] TAKIP h=5.14 hata=23.9px | ALCALIYOR hedef_hiz=0.487 ileri=0.801 sag=-0.033 vd=0.5
[ADIM 2160] TAKIP h=4.52 hata=27.2px | ALCALIYOR hedef_hiz=0.524 ileri=0.869 sag=-0.039 vd=0.5
[ADIM 2200] TAKIP h=3.9 hata=27.0px | ALCALIYOR hedef_hiz=0.07 ileri=-0.004 sag=-0.051 vd=0.5
[DEBUG-ALCAK] True | DEBUG_KAYDEDILDI: debug_tespit_alcak.png
[ADIM 2240] TAKIP h=3.14 hata=30.2px | TAKIP hedef_hiz=0.035 ileri=-0.08 sag=-0.05 vd=0.0
[ADIM 2280] TAKIP h=2.91 hata=25.5px | DURMA_BIRIKIYOR(2.005 sn) ileri=-0.085 sag=-0.043 vd=0.0
[DURUM] TAKIP -> SON_ORTALAMA (PLATFORM_DURDU(cipa=-16.011,34.969))
[ADIM 2320] SON_ORTALAMA h=2.64 hata=16.4px | SON_ORTALAMA(h=2.64, kare=11/10, v=0.179) ileri=-0.119 sag=-0.051 vd=0.5
[ADIM 2360] SON_ORTALAMA h=1.99 hata=7.5px | SON_ORTALAMA(h=1.99, kare=25/10, v=0.052) ileri=0.007 sag=-0.034 vd=0.5
[ADIM 2400] SON_ORTALAMA h=1.36 hata=3.7px | SON_ORTALAMA(h=1.36, kare=39/10, v=0.036) ileri=-0.023 sag=-0.015 vd=0.5
[DEBUG-SON-ALCAK] True | DEBUG_KAYDEDILDI: debug_tespit_son_alcak.png
[DURUM] SON_ORTALAMA -> INIS (INIS_KRITERLERI_ONAYLANDI)
[INIS-ONAY] GORSEL DOGRULAMALI - KOR INIS DEGIL (~1 m irtifa, merkezde 10 sabit kare, drone hızı düşük; doğrudan LAND)
[GOREV] True | INIS KRITERLERI ONAYLANDI
  Ortalama komut Hz          : 19.766
  Durum geçişleri            :
    t=8932.821 TARAMA -> TAKIP (HEDEF_TARAMADA_BULUNDU(3 kare))
    t=8933.878 TAKIP -> KAYIP_KURTARMA (HEDEF_YOK)
    t=8938.59 KAYIP_KURTARMA -> TAKIP (HEDEF_YENIDEN_YAKALANDI)
    t=9004.081 TAKIP -> SON_ORTALAMA (PLATFORM_DURDU(cipa=-16.011,34.969))
    t=9010.179 SON_ORTALAMA -> INIS (INIS_KRITERLERI_ONAYLANDI)
  Alçakta ort/maks yatay hata: 0.202 / 0.449 m
  Tespit adımı / üçgen ret   : 1451 / 929
  Minimum irtifa             : 1.11 m
  Süre (sn) / adım           : 121.914 / 2410
[INIS] True | DISARM + IRTIFA DOGRULANDI
[DISARM-MESAFE] son görsel hedef ölçümüne yatay mesafe: 0.02 m
[DISARM-MESAFE] durma çıpasına yatay mesafe: 0.028 m
  Son iniş NED (x, y)        : (-16.019, 34.996) m
  Son irtifa                 : 0.21 m
  İniş süresi                : 14.539 sn
[KAYIT-INIS] True | YAZILDI
[HEDEF KAPAT] True | ALT_SUREC_ZATEN_BITMIS
[TETIK TEMIZLE] True | TEMIZ(hedef_tetik.flag)
[PENCERE KAPAT] True | CANLI_PENCERE_KAPATILDI
[KAYIT KAPAT] True | KAYIT_KAPATILDI(2411 satır)
[KAMERA KAPAT] True | KAMERA_KAPATILDI
[KAPAT] True | BAGLANTILAR_KAPATILDI
GÖREV SONUCU: BAŞARILI
```

### Analiz Raporu

```text
===================
GÖREV ANALİZ RAPORU
===================
Toplam süre / adım          : 169.611 sn / 2410
Ortalama komut Hz           : 19.764 (min 10.0)
Tespit oranı / üçgen ret    : %60.207 / 929.0
Eşleşmeyen / telemetri yok  : 0 / 0
Durum geçişleri:
  t=77.677 TARAMA -> TAKIP
  t=78.734 TAKIP -> KAYIP_KURTARMA
  t=83.446 KAYIP_KURTARMA -> TAKIP
  t=148.937 TAKIP -> SON_ORTALAMA
  t=155.035 SON_ORTALAMA -> INIS
Durum süreleri (sn):
  TARAMA: 44.519
  TAKIP: 66.549
  KAYIP_KURTARMA: 4.711
  SON_ORTALAMA: 6.098
Alçak irtifa takip (adım 49, eşleşen 49):
  Yer-gerçeği ort/RMS/maks    : 0.375 / 0.376 / 0.418 m
  Kamera ort/maks             : 0.393 / 0.449 m
  Piksel hatası ort/maks      : 28.347 / 30.561 px
  Kestirici hız hatası ort    : 0.013 m/s
  Hareketli 3m ort/maks       : - m
Adım yanıtı (ilk TAKIP, d0=27.2 m):
  Yükselme süresi (%10-%90)   : 26.458 sn
  Aşma (overshoot)            : 0.0 m (%0.0)
PID bileşenleri (ort |.| ve maks |.|, m/s):
  PID_X : P=0.124 (maks 1.342) | I=0.019 (maks 0.029) | D=0.000 (maks 0.001)
  PID_Y : P=0.239 (maks 2.279) | I=0.094 (maks 0.130) | D=0.002 (maks 0.011)
Kayıp sayısı / toplam süre  : 1 / 4.711 sn
Kamera vs gerçek fark ort   : 0.137 m
İNİŞ: dx=-0.019 dy=0.004 m (platform çerçevesi), merkez hatası=0.019 m, son irtifa=0.21 m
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

# Normal Görev - 0.5 m/s P

VIDEO: p_takip



https://github.com/user-attachments/assets/e0b63e5b-53cb-4dcd-b9fc-7669fb3309fc



### Terminal Çıktısı

```text
arda@arda-Lenovo-ThinkBook-16p-Gen-4:~/Kuasar/gorev6$ python3 main.py --kontrolcu P && mkdir -p ucus_05_P && cp gorev_kaydi.csv hedef_gercek.csv ucus_05_P/
[KONTROLCU] tip=P | PID_X=[0.0045, 2e-05, 4e-05] | PID_Y=[0.01, 0.0001, 0.0004] | merkez=40.0 px / 10 kare
[TARAMA-PLAN] 40.0x40.0 m | ortusme=30% | yer_genisligi=35.042 m | serit_araligi=24.529 m | noktalar=[[-2.735, -10.0], [-2.735, 30.0], [-27.265, 30.0], [-27.265, -10.0]]
[BAGLANTI] True | iki istemci heartbeat ve taze telemetri ile doğrulandı
[KAMERA] True | ilk geçerli kare alındı (gz.transport13 + gz.msgs10)
[PENCERE] True | CANLI_PENCERE_ACILDI
[KAYIT] True | gorev_kaydi.csv açıldı
[HEDEF] True | ALT_SUREC_HAZIR(hedef_gercek.csv) | senaryo=normal (tetik bekliyor)
[KALKIS] True | IRTIFA_DOGRULANDI(14.710000038146973 m)
[GIMBAL] True | KABUL
[ADIM 0] TARAMA h=15.22 hata=- | TARAMA_WP(0) mesafe=10.373m ileri=-0.525 sag=-1.93 vd=0.11
[ADIM 40] TARAMA h=15.11 hata=- | TARAMA_WP(0) mesafe=9.512m ileri=0.621 sag=-1.901 vd=0.055
[DEBUG-YUKSEK] True | DEBUG_KAYDEDILDI: debug_tespit_yuksek.png
[ADIM 80] TARAMA h=15.05 hata=- | TARAMA_WP(0) mesafe=6.514m ileri=1.937 sag=0.499 vd=0.025
[ADIM 120] TARAMA h=15.02 hata=- | TARAMA_WP(0) mesafe=4.187m ileri=1.999 sag=0.074 vd=0.01
[TARAMA] TARAMA_WP_TAMAM(0)
[ADIM 160] TARAMA h=15.02 hata=- | TARAMA_WP(1) mesafe=38.734m ileri=-1.958 sag=-0.408 vd=0.01
[ADIM 200] TARAMA h=15.0 hata=- | TARAMA_WP(1) mesafe=38.697m ileri=-1.613 sag=-1.182 vd=0.0
[ADIM 240] TARAMA h=15.0 hata=- | TARAMA_WP(1) mesafe=36.267m ileri=0.728 sag=-1.863 vd=0.0
[ADIM 280] TARAMA h=15.0 hata=- | TARAMA_WP(1) mesafe=33.565m ileri=1.949 sag=0.45 vd=0.0
[ADIM 320] TARAMA h=15.0 hata=- | TARAMA_WP(1) mesafe=31.055m ileri=1.997 sag=0.111 vd=0.0
[ADIM 360] TARAMA h=15.0 hata=- | TARAMA_WP(1) mesafe=28.537m ileri=1.999 sag=0.062 vd=0.0
[ADIM 400] TARAMA h=15.0 hata=- | TARAMA_WP(1) mesafe=25.531m ileri=2.0 sag=0.042 vd=0.0
[ADIM 440] TARAMA h=15.0 hata=- | TARAMA_WP(1) mesafe=23.033m ileri=2.0 sag=0.026 vd=0.0
[ADIM 480] TARAMA h=15.0 hata=- | TARAMA_WP(1) mesafe=20.044m ileri=2.0 sag=0.015 vd=0.0
[ADIM 520] TARAMA h=15.0 hata=- | TARAMA_WP(1) mesafe=17.529m ileri=2.0 sag=0.011 vd=0.0
[ADIM 560] TARAMA h=15.0 hata=- | TARAMA_WP(1) mesafe=14.53m ileri=2.0 sag=0.003 vd=0.0
[ADIM 600] TARAMA h=15.0 hata=- | TARAMA_WP(1) mesafe=12.033m ileri=2.0 sag=0.002 vd=0.0
[ADIM 640] TARAMA h=15.0 hata=- | TARAMA_WP(1) mesafe=9.026m ileri=2.0 sag=-0.002 vd=0.0
[ADIM 680] TARAMA h=15.0 hata=- | TARAMA_WP(1) mesafe=6.029m ileri=2.0 sag=0.003 vd=0.0
[ADIM 720] TARAMA h=15.0 hata=- | TARAMA_WP(1) mesafe=3.031m ileri=1.818 sag=-0.006 vd=0.0
[TARAMA] TARAMA_WP_TAMAM(1)
[TETIK] Platform hareketi başlatıldı (TARAMA, TETIK_OLUSTURULDU: hedef_tetik.flag)
[ADIM 760] TARAMA h=15.0 hata=- | TARAMA_WP(2) mesafe=24.576m ileri=0.201 sag=1.99 vd=0.0
[ADIM 800] TARAMA h=15.0 hata=- | TARAMA_WP(2) mesafe=22.802m ileri=2.0 sag=0.003 vd=0.0
[ADIM 840] TARAMA h=15.0 hata=- | TARAMA_WP(2) mesafe=20.328m ileri=1.996 sag=-0.121 vd=0.0
[DURUM] TARAMA -> TAKIP (HEDEF_TARAMADA_BULUNDU(3 kare))
[ADIM 880] TAKIP h=15.0 hata=370.6px | TAKIP hedef_hiz=0.181 ileri=1.78 sag=1.293 vd=0.0
[DURUM] TAKIP -> KAYIP_KURTARMA (HEDEF_YOK)
[ADIM 920] KAYIP_KURTARMA h=15.0 hata=- | TAHMINI_TAKIP(1.915 sn) ileri=2.193 sag=-0.173 vd=0.0
[ADIM 960] KAYIP_KURTARMA h=15.36 hata=- | ARAMA_YUKSELIYOR(3.921 sn, hedef_h=18.0 m) ileri=2.198 sag=-0.082 vd=-1.0
[DURUM] KAYIP_KURTARMA -> TAKIP (HEDEF_YENIDEN_YAKALANDI)
[ADIM 1000] TAKIP h=16.61 hata=201.2px | TAKIP hedef_hiz=0.129 ileri=1.8 sag=-0.119 vd=0.0
[ADIM 1040] TAKIP h=16.96 hata=161.0px | TAKIP hedef_hiz=0.403 ileri=1.258 sag=-0.172 vd=0.0
[ADIM 1080] TAKIP h=16.92 hata=130.2px | TAKIP hedef_hiz=0.524 ileri=1.024 sag=-0.262 vd=0.0
[ADIM 1120] TAKIP h=16.92 hata=108.5px | TAKIP hedef_hiz=0.496 ileri=0.739 sag=-0.136 vd=0.0
[ADIM 1160] TAKIP h=16.93 hata=93.0px | TAKIP hedef_hiz=0.507 ileri=0.525 sag=-0.061 vd=0.0
[ADIM 1200] TAKIP h=16.93 hata=82.1px | TAKIP hedef_hiz=0.484 ileri=0.355 sag=-0.029 vd=0.0
[ADIM 1240] TAKIP h=16.93 hata=73.2px | TAKIP hedef_hiz=0.503 ileri=0.413 sag=-0.052 vd=0.0
[ADIM 1280] TAKIP h=16.92 hata=64.7px | TAKIP hedef_hiz=0.481 ileri=0.395 sag=-0.083 vd=0.0
[ADIM 1320] TAKIP h=16.93 hata=56.6px | TAKIP hedef_hiz=0.507 ileri=0.42 sag=-0.145 vd=0.0
[ADIM 1360] TAKIP h=16.93 hata=50.3px | TAKIP hedef_hiz=0.499 ileri=0.437 sag=-0.16 vd=0.0
[ADIM 1400] TAKIP h=16.93 hata=43.2px | TAKIP hedef_hiz=0.507 ileri=0.422 sag=-0.22 vd=0.0
[ADIM 1440] TAKIP h=16.91 hata=38.0px | ALCALIYOR hedef_hiz=0.467 ileri=0.413 sag=-0.185 vd=0.5
[ADIM 1480] TAKIP h=16.36 hata=34.8px | ALCALIYOR hedef_hiz=0.514 ileri=0.495 sag=-0.092 vd=0.5
[ADIM 1520] TAKIP h=15.72 hata=30.8px | ALCALIYOR hedef_hiz=0.459 ileri=0.41 sag=-0.033 vd=0.5
[ADIM 1560] TAKIP h=14.97 hata=29.0px | ALCALIYOR hedef_hiz=0.506 ileri=0.523 sag=-0.009 vd=0.5
[ADIM 1600] TAKIP h=14.35 hata=25.6px | ALCALIYOR hedef_hiz=0.507 ileri=0.535 sag=-0.02 vd=0.5
[ADIM 1640] TAKIP h=13.72 hata=23.3px | ALCALIYOR hedef_hiz=0.498 ileri=0.538 sag=-0.028 vd=0.5
[ADIM 1680] TAKIP h=12.97 hata=21.1px | ALCALIYOR hedef_hiz=0.495 ileri=0.55 sag=-0.021 vd=0.5
[ADIM 1720] TAKIP h=12.35 hata=19.0px | ALCALIYOR hedef_hiz=0.471 ileri=0.532 sag=-0.027 vd=0.5
[ADIM 1760] TAKIP h=11.6 hata=18.1px | ALCALIYOR hedef_hiz=0.523 ileri=0.615 sag=-0.028 vd=0.5
[ADIM 1800] TAKIP h=10.85 hata=17.5px | ALCALIYOR hedef_hiz=0.515 ileri=0.628 sag=-0.023 vd=0.5
[ADIM 1840] TAKIP h=10.22 hata=17.9px | ALCALIYOR hedef_hiz=0.497 ileri=0.633 sag=-0.023 vd=0.5
[ADIM 1880] TAKIP h=9.47 hata=18.9px | ALCALIYOR hedef_hiz=0.525 ileri=0.685 sag=-0.031 vd=0.5
[ADIM 1920] TAKIP h=8.85 hata=19.6px | ALCALIYOR hedef_hiz=0.495 ileri=0.671 sag=-0.035 vd=0.5
[ADIM 1960] TAKIP h=8.22 hata=22.2px | ALCALIYOR hedef_hiz=0.482 ileri=0.692 sag=-0.034 vd=0.5
[ADIM 2000] TAKIP h=7.47 hata=24.9px | ALCALIYOR hedef_hiz=0.484 ileri=0.727 sag=-0.027 vd=0.5
[ADIM 2040] TAKIP h=6.85 hata=27.7px | ALCALIYOR hedef_hiz=0.513 ileri=0.787 sag=-0.031 vd=0.5
[ADIM 2080] TAKIP h=6.22 hata=29.9px | ALCALIYOR hedef_hiz=0.492 ileri=0.788 sag=-0.042 vd=0.5
[ADIM 2120] TAKIP h=5.47 hata=31.3px | ALCALIYOR hedef_hiz=0.453 ileri=0.765 sag=-0.03 vd=0.5
[ADIM 2160] TAKIP h=4.85 hata=31.5px | ALCALIYOR hedef_hiz=0.512 ileri=0.826 sag=-0.034 vd=0.5
[ADIM 2200] TAKIP h=4.1 hata=8.1px | ALCALIYOR hedef_hiz=0.079 ileri=-0.002 sag=0.008 vd=0.5
[ADIM 2240] TAKIP h=3.47 hata=9.6px | ALCALIYOR hedef_hiz=0.015 ileri=-0.082 sag=-0.004 vd=0.5
[DEBUG-ALCAK] True | DEBUG_KAYDEDILDI: debug_tespit_alcak.png
[ADIM 2280] TAKIP h=2.89 hata=7.9px | DURMA_BIRIKIYOR(1.112 sn) ileri=-0.082 sag=0.012 vd=0.0
[DURUM] TAKIP -> SON_ORTALAMA (PLATFORM_DURDU(cipa=-16.01,34.979))
[ADIM 2320] SON_ORTALAMA h=2.87 hata=1.5px | SON_ORTALAMA(h=2.87, kare=3/10, v=0.05) ileri=-0.014 sag=-0.001 vd=0.5
[ADIM 2360] SON_ORTALAMA h=2.21 hata=1.3px | SON_ORTALAMA(h=2.21, kare=18/10, v=0.004) ileri=0.01 sag=0.003 vd=0.5
[ADIM 2400] SON_ORTALAMA h=1.58 hata=0.7px | SON_ORTALAMA(h=1.58, kare=31/10, v=0.004) ileri=-0.002 sag=0.003 vd=0.5
[DEBUG-SON-ALCAK] True | DEBUG_KAYDEDILDI: debug_tespit_son_alcak.png
[DURUM] SON_ORTALAMA -> INIS (INIS_KRITERLERI_ONAYLANDI)
[INIS-ONAY] GORSEL DOGRULAMALI - KOR INIS DEGIL (~1 m irtifa, merkezde 10 sabit kare, drone hızı düşük; doğrudan LAND)
[GOREV] True | INIS KRITERLERI ONAYLANDI
  Ortalama komut Hz          : 19.783
  Durum geçişleri            :
    t=9156.925 TARAMA -> TAKIP (HEDEF_TARAMADA_BULUNDU(3 kare))
    t=9158.035 TAKIP -> KAYIP_KURTARMA (HEDEF_YOK)
    t=9162.753 KAYIP_KURTARMA -> TAKIP (HEDEF_YENIDEN_YAKALANDI)
    t=9229.515 TAKIP -> SON_ORTALAMA (PLATFORM_DURDU(cipa=-16.01,34.979))
    t=9235.617 SON_ORTALAMA -> INIS (INIS_KRITERLERI_ONAYLANDI)
  Alçakta ort/maks yatay hata: 0.035 / 0.125 m
  Tespit adımı / üçgen ret   : 1480 / 875
  Minimum irtifa             : 1.08 m
  Süre (sn) / adım           : 122.743 / 2429
[INIS] True | DISARM + IRTIFA DOGRULANDI
[DISARM-MESAFE] son görsel hedef ölçümüne yatay mesafe: 0.009 m
[DISARM-MESAFE] durma çıpasına yatay mesafe: 0.021 m
  Son iniş NED (x, y)        : (-15.997, 34.996) m
  Son irtifa                 : 0.21 m
  İniş süresi                : 12.33 sn
[KAYIT-INIS] True | YAZILDI
[HEDEF KAPAT] True | ALT_SUREC_ZATEN_BITMIS
[TETIK TEMIZLE] True | TEMIZ(hedef_tetik.flag)
[PENCERE KAPAT] True | CANLI_PENCERE_KAPATILDI
[KAYIT KAPAT] True | KAYIT_KAPATILDI(2430 satır)
[KAMERA KAPAT] True | KAMERA_KAPATILDI
[KAPAT] True | BAGLANTILAR_KAPATILDI
GÖREV SONUCU: BAŞARILI
```

### Analiz Raporu

```text
===================
GÖREV ANALİZ RAPORU
===================
Toplam süre / adım          : 166.994 sn / 2429
Ortalama komut Hz           : 19.788 (min 10.0)
Tespit oranı / üçgen ret    : %60.93 / 875.0
Eşleşmeyen / telemetri yok  : 0 / 0
Durum geçişleri:
  t=75.958 TARAMA -> TAKIP
  t=77.068 TAKIP -> KAYIP_KURTARMA
  t=81.785 KAYIP_KURTARMA -> TAKIP
  t=148.548 TAKIP -> SON_ORTALAMA
  t=154.65 SON_ORTALAMA -> INIS
Durum süreleri (sn):
  TARAMA: 44.037
  TAKIP: 67.873
  KAYIP_KURTARMA: 4.717
  SON_ORTALAMA: 6.102
Alçak irtifa takip (adım 50, eşleşen 50):
  Yer-gerçeği ort/RMS/maks    : 0.093 / 0.096 / 0.116 m
  Kamera ort/maks             : 0.094 / 0.125 m
  Piksel hatası ort/maks      : 6.875 / 8.629 px
  Kestirici hız hatası ort    : 0.006 m/s
  Hareketli 3m ort/maks       : - m
Adım yanıtı (ilk TAKIP, d0=27.28 m):
  Yükselme süresi (%10-%90)   : 27.373 sn
  Aşma (overshoot)            : 0.0 m (%0.0)
PID bileşenleri (ort |.| ve maks |.|, m/s):
  PID_X : P=0.123 (maks 1.349) | I=0.000 (maks 0.000) | D=0.000 (maks 0.000)
  PID_Y : P=0.268 (maks 2.298) | I=0.000 (maks 0.000) | D=0.000 (maks 0.000)
Kayıp sayısı / toplam süre  : 1 / 4.717 sn
Kamera vs gerçek fark ort   : 0.13 m
İNİŞ: dx=0.003 dy=0.004 m (platform çerçevesi), merkez hatası=0.005 m, son irtifa=0.21 m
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

# Anlık Kaçış Senaryosu

VIDEO: kacis_senaryosu



https://github.com/user-attachments/assets/a3dca7fc-1dc9-46f2-ab0a-495be693f11f



### Terminal Çıktısı

```text
arda@arda-Lenovo-ThinkBook-16p-Gen-4:~/Kuasar/gorev6$ cd ~/Kuasar/gorev6 && python3 main.py --senaryo anlik_kacis && cp gorev_kaydi.csv hedef_gercek.csv ucus_anlik_kacis_yeni/
[KONTROLCU] tip=PID | PID_X=[0.0045, 2e-05, 4e-05] | PID_Y=[0.01, 0.0001, 0.0004] | merkez=40.0 px / 10 kare
[TARAMA-PLAN] 40.0x40.0 m | ortusme=30% | yer_genisligi=35.042 m | serit_araligi=24.529 m | noktalar=[[-2.735, -10.0], [-2.735, 30.0], [-27.265, 30.0], [-27.265, -10.0]]
[BAGLANTI] True | iki istemci heartbeat ve taze telemetri ile doğrulandı
[KAMERA] True | ilk geçerli kare alındı (gz.transport13 + gz.msgs10)
[PENCERE] True | CANLI_PENCERE_ACILDI
[KAYIT] True | gorev_kaydi.csv açıldı
[HEDEF] True | ALT_SUREC_HAZIR(hedef_gercek.csv) | senaryo=anlik_kacis (tetik bekliyor)
[KALKIS] True | IRTIFA_DOGRULANDI(14.520000457763672 m)
[GIMBAL] True | KABUL
[ADIM 0] TARAMA h=15.2 hata=- | TARAMA_WP(0) mesafe=10.364m ileri=-0.526 sag=-1.93 vd=0.1
[ADIM 40] TARAMA h=15.13 hata=- | TARAMA_WP(0) mesafe=9.777m ileri=0.345 sag=-1.97 vd=0.065
[DEBUG-YUKSEK] True | DEBUG_KAYDEDILDI: debug_tespit_yuksek.png
[ADIM 80] TARAMA h=15.06 hata=- | TARAMA_WP(0) mesafe=6.803m ileri=1.961 sag=0.394 vd=0.03
[ADIM 120] TARAMA h=15.02 hata=- | TARAMA_WP(0) mesafe=4.481m ileri=1.997 sag=0.112 vd=0.01
[ADIM 160] TARAMA h=15.01 hata=- | TARAMA_WP(0) mesafe=1.997m ileri=1.198 sag=0.004 vd=0.005
[TARAMA] TARAMA_WP_TAMAM(0)
[ADIM 200] TARAMA h=15.01 hata=- | TARAMA_WP(1) mesafe=39.423m ileri=-1.954 sag=-0.424 vd=0.005
[ADIM 240] TARAMA h=15.0 hata=- | TARAMA_WP(1) mesafe=36.729m ileri=0.254 sag=-1.984 vd=0.0
[ADIM 280] TARAMA h=15.0 hata=- | TARAMA_WP(1) mesafe=34.504m ileri=1.978 sag=-0.293 vd=0.0
[ADIM 320] TARAMA h=15.0 hata=- | TARAMA_WP(1) mesafe=31.583m ileri=1.994 sag=0.149 vd=0.0
[ADIM 360] TARAMA h=15.0 hata=- | TARAMA_WP(1) mesafe=29.046m ileri=1.999 sag=0.064 vd=0.0
[ADIM 400] TARAMA h=15.0 hata=- | TARAMA_WP(1) mesafe=26.539m ileri=1.999 sag=0.047 vd=0.0
[ADIM 440] TARAMA h=15.0 hata=- | TARAMA_WP(1) mesafe=23.542m ileri=2.0 sag=0.029 vd=0.0
[ADIM 480] TARAMA h=15.0 hata=- | TARAMA_WP(1) mesafe=20.544m ileri=2.0 sag=0.016 vd=0.0
[ADIM 520] TARAMA h=15.0 hata=- | TARAMA_WP(1) mesafe=18.046m ileri=2.0 sag=0.01 vd=0.0
[ADIM 560] TARAMA h=15.0 hata=- | TARAMA_WP(1) mesafe=15.539m ileri=2.0 sag=0.007 vd=0.0
[ADIM 600] TARAMA h=15.0 hata=- | TARAMA_WP(1) mesafe=12.541m ileri=2.0 sag=-0.0 vd=0.0
[ADIM 640] TARAMA h=15.0 hata=- | TARAMA_WP(1) mesafe=9.544m ileri=2.0 sag=0.002 vd=0.0
[ADIM 680] TARAMA h=15.0 hata=- | TARAMA_WP(1) mesafe=7.046m ileri=2.0 sag=-0.003 vd=0.0
[ADIM 720] TARAMA h=15.0 hata=- | TARAMA_WP(1) mesafe=4.049m ileri=2.0 sag=0.005 vd=0.0
[ADIM 760] TARAMA h=15.0 hata=- | TARAMA_WP(1) mesafe=1.596m ileri=0.957 sag=-0.003 vd=0.0
[TARAMA] TARAMA_WP_TAMAM(1)
[TETIK] Platform hareketi başlatıldı (TARAMA, TETIK_OLUSTURULDU: hedef_tetik.flag)
[ADIM 800] TARAMA h=14.99 hata=- | TARAMA_WP(2) mesafe=23.809m ileri=1.699 sag=1.056 vd=-0.005
[ADIM 840] TARAMA h=15.0 hata=- | TARAMA_WP(2) mesafe=20.807m ileri=1.992 sag=-0.183 vd=0.0
[ADIM 880] TARAMA h=15.0 hata=379.9px | TARAMA_WP(2) mesafe=18.438m ileri=2.0 sag=-0.038 vd=0.0
[DURUM] TARAMA -> TAKIP (HEDEF_TARAMADA_BULUNDU(3 kare))
[DURUM] TAKIP -> KAYIP_KURTARMA (HEDEF_YOK)
[ADIM 920] KAYIP_KURTARMA h=15.0 hata=- | TAHMINI_TAKIP(1.38 sn) ileri=2.197 sag=0.117 vd=0.0
[ADIM 960] KAYIP_KURTARMA h=15.16 hata=- | ARAMA_YUKSELIYOR(3.38 sn, hedef_h=18.0 m) ileri=2.197 sag=-0.113 vd=-1.0
[DURUM] KAYIP_KURTARMA -> TAKIP (HEDEF_YENIDEN_YAKALANDI)
[ADIM 1000] TAKIP h=16.35 hata=216.1px | TAKIP hedef_hiz=0.096 ileri=1.8 sag=-0.113 vd=0.0
[ADIM 1040] TAKIP h=17.03 hata=168.6px | TAKIP hedef_hiz=0.292 ileri=1.458 sag=-0.156 vd=0.0
[ADIM 1080] TAKIP h=16.99 hata=134.1px | TAKIP hedef_hiz=0.462 ileri=1.073 sag=-0.195 vd=0.0
[ADIM 1120] TAKIP h=16.94 hata=109.0px | ALCALIYOR hedef_hiz=0.531 ileri=0.888 sag=-0.193 vd=1.0
[ADIM 1160] TAKIP h=15.93 hata=99.5px | ALCALIYOR hedef_hiz=0.493 ileri=0.77 sag=-0.059 vd=1.0
[ADIM 1200] TAKIP h=14.66 hata=93.9px | ALCALIYOR hedef_hiz=0.543 ileri=0.642 sag=-0.033 vd=1.0
[ADIM 1240] TAKIP h=13.16 hata=89.1px | ALCALIYOR hedef_hiz=0.525 ileri=0.55 sag=0.001 vd=1.0
[ADIM 1280] TAKIP h=11.91 hata=84.4px | ALCALIYOR hedef_hiz=0.486 ileri=0.451 sag=-0.014 vd=1.0
[ADIM 1320] TAKIP h=10.66 hata=79.2px | ALCALIYOR hedef_hiz=0.522 ileri=0.512 sag=-0.032 vd=1.0
[ADIM 1360] TAKIP h=9.16 hata=73.3px | ALCALIYOR hedef_hiz=0.511 ileri=0.476 sag=-0.033 vd=1.0
[ADIM 1400] TAKIP h=7.91 hata=66.5px | ALCALIYOR hedef_hiz=0.496 ileri=0.474 sag=-0.055 vd=1.0
[ADIM 1440] TAKIP h=6.41 hata=59.1px | ALCALIYOR hedef_hiz=0.494 ileri=0.486 sag=-0.082 vd=1.0
[ADIM 1480] TAKIP h=5.16 hata=49.7px | ALCALIYOR hedef_hiz=0.5 ileri=0.489 sag=-0.124 vd=1.0
[ADIM 1520] TAKIP h=4.17 hata=30.9px | ALCALIYOR hedef_hiz=0.534 ileri=0.559 sag=-0.08 vd=1.0
[ADIM 1560] TAKIP h=3.18 hata=46.2px | TAKIP hedef_hiz=0.742 ileri=1.326 sag=-0.141 vd=0.0
[DEBUG-ALCAK] True | DEBUG_KAYDEDILDI: debug_tespit_alcak.png
[DURUM] TAKIP -> KAYIP_KURTARMA (HEDEF_YOK)
[ADIM 1600] KAYIP_KURTARMA h=2.31 hata=- | TAHMINI_TAKIP(1.277 sn) ileri=2.2 sag=0.02 vd=0.0
[DURUM] KAYIP_KURTARMA -> TAKIP (HEDEF_YENIDEN_YAKALANDI)
[ADIM 1640] TAKIP h=2.47 hata=79.3px | TAKIP hedef_hiz=0.583 ileri=1.365 sag=-0.029 vd=-0.25
[ADIM 1680] TAKIP h=2.63 hata=34.2px | TAKIP hedef_hiz=0.532 ileri=0.888 sag=0.014 vd=0.0
[ADIM 1720] TAKIP h=2.62 hata=14.5px | TAKIP hedef_hiz=0.515 ileri=0.685 sag=-0.004 vd=0.0
[ADIM 1760] TAKIP h=2.62 hata=15.4px | TAKIP hedef_hiz=0.507 ileri=0.692 sag=0.008 vd=0.0
[ADIM 1800] TAKIP h=2.62 hata=21.0px | TAKIP hedef_hiz=0.514 ileri=0.757 sag=-0.004 vd=0.0
[ADIM 1840] TAKIP h=2.62 hata=18.5px | TAKIP hedef_hiz=0.51 ileri=0.732 sag=0.003 vd=0.0
[ADIM 1880] TAKIP h=2.62 hata=19.0px | TAKIP hedef_hiz=0.497 ileri=0.727 sag=0.002 vd=0.0
[ADIM 1920] TAKIP h=2.62 hata=20.8px | TAKIP hedef_hiz=0.5 ileri=0.753 sag=-0.007 vd=0.0
[ADIM 1960] TAKIP h=2.62 hata=18.6px | TAKIP hedef_hiz=0.514 ileri=0.748 sag=0.002 vd=0.0
[ADIM 2000] TAKIP h=2.62 hata=35.5px | TAKIP hedef_hiz=0.12 ileri=-0.2 sag=-0.001 vd=0.0
[ADIM 2040] TAKIP h=2.62 hata=17.5px | DURMA_BIRIKIYOR(1.942 sn) ileri=-0.079 sag=0.006 vd=0.0
[DURUM] TAKIP -> SON_ORTALAMA (PLATFORM_DURDU(cipa=-25.991,39.168))
[ADIM 2080] SON_ORTALAMA h=2.5 hata=11.4px | SON_ORTALAMA(h=2.5, kare=10/10, v=0.041) ileri=-0.116 sag=-0.002 vd=0.5
[ADIM 2120] SON_ORTALAMA h=1.74 hata=0.6px | SON_ORTALAMA(h=1.74, kare=23/10, v=0.082) ileri=-0.002 sag=-0.003 vd=0.5
[DEBUG-SON-ALCAK] True | DEBUG_KAYDEDILDI: debug_tespit_son_alcak.png
[DURUM] SON_ORTALAMA -> INIS (INIS_KRITERLERI_ONAYLANDI)
[INIS-ONAY] GORSEL DOGRULAMALI - KOR INIS DEGIL (~1 m irtifa, merkezde 10 sabit kare, drone hızı düşük; doğrudan LAND)
[GOREV] True | INIS KRITERLERI ONAYLANDI
  Ortalama komut Hz          : 19.803
  Durum geçişleri            :
    t=5296.706 TARAMA -> TAKIP (HEDEF_TARAMADA_BULUNDU(3 kare))
    t=5297.728 TAKIP -> KAYIP_KURTARMA (HEDEF_YOK)
    t=5302.39 KAYIP_KURTARMA -> TAKIP (HEDEF_YENIDEN_YAKALANDI)
    t=5332.171 TAKIP -> KAYIP_KURTARMA (HEDEF_YOK)
    t=5333.694 KAYIP_KURTARMA -> TAKIP (HEDEF_YENIDEN_YAKALANDI)
    t=5355.623 TAKIP -> SON_ORTALAMA (PLATFORM_DURDU(cipa=-25.991,39.168))
    t=5360.926 SON_ORTALAMA -> INIS (INIS_KRITERLERI_ONAYLANDI)
  Alçakta ort/maks yatay hata: 0.328 / 2.127 m
  Tespit adımı / üçgen ret   : 1157 / 874
  Minimum irtifa             : 1.11 m
  Süre (sn) / adım           : 108.908 / 2157
[INIS] True | DISARM + IRTIFA DOGRULANDI
[DISARM-MESAFE] son görsel hedef ölçümüne yatay mesafe: 0.014 m
[DISARM-MESAFE] durma çıpasına yatay mesafe: 0.077 m
  Son iniş NED (x, y)        : (-25.982, 39.244) m
  Son irtifa                 : 0.21 m
  İniş süresi                : 15.366 sn
[KAYIT-INIS] True | YAZILDI
[HEDEF KAPAT] True | ALT_SUREC_ZATEN_BITMIS
[TETIK TEMIZLE] True | TEMIZ(hedef_tetik.flag)
[PENCERE KAPAT] True | CANLI_PENCERE_KAPATILDI
[KAYIT KAPAT] True | KAYIT_KAPATILDI(2158 satır)
[KAMERA KAPAT] True | KAMERA_KAPATILDI
[KAPAT] True | BAGLANTILAR_KAPATILDI
GÖREV SONUCU: BAŞARILI
```

### Analiz Raporu

```text
===================
GÖREV ANALİZ RAPORU
===================
Toplam süre / adım          : 156.19 sn / 2157
Ortalama komut Hz           : 19.804 (min 10.0)
Tespit oranı / üçgen ret    : %53.639 / 874.0
Eşleşmeyen / telemetri yok  : 0 / 0
Durum geçişleri:
  t=76.57 TARAMA -> TAKIP
  t=77.591 TAKIP -> KAYIP_KURTARMA
  t=82.254 KAYIP_KURTARMA -> TAKIP
  t=112.035 TAKIP -> KAYIP_KURTARMA
  t=113.558 KAYIP_KURTARMA -> TAKIP
  t=135.486 TAKIP -> SON_ORTALAMA
  t=140.79 SON_ORTALAMA -> INIS
Durum süreleri (sn):
  TARAMA: 44.652
  TAKIP: 52.731
  KAYIP_KURTARMA: 6.186
  SON_ORTALAMA: 5.303
Alçak irtifa takip (adım 419, eşleşen 419):
  Yer-gerçeği ort/RMS/maks    : 0.445 / 0.585 / 3.156 m
  Kamera ort/maks             : 0.312 / 2.127 m
  Piksel hatası ort/maks      : 25.441 / 170.727 px
  Kestirici hız hatası ort    : 0.101 m/s
  Hareketli 3m ort/maks       : 0.486 / 3.156 m
Adım yanıtı (ilk TAKIP, d0=27.006 m):
  Yükselme süresi (%10-%90)   : 23.375 sn
  Aşma (overshoot)            : 0.0 m (%0.0)
PID bileşenleri (ort |.| ve maks |.|, m/s):
  PID_X : P=0.149 (maks 1.348) | I=0.008 (maks 0.033) | D=0.000 (maks 0.002)
  PID_Y : P=0.365 (maks 2.266) | I=0.065 (maks 0.126) | D=0.004 (maks 0.074)
Kayıp sayısı / toplam süre  : 2 / 6.186 sn
Kamera vs gerçek fark ort   : 0.174 m
İNİŞ: dx=-0.006 dy=0.018 m (platform çerçevesi), merkez hatası=0.019 m, son irtifa=0.21 m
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

# Senaryo ve Kontrolcü Karşılaştırması

| Senaryo | Takip Ort (m) | Takip Maks (m) | Hata Ort (px) | Rise (sn) | Aşma (%) | Kayıp | Kayıp (sn) | İniş (m) | PID_X (P/I/D) | PID_Y (P/I/D) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| ucus_05_P | 0.093 | 0.116 | 6.9 | 27.37 | 0.0 | 1 | 4.717 | 0.005 | 0.123/0.000/0.000 | 0.268/0.000/0.000 |
| ucus_05_PID | 0.375 | 0.418 | 28.3 | 26.46 | 0.0 | 1 | 4.711 | 0.019 | 0.124/0.019/0.000 | 0.239/0.094/0.002 |
| ucus_anlik_kacis_yeni | 0.486 | 3.156 | 25.9 | 23.38 | 0.0 | 2 | 6.186 | 0.019 | 0.149/0.008/0.000 | 0.365/0.065/0.004 |

- P vs PID (0.5 m/s): PID, 27.2 m mesafeden hedefe yaklaşmada daha kısa yükselme süresi (26.46 sn vs 27.37 sn) ve %0.0 aşma sağlamıştır. Alçak irtifa bandında (ucus_05_PID ve ucus_05_P 0.5 m/s alçalma ayarında çekildiği için platformun durma evresi bu banta denk gelmiştir) PID içinde biriken küçük integral terimi duruş anında geçici hafif ofset (0.375 m vs 0.093 m) oluştursa da SON_ORTALAMA geçişinde sıfırlanarak 0.019 m merkez hatasıyla iniş tamamlanmıştır.
- Anlık Kaçış (anlik_kacis): Kademeli alçalma (1.0 m/s) ve 40.0 sn ön takip ayarıyla drone ~2.6 m irtifada 419 adım boyunca hareketli hedefi takip etmiş; t=112.035 sn anındaki 3.0 m/s ani kaçışta KAYIP_KURTARMA tetiklenip 1.52 sn içinde (t=113.558 sn) hedef yeniden yakalanmış, %0.0 aşma ve 0.019 m iniş hatasıyla görev başarıyla tamamlanmıştır.

---

# Mission Planner Tarama Şerit Mesafesi Hesabı

Çoklu hedef tarama görevinde Mission Planner üzerinden seçilen waypoint şeritleri arasındaki mesafe, kamera görüş alanı (FOV), tarama irtifası ve örtüşme oranı kullanılarak aşağıdaki formülle hesaplanmıştır:

- Tarama irtifası: h = 15.0 m
- Kamera çözünürlüğü: 640x480, yatay FOV = 2.0 rad (~114.59°), dar eksen (dikey) FOV = 98.85°
- Örtüşme oranı: ortusme = %30 (0.30)

```text
yer_genisligi = 2 * h * tan(FOV_dikey / 2)
              = 2 * 15.0 * tan(98.85° / 2)
              = 35.04 m

serit_araligi = yer_genisligi * (1 - ortusme)
              = 35.04 * (1 - 0.30)
              = 24.53 m (~24.5 m)
```

Hesaplama sonucunda şeritler arası mesafe yaklaşık 24.5 m bulunmuş ve Mission Planner üzerinde tarama rotası (main.py içindeki ROTA noktaları) tüm tarama alanını %30 örtüşmeyle boşluk bırakmadan kapsayacak şekilde bu 24.5 m değerine göre seçilmiştir.

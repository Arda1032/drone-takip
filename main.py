# -*- coding: utf-8 -*-
"""
main.py - TARAMA + tam otonom görev + gorev_kaydi.csv kaydı + canlı kamera penceresi + otomatik platform süreci/tetik.
Kullanım: python3 main.py [--senaryo normal|kayip] [--harici-hedef]
"""

import argparse
import csv
import math
import os
import signal
import subprocess
import sys
import time

import baglanti as b
import durum_makinesi as d
import goruntu as g
import takip as t


# ==============================================================================
# 1) MAVLINK
# ==============================================================================
# Komut ve COMMAND_ACK için UDP bağlantısı
MAV_KOMUT_ADRESI = "udpin:127.0.0.1:14550"
# Telemetri (konum, yönelim, heartbeat) için UDP bağlantısı
MAV_TELEMETRI_ADRESI = "udpin:127.0.0.1:14551"
# İlk otopilot heartbeat bekleme süresi (sn)
MAV_HEARTBEAT_TIMEOUT_SN = 15.0
# Komut onayı (COMMAND_ACK) bekleme süresi (sn)
MAV_ACK_TIMEOUT_SN = 5.0
# Uçuş modu değişimi doğrulama süresi (sn)
MAV_MOD_DOGRULAMA_TIMEOUT_SN = 10.0
# Arm işlemi doğrulama süresi (sn)
MAV_ARM_TIMEOUT_SN = 10.0
# İlk eksiksiz telemetri seti bekleme süresi (sn)
MAV_ILK_TELEMETRI_TIMEOUT_SN = 10.0
# Bekleme döngülerinde yoklama aralığı (sn)
MAV_BEKLEME_POLL_SN = 0.1
# Telemetri kuyruğu tek seferde en fazla kaç mesaj temizleyecek
MAV_MAKS_KUYRUK_ADIMI = 2000
# Komut kuyruğu tek seferde en fazla kaç mesaj temizleyecek
MAV_MAKS_KOMUT_KUYRUK_ADIMI = 5000
# Telemetri verisinin taze sayılacağı en büyük yaş (sn)
MAV_MAKS_VERI_YASI_SN = 2.5
# Otopilottan istenen telemetri mesaj aralıkları (mikrosaniye; 50000 us = 20 Hz)
MAV_MESAJ_ARALIKLARI_US = {"LOCAL_POSITION_NED": 50000, "ATTITUDE": 50000}


# ==============================================================================
# 2) UCUS
# ==============================================================================
# Otonom kalkış ve hız kontrolü için uçuş modu
UCUS_KALKIS_MODU = "GUIDED"
# Acil eve dönüş modu
UCUS_RTL_MODU = "RTL"
# Kalkış irtifasına varış toleransı (m)
UCUS_IRTIFA_TOLERANS_M = 0.5
# Kalkışın tamamlanması için azami süre (sn)
UCUS_KALKIS_TIMEOUT_SN = 30.0
# Drone'a gönderilebilecek en yüksek yatay hız (m/s)
UCUS_MAKS_YATAY_HIZ_MPS = 2.2
# En yüksek yükselme hızı (m/s)
UCUS_MAKS_YUKSELME_HIZI_MPS = 2.0
# En yüksek alçalma hızı (m/s)
UCUS_MAKS_ALCALMA_HIZI_MPS = 1.5
# Hız komutu gönderme frekansı (Hz)
UCUS_HIZ_KOMUT_HZ = 20.0
# Görevin geçerli sayılması için gereken en düşük komut frekansı (Hz)
UCUS_MIN_HIZ_KOMUT_HZ = 10.0
# Süreli hız komutunda azami adım sayısı
UCUS_HIZ_KOMUT_MAKS_ADIM = 1000
# Süreli hız komutundan sonra gerçek hızın doğrulanıp doğrulanmayacağı
UCUS_HIZ_DOGRULAMA_AKTIF = True
# Hız doğrulamasında izin verilen en büyük fark (m/s)
UCUS_HIZ_DOGRULAMA_TOLERANS_MPS = 0.6
# RTL ile yere inip disarm olması için azami süre (sn)
UCUS_RTL_TIMEOUT_SN = 120.0
# RTL moduna geçiş deneme sayısı
UCUS_RTL_DENEME_SAYISI = 3


# ==============================================================================
# 3) KAMERA
# ==============================================================================
# Gazebo kamera görüntüsü topic adı
KAMERA_TOPIC = "/world/hareketli_inis/model/iris_with_gimbal/model/gimbal/link/pitch_link/sensor/camera/image"
# Kamera görüntü genişliği (piksel)
KAMERA_GENISLIK_PX = 640
# Kamera görüntü yüksekliği (piksel)
KAMERA_YUKSEKLIK_PX = 480
# Kamera yatay görüş açısı (derece; Gazebo iris kamera modelindeki 2.0 rad)
KAMERA_FOV_YATAY_DEG = math.degrees(2.0)
# Yatay odak uzaklığı (piksel; genişlik ve yatay FOV'dan hesaplanır)
KAMERA_FX = KAMERA_GENISLIK_PX / (2.0 * math.tan(math.radians(KAMERA_FOV_YATAY_DEG) / 2.0))
# Dikey odak uzaklığı (piksel; kare piksel varsayımıyla fx'e eşit)
KAMERA_FY = KAMERA_FX
# Görüntü merkezi yatay koordinatı (piksel)
KAMERA_CX = KAMERA_GENISLIK_PX / 2.0
# Görüntü merkezi dikey koordinatı (piksel)
KAMERA_CY = KAMERA_YUKSEKLIK_PX / 2.0
# İlk kamera karesinin gelmesi için bekleme süresi (sn)
KAMERA_ILK_KARE_TIMEOUT_SN = 10.0
# Bir kamera karesinin taze sayılacağı azami yaş (sn)
KAMERA_MAKS_KARE_YASI_SN = 0.5
# Kamera bekleme döngüsü yoklama aralığı (sn)
KAMERA_BEKLEME_POLL_SN = 0.05
# Hedef platform yüzeyinin yerden yüksekliği (m)
KAMERA_PLATFORM_YUKSEKLIGI_M = 0.12
# Piksel->metre dönüşümü için gereken en düşük etkili irtifa (m)
KAMERA_MIN_ETKILI_IRTIFA_M = 1.0
# Kamera görüntü eksenlerinden gövde eksenlerine işaret eşlemesi
KAMERA_ILERI_EKSEN_ISARETI = -1.0
KAMERA_SAG_EKSEN_ISARETI = 1.0
# Gimbal stabilize olduğu için roll/pitch telafisinin aktifliği
KAMERA_ROLL_PITCH_TELAFI_AKTIF = False
# Kamera ile gövde arasındaki yaw ofseti (derece)
KAMERA_YAW_OFSET_DEG = 0.0


# ==============================================================================
# 4) GORUNTU
# ==============================================================================
# Kırmızı renk HSV alt/üst eşikleri (hue 0 ve 180 çevresinde iki bant)
GORUNTU_HSV_ALT_1 = [0, 120, 70]
GORUNTU_HSV_UST_1 = [10, 255, 255]
GORUNTU_HSV_ALT_2 = [170, 120, 70]
GORUNTU_HSV_UST_2 = [180, 255, 255]
# Gürültü temizleme morfoloji çekirdek boyutu (piksel) ve iterasyonları
GORUNTU_MORFOLOJI_CEKIRDEK_PX = 3
GORUNTU_MORFOLOJI_ACMA_ITER = 1
GORUNTU_MORFOLOJI_KAPAMA_ITER = 2
# Reddedilen kontur raporuna girmek için en küçük alan (piksel^2)
GORUNTU_RET_RAPOR_MIN_ALAN_PX = 40.0
# Tek karede raporlanacak en fazla reddedilen kontur sayısı
GORUNTU_MAKS_REDDEDILEN = 10
# Kontur alanı için sabit alt ve üst sınırlar (piksel^2)
GORUNTU_MIN_ALAN_PX = 250.0
GORUNTU_MAKS_ALAN_PX = 150000.0
# Hedef kare platformun gerçek kenar uzunluğu (m)
GORUNTU_HEDEF_KENAR_M = 2.0
# İrtifaya bağlı beklenen alan için alt/üst kabul çarpanları
GORUNTU_DINAMIK_ALAN_ALT = 0.35
GORUNTU_DINAMIK_ALAN_UST = 2.2
# Çokgen yaklaştırma (approxPolyDP) çevre oranı
GORUNTU_APPROX_EPSILON = 0.04
# Şekil kabul eşikleri (doluluk, en-boy oranı, kaplama oranı)
GORUNTU_MIN_SOLIDITY = 0.85
GORUNTU_MIN_EN_BOY = 0.7
GORUNTU_MAKS_EN_BOY = 1.4
GORUNTU_MIN_EXTENT = 0.75
# Canlı OpenCV kamera izleme penceresinin açık olup olmayacağı
GORUNTU_CANLI_PENCERE_AKTIF = True


# ==============================================================================
# 5) TARAMA
# ==============================================================================
# Görev başında alan taraması yapılıp yapılmayacağı
TARAMA_AKTIF = True
# Tarama uçuş irtifası (m)
TARAMA_IRTIFA_M = 15.0
# Tarama sırasında yatay uçuş hızı (m/s)
TARAMA_HIZ_MPS = 2.0
# Tarama yatay ve dikey oransal kazançları
TARAMA_KP_YATAY = 0.6
TARAMA_KP_DIKEY = 0.5
# Bir tarama noktasına varıldı sayılma yarıçapı (m)
TARAMA_VARIS_TOLERANS_M = 1.5
# Taramadan takibe geçmek için gereken ardışık tespit karesi sayısı
TARAMA_TESPIT_ONAY_ADIM = 3
# Platform hareket tetiğinin gönderileceği tarama noktası indeksi
TARAMA_TETIK_WP_INDEKSI = 2
# Tarama geçiş noktaları [kuzey_m, dogu_m] (NED)
TARAMA_NOKTALARI_NED = [[10.0, 0.0], [0.0, 12.0], [-24.0, 12.0], [-24.0, 35.0]]


# ==============================================================================
# 6) TAKIP
# ==============================================================================
# Görev başlangıç (kalkış) irtifası (m)
TAKIP_BASLANGIC_IRTIFASI_M = 15.0
# Alçak irtifa takip hedef yüksekliği (m)
TAKIP_IRTIFASI_M = 3.0
# Takip irtifası kabul bandı (+/- m)
TAKIP_IRTIFA_BANT_M = 0.4
# Gimbal aşağı bakış açısı (derece) ve yerleşme bekleme süresi (sn)
TAKIP_GIMBAL_PITCH_DEG = -90.0
TAKIP_GIMBAL_YERLESME_SN = 2.0
# 2D Alpha-Beta hedef hız kestiricisi kazançları
TAKIP_ALPHA = 0.5
TAKIP_BETA = 0.15
# Kestirici en küçük dt ve uzun kopma sonrası sıfırlama eşiği (sn)
TAKIP_KESTIRICI_MIN_DT_SN = 0.015
TAKIP_KESTIRICI_SIFIRLAMA_DT_SN = 1.0
# Kestirilen hedef hızının üst sınırı (m/s)
TAKIP_MAKS_KESTIRIM_HIZI_MPS = 2.5
# İleri beslemenin (feedforward) devreye girmesi için en az örnek sayısı
TAKIP_FF_MIN_ORNEK = 10
# Yatay oransal kazanç, ileri besleme katsayısı ve ölü bant (m)
TAKIP_KP_YATAY = 0.5
TAKIP_KI_YATAY = 0.05
TAKIP_KD_YATAY = 0.12
TAKIP_I_MAKS_MPS = 0.4
TAKIP_D_FILTRE_ALPHA = 0.3
TAKIP_KP_FF = 1.0
TAKIP_OLU_BANT_M = 0.15
# Dikey kazanç ve huni (kademeli alçalma) parametreleri
TAKIP_KP_DIKEY = 0.5
TAKIP_ALCALMA_HIZI_MPS = 1.0
TAKIP_ALCALMA_MIN_HATA_M = 0.6
TAKIP_ALCALMA_HATA_IRTIFA_ORANI = 0.15
# Takip aşamasında hedefin merkezde sayılacağı yatay hata toleransı (m)
TAKIP_YATAY_TOLERANS_M = 0.5
# Debug ekran görüntüsü dosya adları
TAKIP_DEBUG_YUKSEK_DOSYASI = "debug_tespit_yuksek.png"
TAKIP_DEBUG_ALCAK_DOSYASI = "debug_tespit_alcak.png"
TAKIP_DEBUG_SON_ALCAK_DOSYASI = "debug_tespit_son_alcak.png"


# ==============================================================================
# 7) INIS VE KAYIP
# ==============================================================================
# Platform durma tespiti: hız eşiği (m/s), konum yarıçapı (m) ve onay süresi (sn)
INIS_DURMA_HIZ_ESIGI_MPS = 0.15
INIS_DURMA_KONUM_YARICAP_M = 0.25
INIS_DURMA_ONAY_SURESI_SN = 2.5
# Platformun tekrar harekete geçtiğini gösteren histerezis eşikleri
INIS_DURMA_BOZULMA_MESAFESI_M = 0.5
INIS_DURMA_BOZULMA_HIZ_MPS = 0.35
# Kayıp kurtarmadan takibe dönmek için gereken ardışık tespit sayısı
INIS_YENIDEN_YAKALAMA_ADIM = 3
# Hedef kaybında tahmini takip süresi (sn), toplam arama süresi (sn), +yükselme (m), tavan (m) ve yükselme hızı (m/s)
INIS_TAHMINI_TAKIP_SURESI_SN = 2.0
INIS_ARAMA_TIMEOUT_SN = 20.0
INIS_ARAMA_YUKSELME_M = 5.0
INIS_ARAMA_MAKS_IRTIFA_M = 25.0
INIS_ARAMA_YUKSELME_HIZI_MPS = 1.0
# Son ortalama hedef irtifası (m) ve kabul bandı (+/- m)
INIS_SON_YAKLASMA_IRTIFASI_M = 2.0
INIS_SON_IRTIFA_BANT_M = 0.2
# Son ortalama yatay/dikey kazançlar, ölü bant ve alçalma parametreleri
INIS_SON_KP_YATAY = 0.5
INIS_SON_KI_YATAY = 0.05
INIS_SON_KD_YATAY = 0.12
INIS_SON_I_MAKS_MPS = 0.25
INIS_SON_KP_DIKEY = 0.5
INIS_SON_OLU_BANT_M = 0.08
INIS_SON_ALCALMA_HATA_M = 0.30
INIS_SON_ALCALMA_HIZI_MPS = 0.4
# LAND öncesi son iniş onay kriterleri (hata, drone hızı, onay süresi, fren süresi)
INIS_YATAY_TOLERANS_M = 0.18
INIS_MAKS_DRONE_HIZI_MPS = 0.15
INIS_ONAY_SURESI_SN = 1.5
INIS_ONCESI_FREN_SN = 1.0
# Otopilot iniş modu, iniş zaman aşımı (sn) ve disarm son irtifa eşiği (m)
INIS_MODU = "LAND"
INIS_TIMEOUT_SN = 45.0
INIS_MAKS_SON_IRTIFA_M = 0.6
# Genel görev güvenlik sınırları ve telemetri kopma zaman aşımı
GOREV_TIMEOUT_SN = 300.0
GOREV_MAKS_ADIM = 8000
GOREV_TELEMETRI_KAYIP_TIMEOUT_SN = 2.0
# İsteğe bağlı yapay görüntü kesintisi testi ayarları
KAYIP_TEST_AKTIF = False
KAYIP_TEST_GECIKME_SN = 5.0
KAYIP_TEST_SURE_SN = 1.5
# Görev döngüsünde kaç adımda bir terminal logu yazılacağı
GOREV_LOG_ARALIK_ADIM = 40


# ==============================================================================
# 8) HEDEF HAREKET VE SENKRON
# ==============================================================================
# Gazebo dünya ve hareketli platform model adları
DUNYA_ADI = "hareketli_inis"
HEDEF_MODEL_ADI = "hedef_kare_platform"
# Platform başlangıç konumu (Gazebo ENU, m) ve yönelimi (derece)
HEDEF_BASLANGIC_X = 5.0
HEDEF_BASLANGIC_Y = -26.0
HEDEF_BASLANGIC_Z = 0.1
HEDEF_BASLANGIC_YAW_DEG = 0.0
# Normal senaryo yörünge parametreleri (hız, düz mesafe, yay yarıçapı/açısı, yön, bekleme)
HEDEF_HIZ_MPS = 1.0
HEDEF_DUZ_MESAFE_M = 20.0
HEDEF_YAY_YARICAP_M = 10.0
HEDEF_YAY_ACISI_DEG = 90.0
HEDEF_SOLA_DONUS = True
HEDEF_SABIT_SURE_SN = 30.0
HEDEF_DURDUKTAN_SONRA_BEKLEME_SN = 5.0
# Kayıp senaryosu (ön takip + yüksek hızlı kaçış) parametreleri
KAYIP_ON_TAKIP_AKTIF = True
KAYIP_ON_TAKIP_HIZ_MPS = 1.0
KAYIP_ON_TAKIP_SURE_SN = 28.0
KAYIP_KACIS_HIZ_MPS = 3.0
KAYIP_KACIS_MESAFE_M = 120.0
KAYIP_KACIS_YON_DEG = 0.0
# Platform hareket döngüsü frekans ve zaman aşımı ayarları
HEDEF_GUNCELLEME_HZ = 20.0
HEDEF_MIN_HZ = 10.0
HEDEF_HZ_PENCERE_SN = 1.0
HEDEF_MAKS_CALISMA_TIMEOUT_SN = 180.0
HEDEF_SERVIS_TIMEOUT_MS = 200
HEDEF_MAKS_ARDISIK_HATA = 5
HEDEF_ON_DOGRULAMA_DENEME = 10
HEDEF_ON_DOGRULAMA_BEKLEME_SN = 0.5
HEDEF_ILETISIM_YONTEMI = "otomatik"
HEDEF_CLI_TIMEOUT_SN = 5.0
HEDEF_LOG_ARALIK_ADIM = 20
# Drone ile platform alt süreci arasındaki tetik ve süreç yönetimi ayarları
SENKRON_TETIK_DOSYASI = "hedef_tetik.flag"
SENKRON_TETIK_TIMEOUT_SN = 90.0
SENKRON_ALT_SUREC_HAZIR_TIMEOUT_SN = 15.0
SENKRON_ALT_SUREC_KAPANIS_TIMEOUT_SN = 5.0
SENKRON_ALT_SUREC_POLL_SN = 0.1
SENKRON_HEDEF_SCRIPT = "hedef_hareket.py"
SENKRON_ALT_SUREC_LOG = "hedef_hareket.log"


# ==============================================================================
# 9) KAYIT VE ANALIZ
# ==============================================================================
# Yer-gerçeği ve görev kayıt CSV dosya adları ile diske yazma (flush) aralıkları
HEDEF_CSV_DOSYASI = "hedef_gercek.csv"
HEDEF_CSV_FLUSH_ADIM = 10
GOREV_CSV_DOSYASI = "gorev_kaydi.csv"
GOREV_CSV_FLUSH_ADIM = 20
# Analiz zaman eşleme ve iniş doğrulama eşikleri
ANALIZ_SON_DURDU_UZATMA_SN = 120.0
ANALIZ_MAKS_ESLEME_BOSLUK_SN = 5.0
ANALIZ_MAKS_INIS_HATASI_M = 0.5
# Analiz çıktı dosya adları
ANALIZ_OZET_JSON = "gorev_ozet.json"
ANALIZ_GRAFIK_YORUNGE = "grafik_yorunge_2d.png"
ANALIZ_GRAFIK_HATA = "grafik_hata_ve_irtifa.png"
ANALIZ_GRAFIK_HIZ = "grafik_hiz_ve_kestirim.png"


_ONDALIK = 3
_GOREV_CSV_KOLONLAR = [
    "timestamp_epoch", "elapsed_sn", "adim", "durum", "irtifa_m",
    "drone_n", "drone_e", "drone_vn", "drone_ve", "drone_vd",
    "tespit_var", "kamera_hata_n", "kamera_hata_e", "kamera_yatay_hata_m",
    "kestirim_n", "kestirim_e", "kestirim_vn", "kestirim_ve", "kestirim_hiz_mps",
    "komut_vn", "komut_ve", "komut_vd", "ucgen_ret_sayisi", "olay",
]


def ayarlari_getir():
    """Üstteki BÜYÜK_HARF sabitleri modüllerin beklediği sözlük yapısında toplar."""
    return {
        "mavlink": {
            "komut_adresi": MAV_KOMUT_ADRESI,
            "telemetri_adresi": MAV_TELEMETRI_ADRESI,
            "heartbeat_timeout_sn": MAV_HEARTBEAT_TIMEOUT_SN,
            "ack_timeout_sn": MAV_ACK_TIMEOUT_SN,
            "mod_dogrulama_timeout_sn": MAV_MOD_DOGRULAMA_TIMEOUT_SN,
            "arm_timeout_sn": MAV_ARM_TIMEOUT_SN,
            "ilk_telemetri_timeout_sn": MAV_ILK_TELEMETRI_TIMEOUT_SN,
            "bekleme_poll_sn": MAV_BEKLEME_POLL_SN,
            "maks_kuyruk_temizleme_adimi": MAV_MAKS_KUYRUK_ADIMI,
            "maks_komut_kuyruk_temizleme_adimi": MAV_MAKS_KOMUT_KUYRUK_ADIMI,
            "maks_veri_yasi_sn": MAV_MAKS_VERI_YASI_SN,
            "mesaj_araliklari_us": dict(MAV_MESAJ_ARALIKLARI_US),
        },
        "ucus": {
            "kalkis_modu": UCUS_KALKIS_MODU,
            "rtl_modu": UCUS_RTL_MODU,
            "irtifa_tolerans_m": UCUS_IRTIFA_TOLERANS_M,
            "kalkis_timeout_sn": UCUS_KALKIS_TIMEOUT_SN,
            "maks_yatay_hiz_mps": UCUS_MAKS_YATAY_HIZ_MPS,
            "maks_yukselme_hizi_mps": UCUS_MAKS_YUKSELME_HIZI_MPS,
            "maks_alcalma_hizi_mps": UCUS_MAKS_ALCALMA_HIZI_MPS,
            "hiz_komut_hz": UCUS_HIZ_KOMUT_HZ,
            "min_hiz_komut_hz": UCUS_MIN_HIZ_KOMUT_HZ,
            "hiz_komut_maks_adim": UCUS_HIZ_KOMUT_MAKS_ADIM,
            "hiz_dogrulama_aktif": UCUS_HIZ_DOGRULAMA_AKTIF,
            "hiz_dogrulama_tolerans_mps": UCUS_HIZ_DOGRULAMA_TOLERANS_MPS,
            "rtl_timeout_sn": UCUS_RTL_TIMEOUT_SN,
            "rtl_deneme_sayisi": UCUS_RTL_DENEME_SAYISI,
        },
        "kamera": {
            "topic": KAMERA_TOPIC,
            "genislik_px": KAMERA_GENISLIK_PX,
            "yukseklik_px": KAMERA_YUKSEKLIK_PX,
            "fov_yatay_deg": KAMERA_FOV_YATAY_DEG,
            "cx": KAMERA_CX,
            "cy": KAMERA_CY,
            "fx": KAMERA_FX,
            "fy": KAMERA_FY,
            "ilk_kare_timeout_sn": KAMERA_ILK_KARE_TIMEOUT_SN,
            "maks_kare_yasi_sn": KAMERA_MAKS_KARE_YASI_SN,
            "bekleme_poll_sn": KAMERA_BEKLEME_POLL_SN,
            "platform_yuksekligi_m": KAMERA_PLATFORM_YUKSEKLIGI_M,
            "min_etkili_irtifa_m": KAMERA_MIN_ETKILI_IRTIFA_M,
            "ileri_eksen_isareti": KAMERA_ILERI_EKSEN_ISARETI,
            "sag_eksen_isareti": KAMERA_SAG_EKSEN_ISARETI,
            "roll_pitch_telafi_aktif": KAMERA_ROLL_PITCH_TELAFI_AKTIF,
            "kamera_yaw_ofset_deg": KAMERA_YAW_OFSET_DEG,
        },
        "goruntu": {
            "hsv_alt_1": list(GORUNTU_HSV_ALT_1),
            "hsv_ust_1": list(GORUNTU_HSV_UST_1),
            "hsv_alt_2": list(GORUNTU_HSV_ALT_2),
            "hsv_ust_2": list(GORUNTU_HSV_UST_2),
            "morfoloji_cekirdek_px": GORUNTU_MORFOLOJI_CEKIRDEK_PX,
            "morfoloji_acma_iterasyon": GORUNTU_MORFOLOJI_ACMA_ITER,
            "morfoloji_kapama_iterasyon": GORUNTU_MORFOLOJI_KAPAMA_ITER,
            "ret_rapor_min_alan_px": GORUNTU_RET_RAPOR_MIN_ALAN_PX,
            "maks_reddedilen_sayisi": GORUNTU_MAKS_REDDEDILEN,
            "min_alan_px": GORUNTU_MIN_ALAN_PX,
            "maks_alan_px": GORUNTU_MAKS_ALAN_PX,
            "hedef_kenar_m": GORUNTU_HEDEF_KENAR_M,
            "dinamik_alan_alt_carpan": GORUNTU_DINAMIK_ALAN_ALT,
            "dinamik_alan_ust_carpan": GORUNTU_DINAMIK_ALAN_UST,
            "approx_epsilon_orani": GORUNTU_APPROX_EPSILON,
            "min_solidity": GORUNTU_MIN_SOLIDITY,
            "min_en_boy_orani": GORUNTU_MIN_EN_BOY,
            "maks_en_boy_orani": GORUNTU_MAKS_EN_BOY,
            "min_extent": GORUNTU_MIN_EXTENT,
            "canli_pencere_aktif": GORUNTU_CANLI_PENCERE_AKTIF,
        },
        "tarama": {
            "aktif": TARAMA_AKTIF,
            "irtifa_m": TARAMA_IRTIFA_M,
            "hiz_mps": TARAMA_HIZ_MPS,
            "kp_yatay": TARAMA_KP_YATAY,
            "kp_dikey": TARAMA_KP_DIKEY,
            "varis_tolerans_m": TARAMA_VARIS_TOLERANS_M,
            "tespit_onay_adim": TARAMA_TESPIT_ONAY_ADIM,
            "tetik_wp_indeksi": TARAMA_TETIK_WP_INDEKSI,
            "noktalar_ned": [list(n) for n in TARAMA_NOKTALARI_NED],
        },
        "takip": {
            "baslangic_irtifasi_m": TAKIP_BASLANGIC_IRTIFASI_M,
            "takip_irtifasi_m": TAKIP_IRTIFASI_M,
            "irtifa_bant_m": TAKIP_IRTIFA_BANT_M,
            "gimbal_pitch_deg": TAKIP_GIMBAL_PITCH_DEG,
            "gimbal_yerlesme_suresi_sn": TAKIP_GIMBAL_YERLESME_SN,
            "alpha": TAKIP_ALPHA,
            "beta": TAKIP_BETA,
            "kestirici_min_dt_sn": TAKIP_KESTIRICI_MIN_DT_SN,
            "kestirici_sifirlama_dt_sn": TAKIP_KESTIRICI_SIFIRLAMA_DT_SN,
            "maks_kestirim_hizi_mps": TAKIP_MAKS_KESTIRIM_HIZI_MPS,
            "feedforward_min_ornek": TAKIP_FF_MIN_ORNEK,
            "kp_yatay": TAKIP_KP_YATAY,
            "ki_yatay": TAKIP_KI_YATAY,
            "kd_yatay": TAKIP_KD_YATAY,
            "i_maks_mps": TAKIP_I_MAKS_MPS,
            "d_filtre_alpha": TAKIP_D_FILTRE_ALPHA,
            "kp_ff": TAKIP_KP_FF,
            "olu_bant_m": TAKIP_OLU_BANT_M,
            "kp_dikey": TAKIP_KP_DIKEY,
            "alcalma_hizi_mps": TAKIP_ALCALMA_HIZI_MPS,
            "alcalma_min_hata_m": TAKIP_ALCALMA_MIN_HATA_M,
            "alcalma_hata_irtifa_orani": TAKIP_ALCALMA_HATA_IRTIFA_ORANI,
            "takip_yatay_tolerans_m": TAKIP_YATAY_TOLERANS_M,
            "debug_yuksek_dosyasi": TAKIP_DEBUG_YUKSEK_DOSYASI,
            "debug_alcak_dosyasi": TAKIP_DEBUG_ALCAK_DOSYASI,
            "debug_son_alcak_dosyasi": TAKIP_DEBUG_SON_ALCAK_DOSYASI,
        },
        "inis_gorevi": {
            "durma_hiz_esigi_mps": INIS_DURMA_HIZ_ESIGI_MPS,
            "durma_konum_yaricap_m": INIS_DURMA_KONUM_YARICAP_M,
            "durma_onay_suresi_sn": INIS_DURMA_ONAY_SURESI_SN,
            "durma_bozulma_mesafesi_m": INIS_DURMA_BOZULMA_MESAFESI_M,
            "durma_bozulma_hiz_mps": INIS_DURMA_BOZULMA_HIZ_MPS,
            "yeniden_yakalama_adim": INIS_YENIDEN_YAKALAMA_ADIM,
            "tahmini_takip_suresi_sn": INIS_TAHMINI_TAKIP_SURESI_SN,
            "arama_timeout_sn": INIS_ARAMA_TIMEOUT_SN,
            "arama_yukselme_m": INIS_ARAMA_YUKSELME_M,
            "arama_maks_irtifa_m": INIS_ARAMA_MAKS_IRTIFA_M,
            "arama_yukselme_hizi_mps": INIS_ARAMA_YUKSELME_HIZI_MPS,
            "son_yaklasma_irtifasi_m": INIS_SON_YAKLASMA_IRTIFASI_M,
            "son_irtifa_bant_m": INIS_SON_IRTIFA_BANT_M,
            "son_kp_yatay": INIS_SON_KP_YATAY,
            "son_ki_yatay": INIS_SON_KI_YATAY,
            "son_kd_yatay": INIS_SON_KD_YATAY,
            "son_i_maks_mps": INIS_SON_I_MAKS_MPS,
            "son_kp_dikey": INIS_SON_KP_DIKEY,
            "son_olu_bant_m": INIS_SON_OLU_BANT_M,
            "son_alcalma_hata_m": INIS_SON_ALCALMA_HATA_M,
            "son_alcalma_hizi_mps": INIS_SON_ALCALMA_HIZI_MPS,
            "inis_yatay_tolerans_m": INIS_YATAY_TOLERANS_M,
            "inis_maks_drone_hizi_mps": INIS_MAKS_DRONE_HIZI_MPS,
            "inis_onay_suresi_sn": INIS_ONAY_SURESI_SN,
            "inis_oncesi_fren_sn": INIS_ONCESI_FREN_SN,
            "inis_modu": INIS_MODU,
            "inis_timeout_sn": INIS_TIMEOUT_SN,
            "inis_maks_son_irtifa_m": INIS_MAKS_SON_IRTIFA_M,
            "gorev_timeout_sn": GOREV_TIMEOUT_SN,
            "gorev_maks_adim": GOREV_MAKS_ADIM,
            "telemetri_kayip_timeout_sn": GOREV_TELEMETRI_KAYIP_TIMEOUT_SN,
            "kayip_test_aktif": KAYIP_TEST_AKTIF,
            "kayip_test_gecikme_sn": KAYIP_TEST_GECIKME_SN,
            "kayip_test_sure_sn": KAYIP_TEST_SURE_SN,
            "ilerleme_log_aralik_adim": GOREV_LOG_ARALIK_ADIM,
        },
        "dunya": {"dunya_adi": DUNYA_ADI},
        "hedef_model": {"hedef_model_adi": HEDEF_MODEL_ADI},
        "baslangic": {
            "baslangic_x": HEDEF_BASLANGIC_X,
            "baslangic_y": HEDEF_BASLANGIC_Y,
            "baslangic_z": HEDEF_BASLANGIC_Z,
            "baslangic_yaw_deg": HEDEF_BASLANGIC_YAW_DEG,
        },
        "hedef_hareket": {
            "hiz_mps": HEDEF_HIZ_MPS,
            "duz_mesafe_m": HEDEF_DUZ_MESAFE_M,
            "yay_yaricap_m": HEDEF_YAY_YARICAP_M,
            "yay_acisi_deg": HEDEF_YAY_ACISI_DEG,
            "sola_donus": HEDEF_SOLA_DONUS,
            "sabit_sure_sn": HEDEF_SABIT_SURE_SN,
            "durduktan_sonra_bekleme_sn": HEDEF_DURDUKTAN_SONRA_BEKLEME_SN,
        },
        "kayip_senaryosu": {
            "on_takip_aktif": KAYIP_ON_TAKIP_AKTIF,
            "on_takip_hiz_mps": KAYIP_ON_TAKIP_HIZ_MPS,
            "on_takip_sure_sn": KAYIP_ON_TAKIP_SURE_SN,
            "kacis_hiz_mps": KAYIP_KACIS_HIZ_MPS,
            "kacis_mesafe_m": KAYIP_KACIS_MESAFE_M,
            "kacis_yon_deg": KAYIP_KACIS_YON_DEG,
        },
        "zamanlama": {
            "guncelleme_hz": HEDEF_GUNCELLEME_HZ,
            "min_kabul_edilebilir_hz": HEDEF_MIN_HZ,
            "hz_pencere_suresi_sn": HEDEF_HZ_PENCERE_SN,
            "maksimum_calisma_timeout_sn": HEDEF_MAKS_CALISMA_TIMEOUT_SN,
            "servis_timeout_ms": HEDEF_SERVIS_TIMEOUT_MS,
            "maks_ardisik_basarisiz_adim": HEDEF_MAKS_ARDISIK_HATA,
            "on_dogrulama_deneme_sayisi": HEDEF_ON_DOGRULAMA_DENEME,
            "on_dogrulama_bekleme_sn": HEDEF_ON_DOGRULAMA_BEKLEME_SN,
        },
        "iletisim": {
            "iletisim_yontemi": HEDEF_ILETISIM_YONTEMI,
            "cli_subprocess_timeout_sn": HEDEF_CLI_TIMEOUT_SN,
        },
        "log": {"ilerleme_log_aralik_adim": HEDEF_LOG_ARALIK_ADIM},
        "senkron": {
            "tetik_dosyasi": SENKRON_TETIK_DOSYASI,
            "tetik_bekleme_timeout_sn": SENKRON_TETIK_TIMEOUT_SN,
            "alt_surec_hazir_timeout_sn": SENKRON_ALT_SUREC_HAZIR_TIMEOUT_SN,
            "alt_surec_kapanis_timeout_sn": SENKRON_ALT_SUREC_KAPANIS_TIMEOUT_SN,
            "alt_surec_poll_sn": SENKRON_ALT_SUREC_POLL_SN,
            "hedef_script_dosyasi": SENKRON_HEDEF_SCRIPT,
            "alt_surec_log_dosyasi": SENKRON_ALT_SUREC_LOG,
        },
        "kayit": {
            "csv_dosyasi": HEDEF_CSV_DOSYASI,
            "csv_flush_aralik_adim": HEDEF_CSV_FLUSH_ADIM,
        },
        "gorev_kaydi": {
            "csv_dosyasi": GOREV_CSV_DOSYASI,
            "csv_flush_aralik_adim": GOREV_CSV_FLUSH_ADIM,
            "csv_kolonlar": list(_GOREV_CSV_KOLONLAR),
        },
        "analiz": {
            "son_durdu_uzatma_sn": ANALIZ_SON_DURDU_UZATMA_SN,
            "maks_esleme_bosluk_sn": ANALIZ_MAKS_ESLEME_BOSLUK_SN,
            "maks_inis_hatasi_m": ANALIZ_MAKS_INIS_HATASI_M,
            "ozet_json_dosyasi": ANALIZ_OZET_JSON,
            "grafik_yorunge_dosyasi": ANALIZ_GRAFIK_YORUNGE,
            "grafik_hata_dosyasi": ANALIZ_GRAFIK_HATA,
            "grafik_hiz_dosyasi": ANALIZ_GRAFIK_HIZ,
        },
    }


def gorev_kaydi_ayar_dogrula(kayit_ayar):
    if not isinstance(kayit_ayar, dict):
        return False, "'gorev_kaydi' bölümü sözlük olmalı"
    if not (isinstance(kayit_ayar.get("csv_dosyasi"), str) and len(kayit_ayar["csv_dosyasi"]) > 0):
        return False, "gorev_kaydi.csv_dosyasi eksik/hatalı (metin)"
    if not (b.tam_sayi_mi(kayit_ayar.get("csv_flush_aralik_adim")) and kayit_ayar["csv_flush_aralik_adim"] > 0):
        return False, "gorev_kaydi.csv_flush_aralik_adim eksik/hatalı (pozitif tam sayı)"
    kolonlar = kayit_ayar.get("csv_kolonlar")
    if not (isinstance(kolonlar, list) and len(kolonlar) > 0
            and all(isinstance(k, str) and len(k) > 0 for k in kolonlar)):
        return False, "gorev_kaydi.csv_kolonlar eksik/hatalı (boş olmayan metin listesi)"
    if len(set(kolonlar)) != len(kolonlar):
        return False, "gorev_kaydi.csv_kolonlar tekrar eden kolon içeriyor"
    return True, "GOREV_KAYDI_AYARLARI_GECERLI"


def kayit_baslat(kayit_ayar):
    try:
        dosya = open(kayit_ayar["csv_dosyasi"], "w", newline="", encoding="utf-8")
    except OSError as hata:
        return False, "KAYIT_ACILAMADI: " + str(hata)
    try:
        yazici = csv.DictWriter(dosya, fieldnames=kayit_ayar["csv_kolonlar"], extrasaction="raise")
        yazici.writeheader()
        dosya.flush()
    except (OSError, ValueError) as hata:
        dosya.close()
        return False, "KAYIT_BASLIGI_YAZILAMADI: " + str(hata)
    return True, {"dosya": dosya, "yazici": yazici, "satir_sayisi": 0}


def kayit_satir_yaz(kayit_durumu, satir_sozluk, kayit_ayar):
    kolonlar = kayit_ayar["csv_kolonlar"]
    eksik_kolon = [ad for ad in satir_sozluk if ad not in kolonlar]
    if eksik_kolon:
        return False, "csv_kolonlar içinde eksik kolon(lar): " + ", ".join(eksik_kolon)
    bilinmeyen = [ad for ad in kolonlar if ad not in satir_sozluk]
    if bilinmeyen:
        return False, "csv_kolonlar içinde tanınmayan kolon(lar): " + ", ".join(bilinmeyen)
    try:
        kayit_durumu["yazici"].writerow(satir_sozluk)
        kayit_durumu["satir_sayisi"] += 1
        if kayit_durumu["satir_sayisi"] % kayit_ayar["csv_flush_aralik_adim"] == 0:
            kayit_durumu["dosya"].flush()
    except (OSError, ValueError) as hata:
        return False, "KAYIT_SATIRI_YAZILAMADI: " + str(hata)
    return True, "YAZILDI"


def kayit_kapat(kayit_durumu):
    dosya = kayit_durumu["dosya"]
    if dosya.closed:
        return True, "KAYIT_ZATEN_KAPALI"
    try:
        dosya.flush()
        dosya.close()
    except OSError as hata:
        return False, "KAYIT_KAPATILAMADI: " + str(hata)
    return True, "KAYIT_KAPATILDI(" + str(kayit_durumu["satir_sayisi"]) + " satır)"


def bos_satir_olustur(epoch, elapsed, adim, durum_adi, olay):
    return {
        "timestamp_epoch": epoch, "elapsed_sn": elapsed, "adim": adim, "durum": durum_adi, "irtifa_m": "",
        "drone_n": "", "drone_e": "", "drone_vn": "", "drone_ve": "", "drone_vd": "", "tespit_var": "",
        "kamera_hata_n": "", "kamera_hata_e": "", "kamera_yatay_hata_m": "",
        "kestirim_n": "", "kestirim_e": "", "kestirim_vn": "", "kestirim_ve": "", "kestirim_hiz_mps": "",
        "komut_vn": "", "komut_ve": "", "komut_vd": "", "ucgen_ret_sayisi": "", "olay": olay,
    }


def dongu_satiri_olustur(epoch, elapsed, adim, dmr, telem, hata, kestirim, tespit_var, uygulanan,
                         ucgen_ret_sayisi, olay):
    if dmr is None or telem is None:
        satir = bos_satir_olustur(epoch, elapsed, adim, "TELEMETRI_YOK", olay)
    else:
        satir = bos_satir_olustur(epoch, elapsed, adim, dmr["durum"], olay)
        satir["irtifa_m"] = telem["irtifa_m"]
        satir["drone_n"] = telem["ned"]["x"]
        satir["drone_e"] = telem["ned"]["y"]
        satir["drone_vn"] = telem["ned"]["vx"]
        satir["drone_ve"] = telem["ned"]["vy"]
        satir["drone_vd"] = telem["ned"]["vz"]
    satir["tespit_var"] = int(tespit_var)
    if tespit_var and hata is not None:
        satir["kamera_hata_n"] = hata["hata_n_m"]
        satir["kamera_hata_e"] = hata["hata_e_m"]
        satir["kamera_yatay_hata_m"] = hata["yatay_mesafe_m"]
        if kestirim is not None:
            satir["kestirim_n"] = kestirim["hedef_n"]
            satir["kestirim_e"] = kestirim["hedef_e"]
            satir["kestirim_vn"] = kestirim["hedef_vn"]
            satir["kestirim_ve"] = kestirim["hedef_ve"]
            satir["kestirim_hiz_mps"] = kestirim["hedef_hiz_mps"]
    vn_u, ve_u, vd_u = uygulanan
    satir["komut_vn"] = vn_u
    satir["komut_ve"] = ve_u
    satir["komut_vd"] = vd_u
    satir["ucgen_ret_sayisi"] = ucgen_ret_sayisi
    return True, satir


def inis_satiri_yaz(kayit_durumu, kayit_ayar, inis_sonuc, adim, gorev_t0):
    satir = bos_satir_olustur(time.time(), time.monotonic() - gorev_t0, adim, "INIS", "INIS_DISARM")
    satir["irtifa_m"] = inis_sonuc["son_irtifa_m"]
    satir["drone_n"] = inis_sonuc["son_ned"]["x"]
    satir["drone_e"] = inis_sonuc["son_ned"]["y"]
    return kayit_satir_yaz(kayit_durumu, satir, kayit_ayar)


def senkron_ayar_dogrula(senkron_ayar):
    if not isinstance(senkron_ayar, dict):
        return False, "'senkron' bölümü sözlük olmalı"
    for ad in ("tetik_dosyasi", "hedef_script_dosyasi", "alt_surec_log_dosyasi"):
        if not (isinstance(senkron_ayar.get(ad), str) and len(senkron_ayar[ad]) > 0):
            return False, "senkron." + ad + " eksik/hatalı (metin)"
    for ad in ("tetik_bekleme_timeout_sn", "alt_surec_hazir_timeout_sn", "alt_surec_kapanis_timeout_sn",
               "alt_surec_poll_sn"):
        if not (b.sayi_mi(senkron_ayar.get(ad)) and senkron_ayar[ad] > 0):
            return False, "senkron." + ad + " eksik/hatalı (pozitif sayı)"
    return True, "SENKRON_AYARLARI_GECERLI"


def dosya_sil(yol):
    try:
        if os.path.exists(yol):
            os.remove(yol)
    except OSError as hata:
        return False, "DOSYA_SILINEMEDI(" + yol + "): " + str(hata)
    return True, "TEMIZ(" + yol + ")"


def tetik_olustur(yol):
    try:
        with open(yol, "w", encoding="utf-8") as dosya:
            dosya.write("tetik")
    except OSError as hata:
        return False, "TETIK_OLUSTURULAMADI: " + str(hata)
    if not os.path.exists(yol):
        return False, "TETIK_DOSYASI_DOGRULANAMADI: " + yol
    return True, "TETIK_OLUSTURULDU: " + yol


def alt_surec_baslat(senkron_ayar, senaryo, hedef_csv_yolu):
    for yol in (senkron_ayar["tetik_dosyasi"], hedef_csv_yolu):
        ok, mesaj = dosya_sil(yol)
        if not ok:
            return False, mesaj
    betik = os.path.join(os.path.dirname(os.path.abspath(__file__)), senkron_ayar["hedef_script_dosyasi"])
    if not os.path.isfile(betik):
        return False, "HEDEF_BETIGI_BULUNAMADI: " + betik
    komut = [sys.executable, betik, "--senaryo", senaryo,
             "--tetik-dosyasi", senkron_ayar["tetik_dosyasi"]]
    try:
        log = open(senkron_ayar["alt_surec_log_dosyasi"], "w", encoding="utf-8")
    except OSError as hata:
        return False, "ALT_SUREC_LOGU_ACILAMADI: " + str(hata)
    try:
        surec = subprocess.Popen(komut, stdout=log, stderr=subprocess.STDOUT)
    except OSError as hata:
        log.close()
        return False, "ALT_SUREC_BASLATILAMADI: " + str(hata)
    return True, {"proc": surec, "log": log, "komut": komut}


def alt_surec_hazir_bekle(surec, hedef_csv_yolu, senkron_ayar):
    bitis = time.monotonic() + senkron_ayar["alt_surec_hazir_timeout_sn"]
    while time.monotonic() < bitis:
        cikis = surec["proc"].poll()
        if cikis is not None:
            return False, "ALT_SUREC_ERKEN_CIKTI(kod=" + str(cikis) + ", log=" + senkron_ayar["alt_surec_log_dosyasi"] + ")"
        try:
            if os.path.isfile(hedef_csv_yolu):
                with open(hedef_csv_yolu, "r", encoding="utf-8") as dosya:
                    satir_sayisi = sum(1 for _ in dosya)
                if satir_sayisi > 1:
                    return True, "ALT_SUREC_HAZIR(" + hedef_csv_yolu + ")"
        except OSError as hata:
            return False, "HEDEF_CSV_OKUNAMADI: " + str(hata)
        time.sleep(senkron_ayar["alt_surec_poll_sn"])
    return False, "ALT_SUREC_HAZIR_TIMEOUT(" + hedef_csv_yolu + " oluşmadı)"


def alt_surec_kapat(surec, senkron_ayar):
    mesaj = "ALT_SUREC_ZATEN_BITMIS"
    sonuc_ok = True
    proc = surec["proc"]
    if proc.poll() is None:
        try:
            proc.send_signal(signal.SIGTERM)
            proc.wait(timeout=senkron_ayar["alt_surec_kapanis_timeout_sn"])
            mesaj = "ALT_SUREC_SIGTERM_ILE_KAPANDI(kod=" + str(proc.returncode) + ")"
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()
            mesaj = "ALT_SUREC_KILL_EDILDI(SIGTERM zaman aşımı)"
        except OSError as hata:
            sonuc_ok = False
            mesaj = "ALT_SUREC_KAPATILAMADI: " + str(hata)
    try:
        surec["log"].close()
    except OSError as hata:
        sonuc_ok = False
        mesaj = mesaj + " | LOG_KAPATILAMADI: " + str(hata)
    return sonuc_ok, mesaj


def pencere_baslat(goruntu_ayar):
    if not hasattr(g, "canli_pencere_baslat"):
        return True, {"aktif": False, "baslatildi": False, "neden": "goruntu.py canli_pencere_* içermiyor"}
    ok, mesaj = g.canli_pencere_baslat(goruntu_ayar)
    if not ok:
        return True, {"aktif": False, "baslatildi": False, "neden": "CANLI_PENCERE_BASLATILAMADI: " + str(mesaj)}
    return True, {"aktif": True, "baslatildi": True, "neden": str(mesaj)}


def pencere_goster(pencere, kare, tespit, kamera_ayar, goruntu_ayar, hud_satirlari, uyari_aktif):
    if not pencere["aktif"]:
        return True, "PENCERE_KAPALI"
    ok, mesaj = g.canli_pencere_goster(kare, tespit, kamera_ayar, goruntu_ayar, hud_satirlari, uyari_aktif)
    if not ok:
        pencere["aktif"] = False
        return False, "CANLI_PENCERE_HATASI (pencere devre dışı): " + str(mesaj)
    return True, mesaj


def pencere_kapat(pencere, goruntu_ayar):
    if not pencere["baslatildi"]:
        return True, "PENCERE_BASLATILMAMISTI"
    if not hasattr(g, "canli_pencere_kapat"):
        return True, "PENCERE_KAPATMA_FONKSIYONU_YOK"
    return g.canli_pencere_kapat(goruntu_ayar)


def disarm_mesafeleri(son_ned, son_olcum, cipa):
    sonuc = {"olcum_mesafe_m": None, "cipa_mesafe_m": None}
    if son_olcum is not None:
        sonuc["olcum_mesafe_m"] = math.hypot(son_ned["x"] - son_olcum[0], son_ned["y"] - son_olcum[1])
    if cipa[0] is not None and cipa[1] is not None:
        sonuc["cipa_mesafe_m"] = math.hypot(son_ned["x"] - cipa[0], son_ned["y"] - cipa[1])
    return True, sonuc


def algi_adimi(baglanti, kamera_durumu, kamera_ayar, goruntu_ayar, mav_ayar):
    ok, telem = b.telemetri_guncelle(baglanti, mav_ayar)
    if not ok:
        return True, {"hazir": False, "telem": None, "neden": "TELEMETRI: " + str(telem)}
    ok, kare = g.en_guncel_kare_al(kamera_durumu, kamera_ayar)
    if not ok:
        return True, {"hazir": False, "telem": telem, "neden": "KAMERA: " + str(kare)}
    ok, tespit = g.hedef_tespit_et(kare["kare"], goruntu_ayar, telem["irtifa_m"], kamera_ayar)
    if not ok:
        return False, "TESPIT_HATASI: " + str(tespit)
    return True, {"hazir": True, "neden": "", "telem": telem, "kare": kare["kare"], "kare_no": kare["kare_no"],
                  "kare_zaman": kare["zaman"], "tespit": tespit}

def debug_kaydet_adimi(dbg, algi, tespit, alcakta, irtifa, durum_adi, takip_ayar, inis_ayar, goruntu_ayar):
    """Yüksek / alçak / son-alçak debug görüntülerini ilk uygun karede bir kez kaydeder."""
    if not tespit["bulundu"]:
        return True, "DEBUG_ATLANDI"

    def kaydet(etiket, dosya):
        ok, mesaj = g.debug_goruntu_kaydet(algi["kare"], tespit, dosya, goruntu_ayar)
        dbg["ok"] = dbg["ok"] and ok
        print("[DEBUG-" + etiket + "] " + str(ok) + " | " + mesaj)

    if not alcakta:
        ucgen_var = any(r["neden"].startswith("UCGEN") for r in tespit["reddedilenler"])
        if ucgen_var and not dbg["yuksek_tam"]:
            kaydet("YUKSEK", takip_ayar["debug_yuksek_dosyasi"])
            dbg["yuksek"] = True
            dbg["yuksek_tam"] = True
        elif not dbg["yuksek"]:
            kaydet("YUKSEK", takip_ayar["debug_yuksek_dosyasi"])
            dbg["yuksek"] = True
    if alcakta and not dbg["alcak"]:
        kaydet("ALCAK", takip_ayar["debug_alcak_dosyasi"])
        dbg["alcak"] = True
    if (not dbg["son_alcak"] and durum_adi == "SON_ORTALAMA"
            and irtifa <= inis_ayar["son_yaklasma_irtifasi_m"] + inis_ayar["son_irtifa_bant_m"]):
        kaydet("SON-ALCAK", takip_ayar["debug_son_alcak_dosyasi"])
        dbg["son_alcak"] = True
    return True, "DEBUG_ADIMI_TAMAM"


def kayip_testi_uygula(kt, inis_ayar, simdi, bant_ilk_zaman, tespit_var):
    """Yapay görüntü kesintisi: belirli süre tespiti zorla kapatır. (True, yeni_tespit_var)"""
    if not inis_ayar["kayip_test_aktif"] or kt["bitti"] or bant_ilk_zaman is None:
        return True, tespit_var
    if simdi - bant_ilk_zaman < inis_ayar["kayip_test_gecikme_sn"]:
        return True, tespit_var
    if kt["baslangic"] is None:
        kt["baslangic"] = simdi
        print("[KAYIP-TEST] tespit zorla kapatıldı (" + str(inis_ayar["kayip_test_sure_sn"]) + " sn)")
    if simdi - kt["baslangic"] < inis_ayar["kayip_test_sure_sn"]:
        return True, False
    kt["bitti"] = True
    print("[KAYIP-TEST] bitti, tespit serbest")
    return True, tespit_var


def gorev_dongusu(baglanti, kamera_durumu, takip_ayar, inis_ayar, kamera_ayar, goruntu_ayar, ucus_ayar, mav_ayar,
                  kayit_durumu, kayit_ayar, gorev_t0, tarama_ayar, tetik_yolu, pencere):
    adim_suresi = 1.0 / ucus_ayar["hiz_komut_hz"]
    ondalik = _ONDALIK
    esik_irtifa = takip_ayar["takip_irtifasi_m"] + takip_ayar["irtifa_bant_m"]
    baslangic = time.monotonic()
    hedef_zaman = baslangic
    onceki = None
    araliklar = []
    adim = 0
    tespit_sayisi = 0
    ucgen_ret_sayisi = 0
    son_kare_no = None
    son_kestirim = None
    min_irtifa = None
    alcak_toplam = 0.0
    alcak_adet = 0
    alcak_maks = 0.0
    yuksek_kare_kaydedildi = False
    yuksek_tam_kaydedildi = False
    alcak_kaydedildi = False
    debug_ok = True
    telem_kayip_baslangic = None
    bant_ilk_zaman = None
    kayip_test_baslangic = None
    kayip_test_bitti = False
    inis_hazir = False
    tetik_verildi = False
    son_olcum = None
    son_alcak_kaydedildi = False
    son_alcak_dosyasi = takip_ayar.get("debug_son_alcak_dosyasi")

    ok, kestirici = t.kestirici_olustur()
    if not ok:
        return False, "KESTIRICI_OLUSTURULAMADI: " + str(kestirici)
    ok, dm = d.durum_olustur(tarama_ayar)
    if not ok:
        return False, "DURUM_OLUSTURULAMADI: " + str(dm)

    while time.monotonic() - baslangic < inis_ayar["gorev_timeout_sn"]:
        if adim >= inis_ayar["gorev_maks_adim"]:
            return False, "GOREV_MAKS_ADIM_ASILDI"
        simdi = time.monotonic()
        if onceki is not None:
            araliklar.append(simdi - onceki)
        onceki = simdi

        tetik_bu_adim = False
        if not tarama_ayar["aktif"] and not tetik_verildi:
            ok, mesaj = tetik_olustur(tetik_yolu)
            if not ok:
                return False, mesaj
            tetik_verildi = True
            tetik_bu_adim = True
            print("[TETIK] Platform hareketi başlatıldı (tarama kapalı: ilk döngü adımı)")

        ok, algi = algi_adimi(baglanti, kamera_durumu, kamera_ayar, goruntu_ayar, mav_ayar)
        if not ok:
            return False, str(algi)

        telem = algi["telem"]
        dmr = None
        hata = None
        tespit_var = False
        if telem is None:
            if telem_kayip_baslangic is None:
                telem_kayip_baslangic = simdi
            if simdi - telem_kayip_baslangic > inis_ayar["telemetri_kayip_timeout_sn"]:
                return False, "TELEMETRI_KAYBI(" + algi["neden"] + ")"
            vn, ve, vd = 0.0, 0.0, 0.0
        else:
            telem_kayip_baslangic = None
            irtifa = telem["irtifa_m"]
            alcakta = irtifa <= esik_irtifa
            if min_irtifa is None or irtifa < min_irtifa:
                min_irtifa = irtifa
            if alcakta and bant_ilk_zaman is None:
                bant_ilk_zaman = simdi

            tespit_var = False
            olcum = None
            if algi["hazir"]:
                tespit = algi["tespit"]
                ucgen_var = any(r["neden"].startswith("UCGEN") for r in tespit["reddedilenler"])
                ucgen_ret_sayisi += sum(1 for r in tespit["reddedilenler"] if r["neden"].startswith("UCGEN"))

                if tespit["bulundu"] and not alcakta:
                    if ucgen_var and not yuksek_tam_kaydedildi:
                        ok, mesaj = g.debug_goruntu_kaydet(
                            algi["kare"], tespit, takip_ayar["debug_yuksek_dosyasi"], goruntu_ayar)
                        yuksek_kare_kaydedildi = True
                        yuksek_tam_kaydedildi = True
                        debug_ok = debug_ok and ok
                        print("[DEBUG-YUKSEK] " + str(ok) + " | " + mesaj)
                    elif not yuksek_kare_kaydedildi:
                        ok, mesaj = g.debug_goruntu_kaydet(
                            algi["kare"], tespit, takip_ayar["debug_yuksek_dosyasi"], goruntu_ayar)
                        yuksek_kare_kaydedildi = True
                        debug_ok = debug_ok and ok
                        print("[DEBUG-YUKSEK] " + str(ok) + " | " + mesaj)
                if tespit["bulundu"] and alcakta and not alcak_kaydedildi:
                    ok, mesaj = g.debug_goruntu_kaydet(
                        algi["kare"], tespit, takip_ayar["debug_alcak_dosyasi"], goruntu_ayar)
                    alcak_kaydedildi = True
                    debug_ok = debug_ok and ok
                    print("[DEBUG-ALCAK] " + str(ok) + " | " + mesaj)
                if (son_alcak_dosyasi is not None and tespit["bulundu"] and not son_alcak_kaydedildi
                        and dm["durum"] == "SON_ORTALAMA"
                        and irtifa <= inis_ayar["son_yaklasma_irtifasi_m"] + inis_ayar["son_irtifa_bant_m"]):
                    ok, mesaj = g.debug_goruntu_kaydet(algi["kare"], tespit, son_alcak_dosyasi, goruntu_ayar)
                    son_alcak_kaydedildi = True
                    debug_ok = debug_ok and ok
                    print("[DEBUG-SON-ALCAK] " + str(ok) + " | " + mesaj)
                tespit_var = tespit["bulundu"]

            if (inis_ayar["kayip_test_aktif"] and not kayip_test_bitti and bant_ilk_zaman is not None
                    and simdi - bant_ilk_zaman >= inis_ayar["kayip_test_gecikme_sn"]):
                if kayip_test_baslangic is None:
                    kayip_test_baslangic = simdi
                    print("[KAYIP-TEST] tespit zorla kapatıldı (" + str(inis_ayar["kayip_test_sure_sn"]) + " sn)")
                if simdi - kayip_test_baslangic < inis_ayar["kayip_test_sure_sn"]:
                    tespit_var = False
                else:
                    kayip_test_bitti = True
                    print("[KAYIP-TEST] bitti, tespit serbest")

            if tespit_var:
                ok, hata = g.pikselden_ned_hataya(tespit["u"], tespit["v"], irtifa, telem["attitude"], kamera_ayar)
                if not ok:
                    return False, "PIKSEL_NED_HATASI: " + str(hata)
                olcum = (telem["ned"]["x"] + hata["hata_n_m"], telem["ned"]["y"] + hata["hata_e_m"])
                son_olcum = olcum
                if algi["kare_no"] != son_kare_no:
                    ok, kestirim = t.kestirici_guncelle(kestirici, olcum[0], olcum[1], algi["kare_zaman"], takip_ayar)
                    if not ok:
                        return False, "KESTIRICI_HATASI: " + str(kestirim)
                    son_kestirim = kestirim
                    son_kare_no = algi["kare_no"]
                tespit_sayisi += 1
                if alcakta:
                    alcak_toplam += hata["yatay_mesafe_m"]
                    alcak_adet += 1
                    alcak_maks = max(alcak_maks, hata["yatay_mesafe_m"])

            olcum_zaman = algi["kare_zaman"] if algi["hazir"] else simdi
            ok, dmr = d.durum_adimi_isle(dm, tespit_var, hata, olcum, son_kestirim, telem, simdi, inis_ayar,
                                         takip_ayar, tarama_ayar, ucus_ayar, olcum_zaman)
            if not ok:
                return False, "DURUM_HATASI: " + str(dmr)
            if dmr["gecis_mesaji"]:
                print("[DURUM] " + dmr["gecis_mesaji"])
            if dmr["tarama_olayi"]:
                print("[TARAMA] " + dmr["tarama_olayi"])
            if dmr["tetik_gonder"] and not tetik_verildi:
                ok, mesaj = tetik_olustur(tetik_yolu)
                if not ok:
                    return False, mesaj
                tetik_verildi = True
                tetik_bu_adim = True
                print("[TETIK] Platform hareketi başlatıldı (" + dmr["durum"] + ", " + mesaj + ")")
            vn, ve, vd = dmr["vn"], dmr["ve"], dmr["vd"]

            if algi["hazir"]:
                hedef_hizi = "-" if (not tespit_var or son_kestirim is None) else str(round(son_kestirim["hedef_hiz_mps"], ondalik))
                uyari_aktif = dmr["durum"] == "KAYIP_KURTARMA" or dmr["rtl_gerekli"]
                hud = [
                    "DURUM: " + dmr["durum"] + " | h=" + str(round(irtifa, ondalik)) + " m",
                    "HATA: " + ("-" if hata is None else str(round(hata["yatay_mesafe_m"], ondalik)) + " m")
                    + " | HEDEF HIZI: " + hedef_hizi + " m/s | UCGEN RED: " + str(ucgen_ret_sayisi),
                    dmr["neden"],
                ]
                if uyari_aktif:
                    hud.append("UYARI: HEDEF KAYIP")
                ok, mesaj = pencere_goster(pencere, algi["kare"], algi["tespit"], kamera_ayar, goruntu_ayar, hud,
                                           uyari_aktif)
                if not ok:
                    print("[UYARI] " + mesaj)

        ok, uygulanan = b.hiz_komutu_gonder(baglanti, vn, ve, vd, ucus_ayar)
        if not ok:
            return False, "HIZ_KOMUTU_HATASI: " + str(uygulanan)

        olay_parcalari = []
        if dmr is not None and dmr["gecis_mesaji"]:
            olay_parcalari.append(dmr["gecis_mesaji"].split(" (")[0].replace(" -> ", "->"))
        if dmr is not None and dmr["tarama_olayi"]:
            olay_parcalari.append(dmr["tarama_olayi"])
        if tetik_bu_adim:
            olay_parcalari.append("TETIK")
        olay = ";".join(olay_parcalari)
        ok, satir = dongu_satiri_olustur(time.time(), simdi - gorev_t0, adim, dmr, telem, hata, son_kestirim,
                                         tespit_var, uygulanan, ucgen_ret_sayisi, olay)
        if not ok:
            return False, "KAYIT_SATIRI_OLUSTURULAMADI: " + str(satir)
        ok, mesaj = kayit_satir_yaz(kayit_durumu, satir, kayit_ayar)
        if not ok:
            return False, "KAYIT_HATASI: " + mesaj

        if dmr is not None and dmr["rtl_gerekli"]:
            print("[KOR-INIS-ENGELLENDI] Hedef görsel olarak doğrulanamadı (" + dmr["neden"]
                  + "): kör iniş yapılmayacak, RTL'ye geçiliyor")
            return False, "RTL_GEREKLI(" + dmr["neden"] + ")"

        if adim % inis_ayar["ilerleme_log_aralik_adim"] == 0:
            vn_u, ve_u, vd_u = uygulanan
            if dmr is not None:
                yatay_metni = "-" if hata is None else str(round(hata["yatay_mesafe_m"], ondalik))
                durum_metni = (dmr["durum"] + " h=" + str(round(telem["irtifa_m"], ondalik)) + " yatay=" + yatay_metni
                               + " | " + dmr["neden"])
            else:
                durum_metni = "TELEMETRI_YOK"
            print("[ADIM " + str(adim) + "] " + durum_metni + " vn=" + str(round(vn_u, ondalik))
                  + " ve=" + str(round(ve_u, ondalik)) + " vd=" + str(round(vd_u, ondalik)))
        adim += 1

        if dmr is not None and dmr["inis_hazir"]:
            print("[INIS-ONAY] GORSEL DOGRULAMALI - KOR INIS DEGIL (yatay hata <= tolerans, irtifa bandında, "
                  "drone hızı düşük; kesintisiz onay süresi doldu)")
            inis_hazir = True
            break
        hedef_zaman += adim_suresi
        kalan = hedef_zaman - time.monotonic()
        if kalan > 0:
            time.sleep(kalan)
        else:
            hedef_zaman = time.monotonic()

    sure = time.monotonic() - baslangic
    if not inis_hazir:
        return False, "GOREV_TIMEOUT(durum=" + dm["durum"] + ", min_irtifa=" + str(min_irtifa) + ")"
    if len(araliklar) == 0 or sum(araliklar) <= 0:
        return False, "HZ_OLCULEMEDI"
    ortalama_hz = len(araliklar) / sum(araliklar)
    if ortalama_hz < ucus_ayar["min_hiz_komut_hz"]:
        return False, ("HIZ_KOMUT_HZ_YETERSIZ: ortalama=" + str(ortalama_hz) + " Hz < min="
                       + str(ucus_ayar["min_hiz_komut_hz"]) + " Hz")
    
    if alcak_adet == 0:
        return False, "ALCAK_IRTIFA_METRIGI_YOK"
    return True, {"ortalama_hz": ortalama_hz, "gecmis": dm["gecmis"], "tespit_sayisi": tespit_sayisi,
                  "ucgen_ret_gozlemi": ucgen_ret_sayisi, "min_irtifa_m": min_irtifa, "sure_sn": sure,
                  "adim": adim, "alcak_ort_hata_m": alcak_toplam / alcak_adet, "alcak_maks_hata_m": alcak_maks,
                  "son_olcum_ned": son_olcum, "cipa": (dm["cipa_n"], dm["cipa_e"]),
                  "debug_tamam": dbg["ok"] and dbg["yuksek"] and dbg["alcak"]}


def gorev_adimlari(baglanti, kamera_durumu, mav, ucus, kamera, goruntu, takip_ayar, inis_ayar, kayit_ayar,
                   kayit_durumu, tarama_ayar, tetik_yolu, pencere, durum):
    durum["ucus_basladi"] = True
    gorev_t0 = time.monotonic()

    ok, mesaj = b.kalkis_yap(baglanti, takip_ayar["baslangic_irtifasi_m"], ucus, mav)
    print("[KALKIS] " + str(ok) + " | " + str(mesaj))
    if not ok:
        return False

    ok, mesaj = b.gimbal_egim_ayarla(baglanti, takip_ayar["gimbal_pitch_deg"], mav)
    print("[GIMBAL] " + str(ok) + " | " + str(mesaj))
    if not ok:
        return False
    time.sleep(takip_ayar["gimbal_yerlesme_suresi_sn"])

    ok, sonuc = gorev_dongusu(baglanti, kamera_durumu, takip_ayar, inis_ayar, kamera, goruntu, ucus, mav,
                              kayit_durumu, kayit_ayar, gorev_t0, tarama_ayar, tetik_yolu, pencere)
    if not ok:
        print("[GOREV] False | " + str(sonuc))
        return False
    adim_sayisi = sonuc["adim"]
    son_olcum_ned = sonuc["son_olcum_ned"]
    cipa = sonuc["cipa"]
    ondalik = _ONDALIK
    print("[GOREV] True | INIS KRITERLERI ONAYLANDI")
    print("  Ortalama komut Hz          : " + str(round(sonuc["ortalama_hz"], ondalik)))
    print("  Durum geçişleri            :")
    for gecis in sonuc["gecmis"]:
        print("    t=" + str(round(gecis["zaman"], ondalik)) + " " + gecis["kimden"] + " -> " + gecis["kime"]
              + " (" + gecis["mesaj"] + ")")
    print("  Alçakta ort/maks yatay hata: " + str(round(sonuc["alcak_ort_hata_m"], ondalik)) + " / "
          + str(round(sonuc["alcak_maks_hata_m"], ondalik)) + " m")
    print("  Tespit adımı / üçgen ret   : " + str(sonuc["tespit_sayisi"]) + " / " + str(sonuc["ucgen_ret_gozlemi"]))
    print("  Minimum irtifa             : " + str(round(sonuc["min_irtifa_m"], ondalik)) + " m")
    print("  Süre (sn) / adım           : " + str(round(sonuc["sure_sn"], ondalik)) + " / " + str(sonuc["adim"]))
    if not sonuc["debug_tamam"]:
        print("[UYARI] Debug görüntüleri eksik/kaydedilemedi (görev başarısını etkilemez)")

    ok, sonuc = d.platforma_in_ve_dogrula(baglanti, inis_ayar, ucus, mav)
    if not ok:
        print("[INIS] False | " + str(sonuc))
        return False
    print("[INIS] True | DISARM + IRTIFA DOGRULANDI")
    ok, mesafe = disarm_mesafeleri(sonuc["son_ned"], son_olcum_ned, cipa)
    if not ok:
        print("[UYARI] Disarm mesafeleri hesaplanamadı: " + str(mesafe))
    else:
        print("[DISARM-MESAFE] son görsel hedef ölçümüne yatay mesafe: "
              + ("-" if mesafe["olcum_mesafe_m"] is None else str(round(mesafe["olcum_mesafe_m"], ondalik))) + " m")
        print("[DISARM-MESAFE] durma çıpasına yatay mesafe: "
              + ("-" if mesafe["cipa_mesafe_m"] is None else str(round(mesafe["cipa_mesafe_m"], ondalik))) + " m")
    print("  Son iniş NED (x, y)        : (" + str(round(sonuc["son_ned"]["x"], ondalik)) + ", "
          + str(round(sonuc["son_ned"]["y"], ondalik)) + ") m")
    print("  Son irtifa                 : " + str(round(sonuc["son_irtifa_m"], ondalik)) + " m")
    print("  İniş süresi                : " + str(round(sonuc["inis_sure_sn"], ondalik)) + " sn")
    durum["gorev_yere_indi"] = True
    ok, mesaj = inis_satiri_yaz(kayit_durumu, kayit_ayar, sonuc, adim_sayisi, gorev_t0)
    print("[KAYIT-INIS] " + str(ok) + " | " + mesaj)
    if not ok:
        return False
    return True


def gorev_calistir(mav, ucus, kamera, goruntu, takip_ayar, inis_ayar, kayit_ayar, tarama_ayar, senkron_ayar, hedef_ayar):
    kaynak = {"baglanti": None, "kamera": None, "kayit": None, "surec": None, "pencere": None}
    durum = {"ucus_basladi": False, "gorev_yere_indi": False}
    sonuc = False
    try:
        ok, veri = b.mavlink_baglan(mav)
        if not ok:
            print("[HATA] MAVLink bağlantısı kurulamadı: " + str(veri))
            return False
        kaynak["baglanti"] = veri
        print("[BAGLANTI] True | iki istemci heartbeat ve taze telemetri ile doğrulandı")

        ok, veri = g.kamera_baslat(kamera)
        if not ok:
            print("[HATA] Kamera başlatılamadı: " + str(veri))
            return False
        kaynak["kamera"] = veri
        print("[KAMERA] True | ilk geçerli kare alındı (" + veri["ayrinti"] + ")")

        ok, veri = pencere_baslat(goruntu)
        kaynak["pencere"] = veri
        print("[PENCERE] " + ("True" if veri["aktif"] else "KAPALI") + " | " + veri["neden"])

        ok, veri = kayit_baslat(kayit_ayar)
        if not ok:
            print("[HATA] Görev kaydı başlatılamadı: " + str(veri))
            return False
        kaynak["kayit"] = veri
        print("[KAYIT] True | " + kayit_ayar["csv_dosyasi"] + " açıldı")

        if hedef_ayar["harici"]:
            print("[HEDEF] --harici-hedef: hedef_hareket.py bu süreç tarafından başlatılmadı")
        else:
            ok, veri = alt_surec_baslat(senkron_ayar, hedef_ayar["senaryo"], hedef_ayar["csv_yolu"])
            if not ok:
                print("[HATA] Platform alt süreci başlatılamadı (kalkış yapılmadı): " + str(veri))
                return False
            kaynak["surec"] = veri
            ok, mesaj = alt_surec_hazir_bekle(veri, hedef_ayar["csv_yolu"], senkron_ayar)
            if not ok:
                print("[HATA] Platform alt süreci hazır değil (kalkış yapılmadı): " + mesaj)
                return False
            print("[HEDEF] True | " + mesaj + " | senaryo=" + hedef_ayar["senaryo"] + " (tetik bekliyor)")

        sonuc = gorev_adimlari(kaynak["baglanti"], kaynak["kamera"], mav, ucus, kamera, goruntu, takip_ayar, inis_ayar,
                               kayit_ayar, kaynak["kayit"], tarama_ayar, senkron_ayar["tetik_dosyasi"],
                               kaynak["pencere"], durum)
    except KeyboardInterrupt:
        print("[UYARI] Ctrl+C: güvenli RTL'ye geçiliyor")
        sonuc = False
    except Exception as hata:
        print("[HATA] Beklenmeyen istisna: " + str(hata))
        sonuc = False
    finally:
        if kaynak["baglanti"] is not None and durum["ucus_basladi"] and not durum["gorev_yere_indi"]:
            rtl_ok, rtl_mesaj = b.guvenli_rtl(kaynak["baglanti"], ucus, mav)
            print("[ACIL RTL] " + str(rtl_ok) + " | " + str(rtl_mesaj))
            if not rtl_ok:
                print("[KRITIK] Acil RTL doğrulanamadı! Manuel müdahale gerekebilir.")
            sonuc = False
        temiz = True
        if kaynak["surec"] is not None:
            ok, mesaj = alt_surec_kapat(kaynak["surec"], senkron_ayar)
            print("[HEDEF KAPAT] " + str(ok) + " | " + mesaj)
            temiz = temiz and ok
        ok, mesaj = dosya_sil(senkron_ayar["tetik_dosyasi"])
        print("[TETIK TEMIZLE] " + str(ok) + " | " + mesaj)
        temiz = temiz and ok
        if kaynak["pencere"] is not None:
            ok, mesaj = pencere_kapat(kaynak["pencere"], goruntu)
            print("[PENCERE KAPAT] " + str(ok) + " | " + str(mesaj))
            temiz = temiz and ok
        if kaynak["kayit"] is not None:
            ok, mesaj = kayit_kapat(kaynak["kayit"])
            print("[KAYIT KAPAT] " + str(ok) + " | " + mesaj)
            temiz = temiz and ok
        if kaynak["kamera"] is not None:
            ok, mesaj = g.kamera_kapat(kaynak["kamera"])
            print("[KAMERA KAPAT] " + str(ok) + " | " + mesaj)
            temiz = temiz and ok
        if kaynak["baglanti"] is not None:
            ok, mesaj = b.baglanti_kapat(kaynak["baglanti"])
            print("[KAPAT] " + str(ok) + " | " + mesaj)
            temiz = temiz and ok
        if not temiz:
            sonuc = False
    return sonuc


def main():
    ayristirici = argparse.ArgumentParser(description="Tam otonom görev: tarama, takip, kayıp kurtarma ve platforma iniş")
    ayristirici.add_argument("--senaryo", choices=("normal", "kayip"), default="normal",
                             help="hedef_hareket.py senaryosu (kayip: 3.0 m/s fiziksel hedef kaybı)")
    ayristirici.add_argument("--harici-hedef", action="store_true",
                             help="hedef_hareket.py alt sürecini başlatma (ayrı terminalden elle çalıştırıldı)")
    argumanlar = ayristirici.parse_args()

    veri = ayarlari_getir()
    mav, ucus, kamera, goruntu, takip_ayar, inis_ayar, kayit_ayar, tarama_ayar, senkron_ayar = (
        veri["mavlink"], veri["ucus"], veri["kamera"], veri["goruntu"], veri["takip"], veri["inis_gorevi"],
        veri["gorev_kaydi"], veri["tarama"], veri["senkron"])

    ok, mesaj = b.ayar_dogrula(mav, ucus)
    if not ok:
        print("[HATA] " + mesaj)
        return False
    ok, mesaj = g.goruntu_ayar_dogrula(kamera, goruntu)
    if not ok:
        print("[HATA] " + mesaj)
        return False
    ok, mesaj = t.takip_ayar_dogrula(takip_ayar, ucus)
    if not ok:
        print("[HATA] " + mesaj)
        return False
    ok, mesaj = d.inis_ayar_dogrula(inis_ayar, takip_ayar, ucus)
    if not ok:
        print("[HATA] " + mesaj)
        return False
    ok, mesaj = gorev_kaydi_ayar_dogrula(kayit_ayar)
    if not ok:
        print("[HATA] " + mesaj)
        return False
    ok, mesaj = d.tarama_ayar_dogrula(tarama_ayar, takip_ayar, ucus)
    if not ok:
        print("[HATA] " + mesaj)
        return False
    ok, mesaj = senkron_ayar_dogrula(senkron_ayar)
    if not ok:
        print("[HATA] " + mesaj)
        return False
    hedef_ayar = {"senaryo": argumanlar.senaryo, "harici": argumanlar.harici_hedef,
                  "csv_yolu": veri["kayit"]["csv_dosyasi"]}

    sonuc = gorev_calistir(mav, ucus, kamera, goruntu, takip_ayar, inis_ayar, kayit_ayar, tarama_ayar,
                           senkron_ayar, hedef_ayar)
    print("GÖREV SONUCU: " + ("BAŞARILI" if sonuc else "BAŞARISIZ"))
    return sonuc


if __name__ == "__main__":
    sys.exit(int(not main()))
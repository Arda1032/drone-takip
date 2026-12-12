# -*- coding: utf-8 -*-
"""
main.py - TARAMA + piksel tabanlı ayrı PID_X/PID_Y (BODY_NED) + tam otonom görev +
          gorev_kaydi.csv (P/I/D kayıtlı) + canlı kamera penceresi + otomatik platform süreci/tetik.
Kullanım: python3 main.py [--senaryo normal|anlik_kacis] [--harici-hedef] [--kontrolcu PID|P]
"""

import argparse
import copy
import csv
import importlib
import json
import math
import os
import shutil
import signal
import subprocess
import sys
import time

import baglanti as b
import durum_makinesi as d
import goruntu as g
import takip as t



#Bazı testlerde değişmesi gereken ayarlar.
# ==============================================================================
# 0) SIK DEGISEN KONTROLCU VE SENARYO AYARLARI
# ==============================================================================
KONTROLCU_TIPI = "PID"                # "PID" veya "P"
PID_X = [0.0045, 0.00002, 0.00004]         # [kp, ki, kd] -> gövde sağ/sol
PID_Y = [0.010, 0.0001, 0.0004]    # [kp, ki, kd] -> gövde ileri/geri
PID_INTEGRAL_SINIRI = 0.5             # m/s
PID_CIKIS_SINIRI = 1.8                # m/s
MERKEZ_TOLERANS_PX = 40.0
MERKEZ_SABIT_KARE = 10
HEDEF_HIZ_MPS = 0.5                   # Normal senaryo platform hızı
ROTA = [                              # Elle girilen tarama noktaları [[lat, lon], ...]
    [-35.36339770, 149.16545890],
    [-35.36342750, 149.16507200],
    [-35.36321720, 149.16503380],
    [-35.36319180, 149.16542070],
    [-35.36299360, 149.16538950],
    [-35.36301410, 149.16500300],
]
# Görevde aranıp iniş yapılacak hedefler (yeni hedef eklemek/çıkarmak için bu listeyi düzenleyin).
HEDEFLER = [
    {
        "ad": "kirmizi_kare",
        "etiket": "KIRMIZI KARE",
        "sdf_model": "hedef_kare_platform",
        "kose_sayisi": 4,
        "hsv_araliklari": [
            ([0, 120, 70], [10, 255, 255]),
            ([170, 120, 70], [180, 255, 255]),
        ],
        "cizim_renk_bgr": (0, 255, 0),
    },
    {
        "ad": "mavi_kare",
        "etiket": "MAVI KARE",
        "sdf_model": "mavi_kare_platform",
        "kose_sayisi": 4,
        "hsv_araliklari": [
            ([100, 120, 70], [135, 255, 255]),
        ],
        "cizim_renk_bgr": (255, 255, 0),
    },
]
# Mavi kare hareketini aç/kapa ayarı:
#   None  -> senaryoya göre otomatik (senaryo1/senaryo2: kapalı/sabit, senaryo3: açık/2. turda alana girer)
#   True  -> mavi kare hareketini zorla AÇ
#   False -> mavi kare hareketini zorla KAPAT (sabit kalır)
MAVI_HAREKET_AKTIF = None
MAVI_HAREKET_HIZ_MPS = 2.0            # Mavi kare alana girerken hız (m/s)
# Çoklu hedef test senaryoları (--senaryo senaryo1 | senaryo2 | senaryo3).
# Koordinatlar Gazebo ENU (x=Doğu, y=Kuzey, z=Yükseklik) cinsindendir; NED karşılığı: N=y, E=x.
COKLU_SENARYOLAR = {
    "senaryo1": {
        "aciklama": "Varsayılan SDF konumları (iki hedef de WP1-WP2 aralığında görünür, mavi sabit)",
        "mavi_hareket": False,
        "baslangic_enu": {
            "kirmizi_kare": (2.5, -22.5, 0.1),
            "mavi_kare": (17.5, -22.5, 0.1),
        },
        "mavi_hedef_enu": None,
        "mavi_tetik_tur": 2,
    },
    "senaryo2": {
        "aciklama": "İlk Mavi Kare (WP2), ardından Kırmızı Kare (WP5) görünür ve sırayla inilir (mavi sabit)",
        "mavi_hareket": False,
        "baslangic_enu": {
            "mavi_kare": (-16.0, -20.0, 0.1),
            "kirmizi_kare": (14.0, 32.0, 0.1),
        },
        "mavi_hedef_enu": None,
        "mavi_tetik_tur": 2,
    },
    "senaryo3": {
        "aciklama": "1. turda sadece Kırmızı Kare (WP3) var; 2. turda Mavi Kare hareket ederek alana (WP2) girer",
        "mavi_hareket": True,
        "baslangic_enu": {
            "kirmizi_kare": (-18.0, 5.0, 0.1),
            "mavi_kare": (-50.0, -19.0, 0.1),
        },
        "mavi_hedef_enu": (-15.0, -19.0, 0.1),
        "mavi_tetik_tur": 2,
    },
}


#Mavlink fonksiyonları, bağlantı kısmı.
# ==============================================================================
# 1) MODUL AYARLARI
# ==============================================================================
MAVLINK_AYAR = {
    "komut_adresi": "udpin:127.0.0.1:14550",
    "telemetri_adresi": "udpin:127.0.0.1:14551",
    "heartbeat_timeout_sn": 15.0,
    "ack_timeout_sn": 5.0,
    "mod_dogrulama_timeout_sn": 10.0,
    "arm_timeout_sn": 10.0,
    "ilk_telemetri_timeout_sn": 10.0,
    "bekleme_poll_sn": 0.1,
    "maks_kuyruk_temizleme_adimi": 2000,
    "maks_komut_kuyruk_temizleme_adimi": 5000,
    "maks_veri_yasi_sn": 2.5,
    "mesaj_araliklari_us": {
        "LOCAL_POSITION_NED": 50000,
        "ATTITUDE": 50000,
        "EXTENDED_SYS_STATE": 200000,
        "MOUNT_STATUS": 200000,
    },
}


#Uçuş modları, hız ve tolerans ayarları.
# ==============================================================================
# 2) UÇUŞ
# ==============================================================================
UCUS_AYAR = {
    "kalkis_modu": "GUIDED",
    "rtl_modu": "RTL",
    "irtifa_tolerans_m": 0.5,
    "kalkis_timeout_sn": 30.0,
    "maks_yatay_hiz_mps": 2.2,
    "maks_yukselme_hizi_mps": 2.0,
    "maks_alcalma_hizi_mps": 1.5,
    "hiz_komut_hz": 20.0,
    "min_hiz_komut_hz": 10.0,
    "hiz_komut_maks_adim": 1000,
    "hiz_dogrulama_aktif": True,
    "hiz_dogrulama_tolerans_mps": 0.6,
    "rtl_timeout_sn": 120.0,
    "rtl_deneme_sayisi": 3,
}


#Kamera boyut, yön ve FOV ayarları.
# ==============================================================================
# 3) KAMERA
# ==============================================================================
KAMERA_AYAR = {
    "topic": "/world/hareketli_inis/model/iris_with_gimbal/model/gimbal/link/pitch_link/sensor/camera/image",
    "genislik_px": 640,
    "yukseklik_px": 480,
    "fov_yatay_deg": math.degrees(2.0),
    "ilk_kare_timeout_sn": 10.0,
    "maks_kare_yasi_sn": 0.5,
    "bekleme_poll_sn": 0.05,
    "platform_yuksekligi_m": 0.12,
    "min_etkili_irtifa_m": 0.5,
    "ileri_eksen_isareti": -1.0,
    "sag_eksen_isareti": 1.0,
    "roll_pitch_telafi_aktif": False,
    "kamera_yaw_ofset_deg": 0.0,
}


#Kameranın görüntü işleme ve hedef tespit ayarları.
# ==============================================================================
# 4) GÖRÜNTÜ 
# ==============================================================================
GORUNTU_AYAR = {
    "hsv_alt_1": [0, 120, 70],
    "hsv_ust_1": [10, 255, 255],
    "hsv_alt_2": [170, 120, 70],
    "hsv_ust_2": [180, 255, 255],
    "mavi_hsv_alt": [100, 120, 70],
    "mavi_hsv_ust": [135, 255, 255],
    "morfoloji_cekirdek_px": 3,
    "morfoloji_acma_iterasyon": 1,
    "morfoloji_kapama_iterasyon": 2,
    "ret_rapor_min_alan_px": 40.0,
    "maks_reddedilen_sayisi": 10,
    "min_alan_px": 250.0,
    "maks_alan_px": 290000.0,
    "hedef_kenar_m": 2.0,
    "dinamik_alan_alt_carpan": 0.35,
    "dinamik_alan_ust_carpan": 2.2,
    "approx_epsilon_orani": 0.04,
    "min_solidity": 0.85,
    "min_en_boy_orani": 0.7,
    "maks_en_boy_orani": 1.4,
    "min_extent": 0.75,
    "canli_pencere_aktif": True,
}


#Tarama ayarları (ROTA dizisindeki [lat, lon] noktaları Home'a göre NED metreye çevrilir).
# ==============================================================================
# 5) TARAMA
# ==============================================================================
TARAMA_AYAR = {
    "aktif": True,
    "coklu_hedef_modu": True,
    "irtifa_m": 15.0,
    "hiz_mps": 2.0,
    "kp_yatay": 0.6,
    "kp_dikey": 0.5,
    "varis_tolerans_m": 1.5,
    "wp_bekleme_sn": 3.0,
    "maks_tur": 2,
    "tespit_onay_adim": 5,
    "tetik_wp_indeksi": 2,
    "guided_inis_irtifa_m": 0.32,
    "guided_inis_hizi_mps": 0.4,
    "guided_yerde_bekleme_sn": 1.5,
    "guided_kalkis_hizi_mps": 1.5,
    "home_lat": -35.3632621,
    "home_lon": 149.1652374,
    "rota": list(ROTA),
    "hedefler": copy.deepcopy(HEDEFLER),
}


#Takip ve PID kontrol ayarları. (Pid listesi en yukarıdan alınır)
# ==============================================================================
# 6) TAKİP
# ==============================================================================
TAKIP_AYAR = {
    "kontrolcu_tipi": KONTROLCU_TIPI,
    "pid_x": list(PID_X),
    "pid_y": list(PID_Y),
    "merkez_tolerans_px": MERKEZ_TOLERANS_PX,
    "merkez_sabit_kare": MERKEZ_SABIT_KARE,
    "kamera_x_govde_isareti": KAMERA_AYAR["sag_eksen_isareti"],
    "kamera_y_govde_isareti": KAMERA_AYAR["ileri_eksen_isareti"],
    "baslangic_irtifasi_m": 15.0,
    "takip_irtifasi_m": 3.0,
    "irtifa_ust_bant_m": 0.15,
    "irtifa_alt_bant_m": 0.50,
    "alcalma_hizi_mps": 1.0,
    "yuksek_alcalma_tolerans_px": 120.0,
    "yavas_yukselme_hizi_mps": 0.25,
    "gimbal_pitch_deg": -90.0,
    "gimbal_yerlesme_suresi_sn": 2.0,
    "alpha": 0.3,
    "beta": 0.04,
    "kestirici_min_dt_sn": 0.015,
    "kestirici_sifirlama_dt_sn": 1.0,
    "maks_kestirim_hizi_mps": 2.5,
    "feedforward_min_ornek": 10,
    "kp_ff": 1.0,
    "integral_siniri": PID_INTEGRAL_SINIRI,
    "cikis_siniri": PID_CIKIS_SINIRI,
    "d_filtre_alpha": 0.3,
    "debug_yuksek_dosyasi": "debug_tespit_yuksek.png",
    "debug_alcak_dosyasi": "debug_tespit_alcak.png",
    "debug_son_alcak_dosyasi": "debug_tespit_son_alcak.png",
}


#İniş için ayarlar. (Takipten sonra iniş moduna geçiş ve iniş kontrolü)
# ==============================================================================
# 7) İNİŞ
# =============================================================================
INIS_AYAR = {
    "durma_hiz_esigi_mps": 0.1,
    "durma_konum_yaricap_m": 0.25,
    "durma_onay_suresi_sn": 2.5,
    "durma_bozulma_mesafesi_m": 0.5,
    "durma_bozulma_hiz_mps": 0.35,
    "yeniden_yakalama_adim": 3,
    "tahmini_takip_suresi_sn": 2.0,
    "takip_kacirma_tolerans_sn": 0.6,
    "arama_timeout_sn": 20.0,
    "arama_yukselme_m": 5.0,
    "arama_maks_irtifa_m": 18.0,
    "arama_yukselme_hizi_mps": 1.0,
    "kayip_kp_yatay": 0.5,
    "son_yaklasma_irtifasi_m": 1.0,
    "son_yaklasma_alcalma_hizi_mps": 0.5,
    "inis_maks_drone_hizi_mps": 0.25,
    "inis_modu": "LAND",
    "inis_timeout_sn": 45.0,
    "inis_maks_son_irtifa_m": 0.6,
    "gorev_timeout_sn": 600.0,
    "gorev_maks_adim": 15000,
    "telemetri_kayip_timeout_sn": 2.0,
    "ilerleme_log_aralik_adim": 40,
}


#Platformun hareketi ve hedef senaryosu için ayarlar. (Hedef platformun hareketi ve iniş için senaryo)
# ==============================================================================
# 8) HEDEF PLATFORMU
# ==============================================================================
HEDEF_AYAR = {
    "dunya_adi": "hareketli_inis",
    "hedef_model_adi": "hedef_kare_platform",
    "baslangic_x": 5.0,
    "baslangic_y": -26.0,
    "baslangic_z": 0.1,
    "baslangic_yaw_deg": 0.0,
    "hiz_mps": HEDEF_HIZ_MPS,
    "duz_mesafe_m": 20.0,
    "yay_yaricap_m": 10.0,
    "yay_acisi_deg": 90.0,
    "sola_donus": True,
    "sabit_sure_sn": 30.0,
    "durduktan_sonra_bekleme_sn": 5.0,
    "guncelleme_hz": 20.0,
    "min_kabul_edilebilir_hz": 10.0,
    "hz_pencere_suresi_sn": 1.0,
    "maksimum_calisma_timeout_sn": 180.0,
    "servis_timeout_ms": 200,
    "maks_ardisik_basarisiz_adim": 5,
    "on_dogrulama_deneme_sayisi": 10,
    "on_dogrulama_bekleme_sn": 0.5,
    "iletisim_yontemi": "otomatik",
    "cli_subprocess_timeout_sn": 5.0,
    "ilerleme_log_aralik_adim": 20,
    "csv_dosyasi": "hedef_gercek.csv",
    "csv_flush_aralik_adim": 10,
}


#Kaçış senaryosu için ayarlar.
# ==============================================================================
# 9) TEST KAÇIŞ
# ==============================================================================
ANLIK_KACIS_AYAR = {
    "normal_hiz_mps": 0.5,
    "on_takip_sure_sn": 40.0,
    "kacis_hiz_mps": 3.0,
    "kacis_sure_sn": 1.5,
    "sonrasi_sure_sn": 19.5,
}


#Senkronizasyon ve alt süreç tetikleme ayarları. (Hedef platformun hareketi ve iniş için senaryo)
# ==============================================================================
# 10) SENKRONLAR
# ==============================================================================
SENKRON_AYAR = {
    "tetik_dosyasi": "hedef_tetik.flag",
    "tetik_bekleme_timeout_sn": 90.0,
    "alt_surec_hazir_timeout_sn": 15.0,
    "alt_surec_kapanis_timeout_sn": 5.0,
    "alt_surec_poll_sn": 0.1,
    "hedef_script_dosyasi": "hedef_hareket.py",
    "alt_surec_log_dosyasi": "hedef_hareket.log",
}


#CSV kolonlarının ayarlanması.
_ONDALIK = 3
_GOREV_CSV_KOLONLAR = [
    "timestamp_epoch", "elapsed_sn", "adim", "durum", "irtifa_m",
    "drone_n", "drone_e", "drone_vn", "drone_ve", "drone_vd",
    "tespit_var", "hata_x_px", "hata_y_px", "piksel_hatasi_px", "merkez_sayaci",
    "kamera_hata_n", "kamera_hata_e", "kamera_yatay_hata_m",
    "kestirim_n", "kestirim_e", "kestirim_vn", "kestirim_ve", "kestirim_hiz_mps",
    "pid_x_p", "pid_x_i", "pid_x_d", "pid_y_p", "pid_y_i", "pid_y_d",
    "ff_ileri", "ff_sag", "komut_ileri", "komut_sag", "komut_vd",
    "ucgen_ret_sayisi", "olay",
]


#_Gorev_CSV_KOLONLAR fonkdan kullanılacak kolonlar alınır ve dosya ismi verilerek csv dosyası oluşturmak için sabitler belirlenir.
# ==============================================================================
# 11) KAYIT
# ==============================================================================
GOREV_KAYDI_AYAR = {
    "csv_dosyasi": "gorev_kaydi.csv",
    "csv_flush_aralik_adim": 20,
    "csv_kolonlar": list(_GOREV_CSV_KOLONLAR),
}


#Analiz için sınırlar ve diğer ayarlar.
# ==============================================================================
# 12) ANALİZ
# ==============================================================================
ANALIZ_AYAR = {
    "son_durdu_uzatma_sn": 120.0,
    "maks_esleme_bosluk_sn": 5.0,
    "maks_inis_hatasi_m": 0.5,
    "sdf_dosyasi": "hareketli_inis.sdf",
    "coklu_hedef_kayit_dosyasi": "coklu_hedef_kaydi.json",
    "ozet_json_dosyasi": "gorev_ozet.json",
    "grafik_yorunge_dosyasi": "grafik_yorunge_2d.png",
    "grafik_hata_dosyasi": "grafik_hata_ve_irtifa.png",
    "grafik_hiz_dosyasi": "grafik_hiz_ve_kestirim.png",
    "grafik_pid_dosyasi": "grafik_pid_bilesenleri.png",
}


def ayarlari_getir():
    """Tüm modül ayarlarının bağımsız kopyasını döner ve elle girilen ROTA noktalarını NED metreye çevirir."""
    takip = copy.deepcopy(TAKIP_AYAR)
    takip.update({
        "kontrolcu_tipi": KONTROLCU_TIPI,
        "pid_x": list(PID_X),
        "pid_y": list(PID_Y),
        "integral_siniri": PID_INTEGRAL_SINIRI,
        "cikis_siniri": PID_CIKIS_SINIRI,
        "merkez_tolerans_px": MERKEZ_TOLERANS_PX,
        "merkez_sabit_kare": MERKEZ_SABIT_KARE,
    })
    hedef = copy.deepcopy(HEDEF_AYAR)
    hedef["hiz_mps"] = HEDEF_HIZ_MPS
    kamera = copy.deepcopy(KAMERA_AYAR)
    tarama = copy.deepcopy(TARAMA_AYAR)
    tarama["rota"] = [list(n) for n in ROTA]
    tarama["hedefler"] = copy.deepcopy(HEDEFLER)

    ok, noktalar_ned = d.rota_lat_lon_ned_cevir(tarama["rota"], tarama["home_lat"], tarama["home_lon"])
    tarama["noktalar_ned"] = noktalar_ned if ok else []

    return {
        "mavlink": copy.deepcopy(MAVLINK_AYAR),
        "ucus": copy.deepcopy(UCUS_AYAR),
        "kamera": kamera,
        "goruntu": copy.deepcopy(GORUNTU_AYAR),
        "tarama": tarama,
        "takip": takip,
        "inis_gorevi": copy.deepcopy(INIS_AYAR),
        "hedef": hedef,
        "anlik_kacis": copy.deepcopy(ANLIK_KACIS_AYAR),
        "senkron": copy.deepcopy(SENKRON_AYAR),
        "kayit": {"csv_dosyasi": hedef["csv_dosyasi"]},
        "gorev_kaydi": copy.deepcopy(GOREV_KAYDI_AYAR),
        "analiz": copy.deepcopy(ANALIZ_AYAR),
    }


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
        "drone_n": "", "drone_e": "", "drone_vn": "", "drone_ve": "", "drone_vd": "",
        "tespit_var": "", "hata_x_px": "", "hata_y_px": "", "piksel_hatasi_px": "", "merkez_sayaci": "",
        "kamera_hata_n": "", "kamera_hata_e": "", "kamera_yatay_hata_m": "",
        "kestirim_n": "", "kestirim_e": "", "kestirim_vn": "", "kestirim_ve": "", "kestirim_hiz_mps": "",
        "pid_x_p": "", "pid_x_i": "", "pid_x_d": "", "pid_y_p": "", "pid_y_i": "", "pid_y_d": "",
        "ff_ileri": "", "ff_sag": "", "komut_ileri": "", "komut_sag": "", "komut_vd": "",
        "ucgen_ret_sayisi": "", "olay": olay,
    }


def dongu_satiri_olustur(epoch, elapsed, adim, dmr, telem, hata_px, hata_ned, kestirim, tespit_var,
                         uygulanan, ucgen_ret_sayisi, olay):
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
        satir["merkez_sayaci"] = dmr["merkez_sayaci"]
        pid = dmr.get("pid")
        if isinstance(pid, dict):
            satir["pid_x_p"] = pid["x_p"]
            satir["pid_x_i"] = pid["x_i"]
            satir["pid_x_d"] = pid["x_d"]
            satir["pid_y_p"] = pid["y_p"]
            satir["pid_y_i"] = pid["y_i"]
            satir["pid_y_d"] = pid["y_d"]
            satir["ff_ileri"] = pid["ff_ileri"]
            satir["ff_sag"] = pid["ff_sag"]
    satir["tespit_var"] = int(tespit_var)
    if tespit_var and hata_px is not None:
        satir["hata_x_px"] = hata_px["hata_x_px"]
        satir["hata_y_px"] = hata_px["hata_y_px"]
        satir["piksel_hatasi_px"] = hata_px["piksel_hatasi_px"]
    if tespit_var and hata_ned is not None:
        satir["kamera_hata_n"] = hata_ned["hata_n_m"]
        satir["kamera_hata_e"] = hata_ned["hata_e_m"]
        satir["kamera_yatay_hata_m"] = hata_ned["yatay_mesafe_m"]
        if kestirim is not None:
            satir["kestirim_n"] = kestirim["hedef_n"]
            satir["kestirim_e"] = kestirim["hedef_e"]
            satir["kestirim_vn"] = kestirim["hedef_vn"]
            satir["kestirim_ve"] = kestirim["hedef_ve"]
            satir["kestirim_hiz_mps"] = kestirim["hedef_hiz_mps"]
    ileri_u, sag_u, vd_u = uygulanan
    satir["komut_ileri"] = ileri_u
    satir["komut_sag"] = sag_u
    satir["komut_vd"] = vd_u
    satir["ucgen_ret_sayisi"] = ucgen_ret_sayisi
    return True, satir


def inis_satiri_yaz(kayit_durumu, kayit_ayar, inis_sonuc, adim, gorev_t0):
    satir = bos_satir_olustur(time.time(), time.monotonic() - gorev_t0, adim, "INIS", "INIS_DISARM")
    satir["irtifa_m"] = inis_sonuc["son_irtifa_m"]
    satir["drone_n"] = inis_sonuc["son_ned"]["x"]
    satir["drone_e"] = inis_sonuc["son_ned"]["y"]
    return kayit_satir_yaz(kayit_durumu, satir, kayit_ayar)


def _sdf_yolunu_bul(sdf_dosyasi):
    if os.path.isfile(sdf_dosyasi):
        return sdf_dosyasi
    betik_ici = os.path.join(os.path.dirname(os.path.abspath(__file__)), sdf_dosyasi)
    if os.path.isfile(betik_ici):
        return betik_ici
    return sdf_dosyasi


def _gz_pose_baglanti_hazirla():
    """Gazebo /world/.../set_pose servisi için Python (gz.transport) veya CLI bağlaması hazırlar."""
    for transport_adi in ("gz.transport13", "gz.transport14", "gz.transport12"):
        try:
            t_mod = importlib.import_module(transport_adi)
        except ImportError:
            continue
        for msgs_adi in ("gz.msgs10", "gz.msgs11", "gz.msgs9"):
            try:
                p_mod = importlib.import_module(msgs_adi + ".pose_pb2")
                b_mod = importlib.import_module(msgs_adi + ".boolean_pb2")
                return True, {
                    "yontem": "python", "node": t_mod.Node(),
                    "Pose": p_mod.Pose, "Boolean": b_mod.Boolean,
                }
            except Exception:
                continue
    gz_yol = shutil.which("gz")
    if gz_yol is not None:
        return True, {"yontem": "cli", "gz_yolu": gz_yol}
    return False, "Gazebo set_pose için gz.transport veya gz CLI bulunamadı"


def _gz_model_konumlandir(gz_bag, dunya_adi, model_adi, enu_x, enu_y, enu_z, timeout_ms=500):
    servis = "/world/" + dunya_adi + "/set_pose"
    son_hata = "denenmedi"
    for deneme in range(3):
        if gz_bag["yontem"] == "python":
            istek = gz_bag["Pose"]()
            istek.name = model_adi
            istek.position.x = float(enu_x)
            istek.position.y = float(enu_y)
            istek.position.z = float(enu_z)
            istek.orientation.w = 1.0
            try:
                ok, yanit = gz_bag["node"].request(
                    servis, istek, gz_bag["Pose"], gz_bag["Boolean"], timeout_ms
                )
                if ok and yanit.data is True:
                    return True, "ONAYLANDI"
                son_hata = "REDDEDILDI_VEYA_TIMEOUT"
            except Exception as hata:
                son_hata = "ISTISNA: " + str(hata)
        else:
            istek_metni = (
                'name: "' + model_adi + '" '
                + "position: {x: " + repr(float(enu_x)) + " y: " + repr(float(enu_y)) + " z: " + repr(float(enu_z)) + "} "
                + "orientation: {x: 0.0 y: 0.0 z: 0.0 w: 1.0}"
            )
            komut = [
                gz_bag["gz_yolu"], "service", "-s", servis,
                "--reqtype", "gz.msgs.Pose", "--reptype", "gz.msgs.Boolean",
                "--timeout", str(timeout_ms), "--req", istek_metni,
            ]
            try:
                sonuc = subprocess.run(komut, capture_output=True, text=True, timeout=5.0)
                if "data: true" in (sonuc.stdout + " " + sonuc.stderr).lower():
                    return True, "ONAYLANDI"
                son_hata = (sonuc.stdout + " " + sonuc.stderr).strip()
            except Exception as hata:
                son_hata = "CLI_ISTISNA: " + str(hata)
        if deneme < 2:
            time.sleep(0.3)
    return False, "SET_POSE_HATASI(" + model_adi + "): " + str(son_hata)


def coklu_senaryo_konumlari_uygula(gz_bag, dunya_adi, hedefler, konum_haritasi_enu, aktif_merkezler_ned):
    """Senaryonun hedef ENU konumlarını Gazebo set_pose ile uygular ve aktif NED merkezlerini günceller."""
    model_harita = {h["ad"]: h.get("sdf_model") for h in hedefler}
    for hedef_ad, (ex, ey, ez) in konum_haritasi_enu.items():
        model_adi = model_harita.get(hedef_ad)
        if not model_adi:
            continue
        ok, mesaj = _gz_model_konumlandir(gz_bag, dunya_adi, model_adi, ex, ey, ez)
        if not ok:
            return False, mesaj
        # Gazebo ENU (x=Doğu, y=Kuzey) -> ArduPilot NED (n=y, e=x)
        aktif_merkezler_ned[hedef_ad] = {"n": float(ey), "e": float(ex)}
    return True, "KONUMLAR_UYGULANDI"


def mavi_hareket_durumu_olustur(aktif, baslangic_enu, hedef_enu, tetik_tur, hiz_mps, model_adi):
    """Mavi karenin düz çizgi boyunca alana girip durmasını yöneten hafif durum sözlüğü."""
    return {
        "aktif": bool(aktif and baslangic_enu is not None and hedef_enu is not None and model_adi),
        "model_adi": model_adi,
        "mevcut_enu": None if baslangic_enu is None else list(baslangic_enu),
        "hedef_enu": None if hedef_enu is None else list(hedef_enu),
        "tetik_tur": int(tetik_tur),
        "hiz_mps": float(hiz_mps),
        "basladi": False,
        "bitti": False,
        "son_t": None,
        "son_gonderim_t": None,
    }


def mavi_hareket_adimi(mh, tur, simdi, gz_bag, dunya_adi, aktif_merkezler_ned, gonderim_aralik_sn=0.1):
    """Mavi hareket açıksa ve tetik turuna gelindiyse mavi kareyi hedef ENU'ya doğru akıcı biçimde taşır."""
    if not mh or not mh["aktif"] or mh["bitti"]:
        return True, ""
    if tur < mh["tetik_tur"]:
        return True, ""

    olay = ""
    if not mh["basladi"]:
        mh["basladi"] = True
        mh["son_t"] = simdi
        mh["son_gonderim_t"] = simdi - gonderim_aralik_sn
        olay = (
            "MAVI_HAREKET_BASLADI(" + str(tuple(round(v, 2) for v in mh["mevcut_enu"]))
            + " -> " + str(tuple(round(v, 2) for v in mh["hedef_enu"]))
            + ", hiz=" + str(mh["hiz_mps"]) + " m/s)"
        )

    dt = max(0.0, min(simdi - mh["son_t"], 0.5))
    mh["son_t"] = simdi

    mx, my, mz = mh["mevcut_enu"]
    hx, hy, hz = mh["hedef_enu"]
    dx = hx - mx
    dy = hy - my
    kalan = math.hypot(dx, dy)
    adim = mh["hiz_mps"] * dt

    if kalan <= adim or kalan <= 0.05:
        mx, my, mz = hx, hy, hz
        mh["mevcut_enu"] = [mx, my, mz]
        mh["bitti"] = True
        ok, mesaj = _gz_model_konumlandir(gz_bag, dunya_adi, mh["model_adi"], mx, my, mz)
        if not ok:
            return False, mesaj
        aktif_merkezler_ned["mavi_kare"] = {"n": float(my), "e": float(mx)}
        olay = "MAVI_HAREKET_TAMAMLANDI_DURDU(ENU=(" + str(round(mx, 2)) + ", " + str(round(my, 2)) + "))"
        return True, olay

    if adim > 0.0:
        mx += (dx / kalan) * adim
        my += (dy / kalan) * adim
        mh["mevcut_enu"] = [mx, my, mz]
        aktif_merkezler_ned["mavi_kare"] = {"n": float(my), "e": float(mx)}

    if simdi - mh["son_gonderim_t"] >= gonderim_aralik_sn:
        mh["son_gonderim_t"] = simdi
        ok, mesaj = _gz_model_konumlandir(gz_bag, dunya_adi, mh["model_adi"], mx, my, mz)
        if not ok:
            return False, mesaj
    return True, olay


def coklu_hedef_kaydi_yaz(kayit_yolu, gorev_sonucu, sonuc, tarama_ayar, analiz_ayar,
                          senaryo_adi="senaryo1", aktif_merkezler_ned=None):
    """Çoklu hedef görevinin her hedefi için tur, WP, kilit->iniş süresi ve iniş konumunu JSON'a yazar."""
    sdf_dosyasi = analiz_ayar.get("sdf_dosyasi", "hareketli_inis.sdf")
    ok_sdf, sdf_modeller = d.sdf_model_merkezleri_oku(_sdf_yolunu_bul(sdf_dosyasi))
    if not ok_sdf:
        sdf_modeller = {}
    aktif_harita = aktif_merkezler_ned if isinstance(aktif_merkezler_ned, dict) else {}

    hedef_raporlari = sonuc.get("hedef_raporlari", {})
    hedef_kayitlari = []
    for h in tarama_ayar.get("hedefler", []):
        ad = h["ad"]
        etiket = h.get("etiket", ad.upper())
        sdf_model = h.get("sdf_model")
        rapor = hedef_raporlari.get(ad, {})
        inildi = bool(rapor.get("inildi"))
        inis_ned = rapor.get("inis_ned") if inildi else None
        gercek_merkez = aktif_harita.get(ad)
        if gercek_merkez is None and sdf_model and sdf_model in sdf_modeller:
            gercek_merkez = {"n": sdf_modeller[sdf_model]["n"], "e": sdf_modeller[sdf_model]["e"]}
        inis_hatasi_m = None
        if inildi and isinstance(inis_ned, dict) and isinstance(gercek_merkez, dict):
            inis_hatasi_m = round(
                math.hypot(inis_ned["n"] - gercek_merkez["n"], inis_ned["e"] - gercek_merkez["e"]),
                _ONDALIK,
            )
        hedef_kayitlari.append({
            "ad": ad,
            "etiket": etiket,
            "sdf_model": sdf_model,
            "inildi": inildi,
            "tur": rapor.get("tur") if inildi else None,
            "wp_no": rapor.get("wp_no") if inildi else None,
            "kilit_inis_sure_sn": rapor.get("kilit_inis_sure_sn") if inildi else None,
            "inis_ned": inis_ned,
            "gercek_merkez_ned": gercek_merkez,
            "sdf_merkez_ned": gercek_merkez,
            "inis_hatasi_m": inis_hatasi_m,
            "landed_state_adi": rapor.get("landed_state_adi") if inildi else None,
        })

    veri_json = {
        "senaryo": senaryo_adi,
        "gorev_sonucu": gorev_sonucu,
        "sdf_dosyasi": sdf_dosyasi,
        "maks_tur": sonuc.get("maks_tur", tarama_ayar.get("maks_tur", 2)),
        "toplam_wp": sonuc.get("toplam_wp", len(tarama_ayar.get("noktalar_ned", []))),
        "hedefler": hedef_kayitlari,
    }
    try:
        with open(kayit_yolu, "w", encoding="utf-8") as dosya:
            json.dump(veri_json, dosya, ensure_ascii=False, indent=2)
    except OSError as hata:
        return False, "COKLU_KAYIT_YAZILAMADI: " + str(hata)
    return True, "YAZILDI(" + kayit_yolu + ")"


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


def canli_ekran_callback_olustur(kamera_durumu, pencere, kamera_ayar, goruntu_ayar):
    """Kalkış, iniş, gimbal ve RTL sırasında canlı kamera penceresini akıcı tutan geri çağrı üretir."""
    bos_tespit = {"hedefler": {}, "reddedilenler": []}

    def yenile(etiket, bilgi=""):
        if kamera_durumu is None or pencere is None or not pencere.get("aktif"):
            return
        with kamera_durumu["kilit"]:
            kare = None if kamera_durumu.get("kare") is None else kamera_durumu["kare"].copy()
        if kare is None:
            return
        hud = ["DURUM: " + str(etiket)]
        if bilgi:
            hud.append(str(bilgi))
        pencere_goster(pencere, kare, bos_tespit, kamera_ayar, goruntu_ayar, hud, False)

    return yenile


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
    telem["yaw_rad"] = telem["attitude"]["yaw"]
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
            and irtifa <= inis_ayar["son_yaklasma_irtifasi_m"] + takip_ayar["irtifa_ust_bant_m"]):
        kaydet("SON-ALCAK", takip_ayar["debug_son_alcak_dosyasi"])
        dbg["son_alcak"] = True
    return True, "DEBUG_ADIMI_TAMAM"


def gorev_dongusu(baglanti, kamera_durumu, takip_ayar, inis_ayar, kamera_ayar, goruntu_ayar, ucus_ayar, mav_ayar,
                  kayit_durumu, kayit_ayar, gorev_t0, tarama_ayar, tetik_yolu, pencere):
    adim_suresi = 1.0 / ucus_ayar["hiz_komut_hz"]
    ondalik = _ONDALIK
    esik_irtifa = takip_ayar["takip_irtifasi_m"] + takip_ayar["irtifa_ust_bant_m"]
    kamera_ic = g.kamera_parametreleri(kamera_ayar)
    baslangic = time.monotonic()
    hedef_zaman = baslangic
    onceki = None
    araliklar = []
    adim = 0
    tespit_sayisi = 0
    ucgen_ret_sayisi = 0
    son_gorulen_kare_no = None
    son_kestirim = None
    min_irtifa = None
    alcak_toplam = 0.0
    alcak_adet = 0
    alcak_maks = 0.0
    telem_kayip_baslangic = None
    inis_hazir = False
    tetik_verildi = False
    son_olcum = None
    dbg = {"yuksek": False, "yuksek_tam": False, "alcak": False, "son_alcak": False, "ok": True}

    ok, kestirici = t.kestirici_olustur()
    if not ok:
        return False, "KESTIRICI_OLUSTURULAMADI: " + str(kestirici)
    ok, dm = d.durum_olustur(tarama_ayar, takip_ayar)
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
        hata_ned = None
        hata_px = None
        tespit_var = False
        yeni_kare = False
        if telem is None:
            if telem_kayip_baslangic is None:
                telem_kayip_baslangic = simdi
            if simdi - telem_kayip_baslangic > inis_ayar["telemetri_kayip_timeout_sn"]:
                return False, "TELEMETRI_KAYBI(" + algi["neden"] + ")"
            ileri, sag, vd = 0.0, 0.0, 0.0
        else:
            telem_kayip_baslangic = None
            irtifa = telem["irtifa_m"]
            alcakta = irtifa <= esik_irtifa
            if min_irtifa is None or irtifa < min_irtifa:
                min_irtifa = irtifa

            olcum = None
            if algi["hazir"]:
                yeni_kare = algi["kare_no"] != son_gorulen_kare_no
                if yeni_kare:
                    son_gorulen_kare_no = algi["kare_no"]
                tespit = algi["tespit"]
                ucgen_ret_sayisi += sum(1 for r in tespit["reddedilenler"] if r["neden"].startswith("UCGEN"))
                ok, mesaj = debug_kaydet_adimi(dbg, algi, tespit, alcakta, irtifa, dm["durum"],
                                               takip_ayar, inis_ayar, goruntu_ayar)
                if not ok:
                    return False, "DEBUG_HATASI: " + str(mesaj)
                tespit_var = tespit["bulundu"]

            if tespit_var:
                hata_x_px = tespit["u"] - kamera_ic["cx"]
                hata_y_px = tespit["v"] - kamera_ic["cy"]
                hata_px = {
                    "hata_x_px": hata_x_px,
                    "hata_y_px": hata_y_px,
                    "piksel_hatasi_px": math.hypot(hata_x_px, hata_y_px),
                }
                ok, hata_ned = g.pikselden_ned_hataya(tespit["u"], tespit["v"], irtifa, telem["attitude"], kamera_ayar)
                if not ok:
                    return False, "PIKSEL_NED_HATASI: " + str(hata_ned)
                olcum = (telem["ned"]["x"] + hata_ned["hata_n_m"], telem["ned"]["y"] + hata_ned["hata_e_m"])
                son_olcum = olcum
                if yeni_kare or son_kestirim is None:
                    ok, kestirim = t.kestirici_guncelle(kestirici, olcum[0], olcum[1], algi["kare_zaman"], takip_ayar)
                    if not ok:
                        return False, "KESTIRICI_HATASI: " + str(kestirim)
                    son_kestirim = kestirim
                tespit_sayisi += 1
                if alcakta:
                    alcak_toplam += hata_ned["yatay_mesafe_m"]
                    alcak_adet += 1
                    alcak_maks = max(alcak_maks, hata_ned["yatay_mesafe_m"])

            olcum_zaman = algi["kare_zaman"] if algi["hazir"] else simdi
            ok, dmr = d.durum_adimi_isle(
                dm, tespit_var, hata_px, olcum, son_kestirim, telem, simdi,
                inis_ayar, takip_ayar, tarama_ayar, ucus_ayar, olcum_zaman, yeni_kare=yeni_kare,
            )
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
            ileri, sag, vd = dmr["ileri"], dmr["sag"], dmr["vd"]

            if algi["hazir"]:
                hedef_hizi = "-" if (not tespit_var or son_kestirim is None) else str(round(son_kestirim["hedef_hiz_mps"], ondalik))
                uyari_aktif = dmr["durum"] == "KAYIP_KURTARMA" or dmr["rtl_gerekli"]
                px_metni = "-" if hata_px is None else str(round(hata_px["piksel_hatasi_px"], 1)) + " px"
                m_metni = "-" if hata_ned is None else str(round(hata_ned["yatay_mesafe_m"], ondalik)) + " m"
                hud = [
                    "DURUM: " + dmr["durum"] + " [" + takip_ayar["kontrolcu_tipi"] + "] | h=" + str(round(irtifa, ondalik)) + " m",
                    "HATA: " + px_metni + " (" + m_metni + ") | KARE: "
                    + str(dmr["merkez_sayaci"]) + "/" + str(takip_ayar["merkez_sabit_kare"])
                    + " | HEDEF: " + hedef_hizi + " m/s",
                    dmr["neden"],
                ]
                if uyari_aktif:
                    hud.append("UYARI: HEDEF KAYIP")
                ok, mesaj = pencere_goster(pencere, algi["kare"], algi["tespit"], kamera_ayar, goruntu_ayar, hud,
                                           uyari_aktif)
                if not ok:
                    print("[UYARI] " + mesaj)

        ok, uygulanan = b.hiz_komutu_gonder(baglanti, ileri, sag, vd, ucus_ayar)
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
        ok, satir = dongu_satiri_olustur(
            time.time(), simdi - gorev_t0, adim, dmr, telem, hata_px, hata_ned, son_kestirim,
            tespit_var, uygulanan, ucgen_ret_sayisi, olay,
        )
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
            ileri_u, sag_u, vd_u = uygulanan
            if dmr is not None:
                px_metni = "-" if hata_px is None else str(round(hata_px["piksel_hatasi_px"], 1)) + "px"
                durum_metni = (dmr["durum"] + " h=" + str(round(telem["irtifa_m"], ondalik))
                               + " hata=" + px_metni + " | " + dmr["neden"])
            else:
                durum_metni = "TELEMETRI_YOK"
            print("[ADIM " + str(adim) + "] " + durum_metni + " ileri=" + str(round(ileri_u, ondalik))
                  + " sag=" + str(round(sag_u, ondalik)) + " vd=" + str(round(vd_u, ondalik)))
        adim += 1

        if dmr is not None and dmr["inis_hazir"]:
            print("[INIS-ONAY] GORSEL DOGRULAMALI - KOR INIS DEGIL (~1 m irtifa, merkezde "
                  + str(takip_ayar["merkez_sabit_kare"]) + " sabit kare, drone hızı düşük; doğrudan LAND)")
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


def coklu_tarama_dongusu(baglanti, kamera_durumu, takip_ayar, inis_ayar, kamera_ayar, goruntu_ayar, ucus_ayar, mav_ayar,
                         kayit_durumu, kayit_ayar, gorev_t0, tarama_ayar, pencere, senaryo_ctx=None,
                         ekran_guncelle=None):
    """
    Çoklu hedef otonom tarama ve iniş döngüsü:
    - HEDEFLER dizisindeki her hedefi 2 turluk ROTA üzerinde arar (her WP'de 3 sn bekleme).
    - Ara hedeflere PID_X/PID_Y ile görsel iniş yapar, GUIDED modda disarm olmadan yere temas eder,
      tekrar tarama irtifasına yükselir, son kaldığı waypoint'e dönüp rotaya devam eder.
    - Son hedefe PID_X/PID_Y ile indikten sonra son_inis_hazir=True (LAND + disarm, RTL YOK) döner.
    - 2 tur bittiğinde eksik hedef kalırsa rtl_gerekli=True, gorev_sonucu="KISMİ" döner.
    """
    adim_suresi = 1.0 / ucus_ayar["hiz_komut_hz"]
    ondalik = _ONDALIK
    kamera_ic = g.kamera_parametreleri(kamera_ayar)
    min_tespit_irtifa = kamera_ayar["platform_yuksekligi_m"] + kamera_ayar["min_etkili_irtifa_m"] + 0.05
    hedefler = tarama_ayar["hedefler"]

    baslangic = time.monotonic()
    hedef_zaman = baslangic
    onceki = None
    araliklar = []
    adim = 0
    ucgen_ret_sayisi = 0
    son_gorulen_kare_no = None
    telem_kayip_baslangic = None
    gorev_sonucu = None
    son_inis_hazir = False
    rtl_gerekli = False
    kalkis_baslangic = None

    ok, cg = d.coklu_gorev_olustur(tarama_ayar, takip_ayar, hedefler)
    if not ok:
        return False, "COKLU_GOREV_OLUSTURULAMADI: " + str(cg)

    while time.monotonic() - baslangic < inis_ayar["gorev_timeout_sn"]:
        if adim >= inis_ayar["gorev_maks_adim"]:
            return False, "GOREV_MAKS_ADIM_ASILDI"
        simdi = time.monotonic()
        if onceki is not None:
            araliklar.append(simdi - onceki)
        onceki = simdi

        ok, telem = b.telemetri_guncelle(baglanti, mav_ayar)
        dmr = None
        coklu = None
        kare_bilgi = None
        yeni_kare = False
        hata_ned_aktif = None
        if not ok:
            if telem_kayip_baslangic is None:
                telem_kayip_baslangic = simdi
            if simdi - telem_kayip_baslangic > inis_ayar["telemetri_kayip_timeout_sn"]:
                return False, "TELEMETRI_KAYBI(" + str(telem) + ")"
            telem = None
            ileri, sag, vd = 0.0, 0.0, 0.0
            b._ekran_tazele(ekran_guncelle, "TELEMETRI_BEKLENIYOR", "")
        else:
            telem_kayip_baslangic = None
            telem["yaw_rad"] = telem["attitude"]["yaw"]
            irtifa = telem["irtifa_m"]

            ok_k, kare_res = g.en_guncel_kare_al(kamera_durumu, kamera_ayar)
            konumlar_ned = {}
            hata_ned_harita = {}
            tespit_yapilabilir = irtifa > min_tespit_irtifa and cg["durum"] not in ("GUIDED_INIS", "GUIDED_KALKIS")
            if ok_k:
                kare_bilgi = kare_res
                yeni_kare = kare_bilgi["kare_no"] != son_gorulen_kare_no
                if yeni_kare:
                    son_gorulen_kare_no = kare_bilgi["kare_no"]
                if tespit_yapilabilir:
                    ok_t, coklu = g.coklu_hedef_tespit_et(
                        kare_bilgi["kare"], goruntu_ayar, irtifa, kamera_ayar, hedefler=hedefler
                    )
                    if not ok_t:
                        return False, "TESPIT_HATASI: " + str(coklu)
                    ucgen_ret_sayisi += sum(1 for r in coklu["reddedilenler"] if r["neden"].startswith("UCGEN"))
                    for h_ad, hd in coklu["hedefler"].items():
                        if hd["bulundu"]:
                            ok_n, h_ned = g.pikselden_ned_hataya(hd["u"], hd["v"], irtifa, telem["attitude"], kamera_ayar)
                            if ok_n:
                                hata_ned_harita[h_ad] = h_ned
                                konumlar_ned[h_ad] = (
                                    round(telem["ned"]["x"] + h_ned["hata_n_m"], ondalik),
                                    round(telem["ned"]["y"] + h_ned["hata_e_m"], ondalik),
                                )

            olcum_zaman = kare_bilgi["zaman"] if kare_bilgi is not None else simdi
            ok_d, dmr = d.coklu_gorev_adimi(
                cg, telem, coklu, simdi, yeni_kare, tarama_ayar, takip_ayar,
                inis_ayar, ucus_ayar, kamera_ic, konumlar_ned=konumlar_ned, olcum_zaman=olcum_zaman,
            )
            if not ok_d:
                return False, "DURUM_HATASI: " + str(dmr)
            if dmr["aktif_hedef"] is not None:
                hata_ned_aktif = hata_ned_harita.get(dmr["aktif_hedef"])
            for ev in dmr["olaylar"]:
                etiket_on = "[DURUM] " if " -> " in ev else "[TARAMA] "
                print(etiket_on + ev)
            if isinstance(senaryo_ctx, dict) and senaryo_ctx.get("mavi_hareket") is not None:
                ok_mh, mh_olay = mavi_hareket_adimi(
                    senaryo_ctx["mavi_hareket"], dmr["tur"], simdi,
                    senaryo_ctx["gz_bag"], senaryo_ctx["dunya_adi"], senaryo_ctx["aktif_merkezler_ned"],
                )
                if not ok_mh:
                    return False, "MAVI_HAREKET_HATASI: " + str(mh_olay)
                if mh_olay:
                    print("[MAVI-HAREKET] " + mh_olay)
            ileri, sag, vd = dmr["ileri"], dmr["sag"], dmr["vd"]

            if dmr["ara_inis_hazir"]:
                aktif_ad = dmr["aktif_hedef"]
                print("[ARA-INIS] Hedef (" + str(aktif_ad) + ") üzerinde LAND başlatılıyor (landed_state doğrulamalı)...")
                ok_ai, ai_sonuc = d.platforma_in_ve_dogrula(
                    baglanti, inis_ayar, ucus_ayar, mav_ayar, ekran_guncelle=ekran_guncelle,
                )
                if not ok_ai:
                    print("[ARA-INIS] False | " + str(ai_sonuc))
                    return False, "ARA_INIS_HATASI(" + str(aktif_ad) + "): " + str(ai_sonuc)
                inis_bitti_t = time.monotonic()
                ok_rk, rapor = d.coklu_hedef_inis_kaydet(cg, aktif_ad, ai_sonuc, inis_bitti_t)
                sure_str = "-" if (not ok_rk or rapor.get("kilit_inis_sure_sn") is None) else str(rapor["kilit_inis_sure_sn"]) + " sn"
                print(
                    "[ARA-INIS] True | LANDED_STATE=" + str(ai_sonuc.get("landed_state_adi"))
                    + " | armed=" + str(ai_sonuc.get("armed"))
                    + " | irtifa=" + str(round(ai_sonuc["son_irtifa_m"], ondalik))
                    + " m | kilit->inis=" + sure_str
                )
                b.ekranli_bekle(1.0, ekran_guncelle, "ARA_INIS_TAMAM", "hedef=" + str(aktif_ad) + " | yeniden kalkis hazirlaniyor")
                print("[ARA-KALKIS] Tekrar GUIDED + ARM + " + str(tarama_ayar["irtifa_m"]) + " m kalkış başlatılıyor...")
                ok_ak, ak_mesaj = b.kalkis_yap(
                    baglanti, tarama_ayar["irtifa_m"], ucus_ayar, mav_ayar, ekran_guncelle=ekran_guncelle,
                )
                print("[ARA-KALKIS] " + str(ok_ak) + " | " + str(ak_mesaj))
                if not ok_ak:
                    return False, "ARA_KALKIS_HATASI(" + str(aktif_ad) + "): " + str(ak_mesaj)
                ok_ag, ag_mesaj = b.gimbal_egim_ayarla_ve_dogrula(
                    baglanti, takip_ayar["gimbal_pitch_deg"], mav_ayar,
                    yerlesme_sn=takip_ayar["gimbal_yerlesme_suresi_sn"],
                    ekran_guncelle=ekran_guncelle,
                )
                print("[ARA-GIMBAL] " + str(ok_ag) + " | " + str(ag_mesaj))
                if not ok_ag:
                    return False, "ARA_GIMBAL_HATASI(" + str(aktif_ad) + "): " + str(ag_mesaj)
                ok_tm, tm_olaylar = d.coklu_ara_inis_tamamla(cg, time.monotonic())
                if not ok_tm:
                    return False, "ARA_INIS_TAMAMLAMA_HATASI: " + str(tm_olaylar)
                for ev in tm_olaylar:
                    etiket_on = "[DURUM] " if " -> " in ev else "[TARAMA] "
                    print(etiket_on + ev)
                onceki = time.monotonic()
                hedef_zaman = onceki
                continue

            if dmr["durum"] == "GUIDED_KALKIS":
                if kalkis_baslangic is None:
                    kalkis_baslangic = simdi
                if telem.get("armed") is False or (simdi - kalkis_baslangic >= 3.0 and irtifa < 0.6):
                    print("[KALKIS-YEDEK] GUIDED tırmanış yerden ayrılmadı, NAV_TAKEOFF başlatılıyor...")
                    ok_yk, yk_mesaj = b.kalkis_yap(
                        baglanti, tarama_ayar["irtifa_m"], ucus_ayar, mav_ayar, ekran_guncelle=ekran_guncelle,
                    )
                    print("[KALKIS-YEDEK] " + str(ok_yk) + " | " + str(yk_mesaj))
                    if not ok_yk:
                        return False, "YEDEK_KALKIS_HATASI: " + str(yk_mesaj)
                    ok_yg, yg_mesaj = b.gimbal_egim_ayarla_ve_dogrula(
                        baglanti, takip_ayar["gimbal_pitch_deg"], mav_ayar,
                        yerlesme_sn=takip_ayar["gimbal_yerlesme_suresi_sn"],
                        ekran_guncelle=ekran_guncelle,
                    )
                    print("[GIMBAL-YEDEK] " + str(ok_yg) + " | " + str(yg_mesaj))
                    kalkis_baslangic = None
                    onceki = time.monotonic()
                    hedef_zaman = onceki
                    ileri, sag, vd = 0.0, 0.0, 0.0
            else:
                kalkis_baslangic = None

            if kare_bilgi is not None:
                cizim_tespit = coklu if coklu is not None else {"hedefler": {}, "reddedilenler": []}
                tamam_metni = str(len(dmr["tamamlanan"])) + "/" + str(dmr["toplam_hedef"])
                aktif_metni = "-" if dmr["aktif_hedef"] is None else str(dmr["aktif_hedef"])
                hud = [
                    "DURUM: " + dmr["durum"] + " | TUR " + str(dmr["tur"]) + "/" + str(dmr["maks_tur"])
                    + " | WP " + str(dmr["wp_no"]) + "/" + str(dmr["toplam_wp"])
                    + " | h=" + str(round(irtifa, ondalik)) + " m",
                    "HEDEFLER: " + tamam_metni + " | AKTIF: " + aktif_metni
                    + " | KARE: " + str(dmr["merkez_sayaci"]) + "/" + str(takip_ayar["merkez_sabit_kare"]),
                    dmr["neden"],
                ]
                uyari = dmr["durum"] == "HEDEF_KAYIP" or dmr["rtl_gerekli"]
                ok_p, p_mesaj = pencere_goster(pencere, kare_bilgi["kare"], cizim_tespit, kamera_ayar, goruntu_ayar, hud, uyari)
                if not ok_p:
                    print("[UYARI] " + p_mesaj)

        ok, uygulanan = b.hiz_komutu_gonder(baglanti, ileri, sag, vd, ucus_ayar)
        if not ok:
            return False, "HIZ_KOMUTU_HATASI: " + str(uygulanan)

        olay = ";".join(dmr["olaylar"]) if dmr is not None else "TELEMETRI_YOK"
        tespit_var = bool(coklu is not None and any(hd["bulundu"] for hd in coklu["hedefler"].values()))
        hata_px_kayit = dmr["hata_px"] if dmr is not None else None
        ok_s, satir = dongu_satiri_olustur(
            time.time(), simdi - gorev_t0, adim, dmr, telem, hata_px_kayit, hata_ned_aktif, None,
            tespit_var, uygulanan, ucgen_ret_sayisi, olay,
        )
        if not ok_s:
            return False, "KAYIT_SATIRI_OLUSTURULAMADI: " + str(satir)
        ok_y, y_mesaj = kayit_satir_yaz(kayit_durumu, satir, kayit_ayar)
        if not ok_y:
            return False, "KAYIT_HATASI: " + y_mesaj

        if adim % inis_ayar["ilerleme_log_aralik_adim"] == 0:
            ileri_u, sag_u, vd_u = uygulanan
            if dmr is not None:
                hedef_ozet = str(len(dmr["tamamlanan"])) + "/" + str(dmr["toplam_hedef"])
                durum_metni = (
                    dmr["durum"] + " | " + dmr["neden"]
                    + " | h=" + str(round(telem["irtifa_m"], ondalik))
                    + "m | hedef=" + hedef_ozet
                )
            else:
                durum_metni = "TELEMETRI_YOK"
            print("[ADIM " + str(adim) + "] " + durum_metni + " ileri=" + str(round(ileri_u, ondalik))
                  + " sag=" + str(round(sag_u, ondalik)) + " vd=" + str(round(vd_u, ondalik)))
        adim += 1

        if dmr is not None and dmr["bitti"]:
            gorev_sonucu = dmr["gorev_sonucu"]
            son_inis_hazir = dmr["son_inis_hazir"]
            rtl_gerekli = dmr["rtl_gerekli"]
            break

        hedef_zaman += adim_suresi
        kalan = hedef_zaman - time.monotonic()
        if kalan > 0:
            time.sleep(kalan)
        else:
            hedef_zaman = time.monotonic()

    sure = time.monotonic() - baslangic
    if gorev_sonucu is None:
        return False, "GOREV_TIMEOUT(durum=" + cg["durum"] + ", tur=" + str(cg["tur"]) + ", wp=" + str(cg["wp_indeks"] + 1) + ")"
    ortalama_hz = (len(araliklar) / sum(araliklar)) if (len(araliklar) > 0 and sum(araliklar) > 0) else 0.0
    return True, {
        "gorev_sonucu": gorev_sonucu,
        "son_inis_hazir": son_inis_hazir,
        "rtl_gerekli": rtl_gerekli,
        "hedefler": list(cg["hedefler"]),
        "hedef_etiketleri": dict(cg["hedef_etiketleri"]),
        "tamamlanan": list(cg["tamamlanan"]),
        "son_aktif_hedef": cg["aktif_hedef"],
        "hedef_konumlari_ned": dict(cg["hedef_konumlari_ned"]),
        "hedef_raporlari": copy.deepcopy(cg["hedef_raporlari"]),
        "son_hedef_ned": (cg["son_hedef_n"], cg["son_hedef_e"]) if cg["son_hedef_n"] is not None else None,
        "gecmis": list(cg["gecmis"]),
        "tur": cg["tur"],
        "maks_tur": tarama_ayar.get("maks_tur", 2),
        "wp_no": min(cg["wp_indeks"] + 1, len(tarama_ayar["noktalar_ned"])),
        "toplam_wp": len(tarama_ayar["noktalar_ned"]),
        "ortalama_hz": ortalama_hz,
        "ucgen_ret_gozlemi": ucgen_ret_sayisi,
        "sure_sn": sure,
        "adim": adim,
    }


def gorev_adimlari(baglanti, kamera_durumu, mav, ucus, kamera, goruntu, takip_ayar, inis_ayar, kayit_ayar,
                   kayit_durumu, tarama_ayar, tetik_yolu, pencere, durum, analiz_ayar=None, senaryo_ctx=None,
                   ekran_guncelle=None):
    durum["ucus_basladi"] = True
    gorev_t0 = time.monotonic()

    kalkis_irtifa = tarama_ayar["irtifa_m"] if tarama_ayar.get("coklu_hedef_modu") else takip_ayar["baslangic_irtifasi_m"]
    ok, mesaj = b.kalkis_yap(baglanti, kalkis_irtifa, ucus, mav, ekran_guncelle=ekran_guncelle)
    print("[KALKIS] " + str(ok) + " | " + str(mesaj))
    if not ok:
        return "BAŞARISIZ"

    ok, mesaj = b.gimbal_egim_ayarla_ve_dogrula(
        baglanti, takip_ayar["gimbal_pitch_deg"], mav,
        yerlesme_sn=takip_ayar["gimbal_yerlesme_suresi_sn"],
        ekran_guncelle=ekran_guncelle,
    )
    print("[GIMBAL] " + str(ok) + " | " + str(mesaj))
    if not ok:
        return "BAŞARISIZ"

    if tarama_ayar.get("coklu_hedef_modu"):
        ok, sonuc = coklu_tarama_dongusu(
            baglanti, kamera_durumu, takip_ayar, inis_ayar, kamera, goruntu, ucus, mav,
            kayit_durumu, kayit_ayar, gorev_t0, tarama_ayar, pencere, senaryo_ctx=senaryo_ctx,
            ekran_guncelle=ekran_guncelle,
        )
        if not ok:
            print("[GOREV] False | " + str(sonuc))
            return "BAŞARISIZ"
        ondalik = _ONDALIK
        aksiyon = "SON HEDEF LAND" if sonuc["son_inis_hazir"] else "RTL"
        print("[GOREV] COKLU HEDEF GOREVI -> " + sonuc["gorev_sonucu"] + " (" + aksiyon + ")")
        print("  Tur / Waypoint             : TUR " + str(sonuc["tur"]) + "/" + str(sonuc["maks_tur"])
              + " | WP " + str(sonuc["wp_no"]) + "/" + str(sonuc["toplam_wp"]))
        print("  Tamamlanan hedefler        : " + str(len(sonuc["tamamlanan"])) + "/" + str(len(sonuc["hedefler"])))
        for h_ad in sonuc["hedefler"]:
            etiket = sonuc["hedef_etiketleri"].get(h_ad, h_ad)
            if h_ad in sonuc["tamamlanan"]:
                konum = sonuc["hedef_konumlari_ned"].get(h_ad)
                print("    - " + etiket + " (" + h_ad + ") : TAMAMLANDI " + str(konum))
            else:
                print("    - " + etiket + " (" + h_ad + ") : BULUNAMADI")
        print("  Durum geçişleri            :")
        for gecis in sonuc["gecmis"]:
            print("    t=" + str(round(gecis["zaman"], ondalik)) + " " + gecis["kimden"] + " -> " + gecis["kime"]
                  + " (" + gecis["mesaj"] + ")")
        print("  Ortalama komut Hz          : " + str(round(sonuc["ortalama_hz"], ondalik)))
        print("  Üçgen reddi                : " + str(sonuc["ucgen_ret_gozlemi"]))
        print("  Süre (sn) / adım           : " + str(round(sonuc["sure_sn"], ondalik)) + " / " + str(sonuc["adim"]))

        if sonuc["son_inis_hazir"]:
            print("[INIS-ONAY] Son hedef üzerinde görsel doğrulamalı LAND başlatılıyor (RTL yok)")
            ok_inis, inis_sonuc = d.platforma_in_ve_dogrula(
                baglanti, inis_ayar, ucus, mav, ekran_guncelle=ekran_guncelle,
            )
            if not ok_inis:
                print("[INIS] False | " + str(inis_sonuc))
                return "BAŞARISIZ"
            son_inis_t = time.monotonic()
            son_ad = sonuc.get("son_aktif_hedef")
            if son_ad is not None:
                rapor = sonuc["hedef_raporlari"].get(son_ad)
                if rapor is None:
                    rapor = {"ad": son_ad, "tur": sonuc["tur"], "wp_no": sonuc["wp_no"], "kilit_t": son_inis_t}
                    sonuc["hedef_raporlari"][son_ad] = rapor
                rapor["inildi"] = True
                rapor["inis_t"] = son_inis_t
                kilit_t = rapor.get("kilit_t")
                rapor["kilit_inis_sure_sn"] = None if kilit_t is None else round(max(0.0, son_inis_t - kilit_t), ondalik)
                rapor["inis_ned"] = {
                    "n": inis_sonuc["son_ned"]["x"],
                    "e": inis_sonuc["son_ned"]["y"],
                    "irtifa_m": inis_sonuc["son_irtifa_m"],
                }
                rapor["landed_state_adi"] = inis_sonuc.get("landed_state_adi")
            print(
                "[INIS] True | SON HEDEFTE LANDED_STATE=" + str(inis_sonuc.get("landed_state_adi"))
                + " + DISARM + IRTIFA DOGRULANDI"
            )
            if sonuc["son_hedef_ned"] is not None:
                ok_m, mesafe = disarm_mesafeleri(inis_sonuc["son_ned"], sonuc["son_hedef_ned"], (None, None))
                if ok_m and mesafe["olcum_mesafe_m"] is not None:
                    print("[DISARM-MESAFE] son hedef merkezine yatay mesafe: "
                          + str(round(mesafe["olcum_mesafe_m"], ondalik)) + " m")
            print("  Son iniş NED (x, y)        : (" + str(round(inis_sonuc["son_ned"]["x"], ondalik)) + ", "
                  + str(round(inis_sonuc["son_ned"]["y"], ondalik)) + ") m")
            print("  Son irtifa                 : " + str(round(inis_sonuc["son_irtifa_m"], ondalik)) + " m")
            print("  İniş süresi                : " + str(round(inis_sonuc["inis_sure_sn"], ondalik)) + " sn")
            durum["gorev_yere_indi"] = True
            ok_k, k_mesaj = inis_satiri_yaz(kayit_durumu, kayit_ayar, inis_sonuc, sonuc["adim"], gorev_t0)
            print("[KAYIT-INIS] " + str(ok_k) + " | " + k_mesaj)
            if not ok_k:
                return "BAŞARISIZ"
            if analiz_ayar is not None:
                kayit_yolu = analiz_ayar.get("coklu_hedef_kayit_dosyasi", "coklu_hedef_kaydi.json")
                s_adi = senaryo_ctx["senaryo_adi"] if isinstance(senaryo_ctx, dict) else "senaryo1"
                aktif_m = senaryo_ctx["aktif_merkezler_ned"] if isinstance(senaryo_ctx, dict) else None
                ok_ck, ck_mesaj = coklu_hedef_kaydi_yaz(
                    kayit_yolu, "BAŞARILI", sonuc, tarama_ayar, analiz_ayar,
                    senaryo_adi=s_adi, aktif_merkezler_ned=aktif_m,
                )
                print("[KAYIT-COKLU] " + str(ok_ck) + " | " + ck_mesaj)
            return "BAŞARILI"

        if analiz_ayar is not None:
            kayit_yolu = analiz_ayar.get("coklu_hedef_kayit_dosyasi", "coklu_hedef_kaydi.json")
            s_adi = senaryo_ctx["senaryo_adi"] if isinstance(senaryo_ctx, dict) else "senaryo1"
            aktif_m = senaryo_ctx["aktif_merkezler_ned"] if isinstance(senaryo_ctx, dict) else None
            ok_ck, ck_mesaj = coklu_hedef_kaydi_yaz(
                kayit_yolu, sonuc["gorev_sonucu"], sonuc, tarama_ayar, analiz_ayar,
                senaryo_adi=s_adi, aktif_merkezler_ned=aktif_m,
            )
            print("[KAYIT-COKLU] " + str(ok_ck) + " | " + ck_mesaj)

        rtl_ok, rtl_mesaj = b.guvenli_rtl(baglanti, ucus, mav, ekran_guncelle=ekran_guncelle)
        print("[RTL] " + str(rtl_ok) + " | " + str(rtl_mesaj))
        if not rtl_ok:
            return "BAŞARISIZ"
        durum["gorev_yere_indi"] = True
        return sonuc["gorev_sonucu"]

    ok, sonuc = gorev_dongusu(baglanti, kamera_durumu, takip_ayar, inis_ayar, kamera, goruntu, ucus, mav,
                              kayit_durumu, kayit_ayar, gorev_t0, tarama_ayar, tetik_yolu, pencere)
    if not ok:
        print("[GOREV] False | " + str(sonuc))
        return "BAŞARISIZ"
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

    ok, sonuc = d.platforma_in_ve_dogrula(baglanti, inis_ayar, ucus, mav, ekran_guncelle=ekran_guncelle)
    if not ok:
        print("[INIS] False | " + str(sonuc))
        return "BAŞARISIZ"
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
        return "BAŞARISIZ"
    return "BAŞARILI"


def gorev_calistir(mav, ucus, kamera, goruntu, takip_ayar, inis_ayar, kayit_ayar, tarama_ayar, senkron_ayar, hedef_ayar,
                   analiz_ayar=None):
    kaynak = {"baglanti": None, "kamera": None, "kayit": None, "surec": None, "pencere": None}
    durum = {"ucus_basladi": False, "gorev_yere_indi": False}
    sonuc = "BAŞARISIZ"
    try:
        ok, veri = b.mavlink_baglan(mav)
        if not ok:
            print("[HATA] MAVLink bağlantısı kurulamadı: " + str(veri))
            return "BAŞARISIZ"
        kaynak["baglanti"] = veri
        print("[BAGLANTI] True | iki istemci heartbeat ve taze telemetri ile doğrulandı")

        ok, veri = g.kamera_baslat(kamera)
        if not ok:
            print("[HATA] Kamera başlatılamadı: " + str(veri))
            return "BAŞARISIZ"
        kaynak["kamera"] = veri
        print("[KAMERA] True | ilk geçerli kare alındı (" + veri["ayrinti"] + ")")

        ok, veri = pencere_baslat(goruntu)
        kaynak["pencere"] = veri
        print("[PENCERE] " + ("True" if veri["aktif"] else "KAPALI") + " | " + veri["neden"])
        ekran_cb = canli_ekran_callback_olustur(kaynak["kamera"], kaynak["pencere"], kamera, goruntu)
        ekran_cb("HAZIRLIK", "kamera ve pencere acildi")

        ok, veri = kayit_baslat(kayit_ayar)
        if not ok:
            print("[HATA] Görev kaydı başlatılamadı: " + str(veri))
            return "BAŞARISIZ"
        kaynak["kayit"] = veri
        print("[KAYIT] True | " + kayit_ayar["csv_dosyasi"] + " açıldı")

        senaryo_ctx = None
        if tarama_ayar.get("coklu_hedef_modu"):
            s_adi = hedef_ayar.get("senaryo")
            if s_adi not in COKLU_SENARYOLAR:
                s_adi = "senaryo1"
            s_tanim = COKLU_SENARYOLAR[s_adi]
            ok_gz, gz_bag = _gz_pose_baglanti_hazirla()
            if not ok_gz:
                print("[HATA] Çoklu hedef senaryosu için Gazebo set_pose başlatılamadı: " + str(gz_bag))
                return "BAŞARISIZ"
            aktif_merkezler_ned = {}
            dunya_adi = hedef_ayar.get("dunya_adi", HEDEF_AYAR["dunya_adi"])
            ok_k, k_mesaj = coklu_senaryo_konumlari_uygula(
                gz_bag, dunya_adi, tarama_ayar.get("hedefler", []),
                s_tanim["baslangic_enu"], aktif_merkezler_ned,
            )
            if not ok_k:
                print("[HATA] Senaryo hedef konumları uygulanamadı (kalkış yapılmadı): " + str(k_mesaj))
                return "BAŞARISIZ"
            mavi_hareket_secim = hedef_ayar.get("mavi_hareket")
            if mavi_hareket_secim is None:
                mavi_hareket_secim = MAVI_HAREKET_AKTIF
            if mavi_hareket_secim is None:
                mavi_hareket_secim = bool(s_tanim.get("mavi_hareket", False))
            mavi_model = next((h.get("sdf_model") for h in tarama_ayar.get("hedefler", []) if h["ad"] == "mavi_kare"), None)
            mavi_baslangic = s_tanim["baslangic_enu"].get("mavi_kare")
            mavi_hedef = s_tanim.get("mavi_hedef_enu")
            if mavi_hareket_secim and mavi_hedef is None and mavi_baslangic is not None:
                mavi_hedef = (mavi_baslangic[0] - 10.0, mavi_baslangic[1], mavi_baslangic[2])
            mavi_hareket = mavi_hareket_durumu_olustur(
                mavi_hareket_secim, mavi_baslangic, mavi_hedef,
                s_tanim.get("mavi_tetik_tur", 2), MAVI_HAREKET_HIZ_MPS, mavi_model,
            )
            senaryo_ctx = {
                "senaryo_adi": s_adi,
                "gz_bag": gz_bag,
                "dunya_adi": dunya_adi,
                "mavi_hareket": mavi_hareket,
                "aktif_merkezler_ned": aktif_merkezler_ned,
            }
            hedef_adlari = ", ".join(h.get("etiket", h["ad"]) for h in tarama_ayar.get("hedefler", []))
            print("[SENARYO] " + s_adi + " | " + s_tanim["aciklama"])
            print("[SENARYO-KONUM] baslangic_enu=" + str(s_tanim["baslangic_enu"])
                  + " | mavi_hareket=" + ("ACIK" if mavi_hareket["aktif"] else "KAPALI")
                  + (" -> " + str(mavi_hedef) + " (tur " + str(mavi_hareket["tetik_tur"]) + ")" if mavi_hareket["aktif"] else ""))
            print("[HEDEF] Çoklu hedef iniş/tarama modu (" + str(len(tarama_ayar.get("hedefler", [])))
                  + " hedef: " + hedef_adlari + " | hedef_hareket.py başlatılmadı)")
        elif hedef_ayar["harici"]:
            print("[HEDEF] --harici-hedef: hedef_hareket.py bu süreç tarafından başlatılmadı")
        else:
            ok, veri = alt_surec_baslat(senkron_ayar, hedef_ayar["senaryo"], hedef_ayar["csv_yolu"])
            if not ok:
                print("[HATA] Platform alt süreci başlatılamadı (kalkış yapılmadı): " + str(veri))
                return "BAŞARISIZ"
            kaynak["surec"] = veri
            ok, mesaj = alt_surec_hazir_bekle(veri, hedef_ayar["csv_yolu"], senkron_ayar)
            if not ok:
                print("[HATA] Platform alt süreci hazır değil (kalkış yapılmadı): " + mesaj)
                return "BAŞARISIZ"
            print("[HEDEF] True | " + mesaj + " | senaryo=" + hedef_ayar["senaryo"] + " (tetik bekliyor)")

        sonuc = gorev_adimlari(kaynak["baglanti"], kaynak["kamera"], mav, ucus, kamera, goruntu, takip_ayar, inis_ayar,
                               kayit_ayar, kaynak["kayit"], tarama_ayar, senkron_ayar["tetik_dosyasi"],
                               kaynak["pencere"], durum, analiz_ayar=analiz_ayar, senaryo_ctx=senaryo_ctx,
                               ekran_guncelle=ekran_cb)
    except KeyboardInterrupt:
        print("[UYARI] Ctrl+C: güvenli RTL'ye geçiliyor")
        sonuc = "BAŞARISIZ"
    except Exception as hata:
        print("[HATA] Beklenmeyen istisna: " + str(hata))
        sonuc = "BAŞARISIZ"
    finally:
        if kaynak["baglanti"] is not None and durum["ucus_basladi"] and not durum["gorev_yere_indi"]:
            acil_ekran = canli_ekran_callback_olustur(kaynak["kamera"], kaynak["pencere"], kamera, goruntu)
            rtl_ok, rtl_mesaj = b.guvenli_rtl(kaynak["baglanti"], ucus, mav, ekran_guncelle=acil_ekran)
            print("[ACIL RTL] " + str(rtl_ok) + " | " + str(rtl_mesaj))
            if not rtl_ok:
                print("[KRITIK] Acil RTL doğrulanamadı! Manuel müdahale gerekebilir.")
            sonuc = "BAŞARISIZ"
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
            sonuc = "BAŞARISIZ"
    return sonuc


def main():
    ayristirici = argparse.ArgumentParser(description="Tam otonom görev: tarama, takip, kayıp kurtarma ve platforma iniş")
    ayristirici.add_argument("--senaryo", choices=("senaryo1", "senaryo2", "senaryo3", "normal", "anlik_kacis"), default=None,
                             help="Çoklu hedef senaryosu (senaryo1|senaryo2|senaryo3) veya tek hedef (normal|anlik_kacis)")
    ayristirici.add_argument("--harici-hedef", action="store_true",
                             help="hedef_hareket.py alt sürecini başlatma (ayrı terminalden elle çalıştırıldı)")
    ayristirici.add_argument("--kontrolcu", choices=("PID", "P"), default=None,
                             help="Kontrolcü tipi geçersiz kılma (varsayılan: KONTROLCU_TIPI sabiti)")
    mavi_grup = ayristirici.add_mutually_exclusive_group()
    mavi_grup.add_argument("--mavi-hareket", action="store_true",
                           help="Mavi kare hareketini aç (senaryo varsayılanını geçersiz kılar)")
    mavi_grup.add_argument("--mavi-sabit", action="store_true",
                           help="Mavi kareyi sabit tut (senaryo varsayılanını geçersiz kılar)")
    argumanlar = ayristirici.parse_args()

    veri = ayarlari_getir()
    if argumanlar.kontrolcu is not None:
        veri["takip"]["kontrolcu_tipi"] = argumanlar.kontrolcu

    mav, ucus, kamera, goruntu, takip_ayar, inis_ayar, kayit_ayar, tarama_ayar, senkron_ayar = (
        veri["mavlink"], veri["ucus"], veri["kamera"], veri["goruntu"], veri["takip"], veri["inis_gorevi"],
        veri["gorev_kaydi"], veri["tarama"], veri["senkron"])

    for dogrulama in (
        b.ayar_dogrula(mav, ucus),
        g.goruntu_ayar_dogrula(kamera, goruntu),
        t.takip_ayar_dogrula(takip_ayar, ucus),
        d.inis_ayar_dogrula(inis_ayar, takip_ayar, ucus),
        d.tarama_ayar_dogrula(tarama_ayar, takip_ayar, ucus),
    ):
        if not dogrulama[0]:
            print("[HATA] " + dogrulama[1])
            return False
    if tarama_ayar["aktif"] and len(tarama_ayar["noktalar_ned"]) == 0:
        print("[HATA] Tarama rotası (ROTA) geçersiz veya boş")
        return False

    print("[KONTROLCU] tip=" + takip_ayar["kontrolcu_tipi"]
          + " | PID_X=" + str(takip_ayar["pid_x"])
          + " | PID_Y=" + str(takip_ayar["pid_y"])
          + " | merkez=" + str(takip_ayar["merkez_tolerans_px"]) + " px / "
          + str(takip_ayar["merkez_sabit_kare"]) + " kare")

    if tarama_ayar["aktif"]:
        if tarama_ayar.get("coklu_hedef_modu"):
            hedef_listesi = ", ".join(h["ad"] for h in tarama_ayar.get("hedefler", []))
            print("[HEDEFLER] adet=" + str(len(tarama_ayar.get("hedefler", []))) + " | liste=[" + hedef_listesi + "]")
        print("[TARAMA-ROTA] nokta_sayisi=" + str(len(tarama_ayar["noktalar_ned"]))
              + " | maks_tur=" + str(tarama_ayar.get("maks_tur", 2))
              + " | wp_bekleme=" + str(tarama_ayar.get("wp_bekleme_sn", 3.0)) + " sn"
              + " | noktalar_ned=" + str(tarama_ayar["noktalar_ned"]))
        mesafeler = d.rota_mesafeleri_hesapla(tarama_ayar["noktalar_ned"])
        print("[TARAMA-MESAFELER] Waypointler arası uzaklıklar:")
        for seg in mesafeler["segmentler"]:
            print("  WP " + str(seg["kimden"]) + " -> WP " + str(seg["kime"])
                  + " : " + str(round(seg["mesafe_m"], 2)) + " m")
        if len(tarama_ayar["noktalar_ned"]) >= 2 and tarama_ayar.get("maks_tur", 1) > 1:
            print("  WP " + str(len(tarama_ayar["noktalar_ned"])) + " -> WP 1 : "
                  + str(round(mesafeler["donus_mesafe_m"], 2)) + " m (2. tur dönüşü)")
        print("  1 tur toplam : " + str(round(mesafeler["tur_toplam_m"], 2)) + " m")

    secilen_senaryo = argumanlar.senaryo
    if secilen_senaryo is None:
        secilen_senaryo = "senaryo1" if tarama_ayar.get("coklu_hedef_modu") else "normal"
    mavi_hareket_cli = True if argumanlar.mavi_hareket else (False if argumanlar.mavi_sabit else None)
    hedef_ayar = {
        "senaryo": secilen_senaryo,
        "mavi_hareket": mavi_hareket_cli,
        "harici": argumanlar.harici_hedef,
        "csv_yolu": veri["hedef"]["csv_dosyasi"],
        "dunya_adi": veri["hedef"]["dunya_adi"],
    }

    sonuc = gorev_calistir(mav, ucus, kamera, goruntu, takip_ayar, inis_ayar, kayit_ayar, tarama_ayar,
                           senkron_ayar, hedef_ayar, analiz_ayar=veri["analiz"])
    print("GÖREV SONUCU: " + str(sonuc))
    return sonuc in ("BAŞARILI", "KISMİ")


if __name__ == "__main__":
    sys.exit(0 if main() else 1)

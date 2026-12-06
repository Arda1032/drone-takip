#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Gazebo Harmonic hareketli hedef (hedef_kare_platform) hareket ve senaryo scripti.
Kullanım: python3 hedef_hareket.py [--sabit] [--senaryo normal|kayip] [--tetik-dosyasi YOL]
"""

import argparse
import csv
import importlib
import math
import os
import shutil
import signal
import subprocess
import sys
import time

from main import ayarlari_getir


# Protokol ve format sabitleri (ayar değil)
_ONDALIK = 3
_GZ_KOMUTU = "gz"
_ISTEK_TIPI = "gz.msgs.Pose"
_YANIT_TIPI = "gz.msgs.Boolean"
_TRANSPORT_MODUL_ADAYLARI = ["gz.transport13", "gz.transport14", "gz.transport12"]
_MSGS_MODUL_ADAYLARI = ["gz.msgs10", "gz.msgs11", "gz.msgs9"]
_CSV_KOLONLAR = [
    "timestamp_epoch", "elapsed_sn", "faz", "x", "y", "z",
    "yaw_rad", "vx", "vy", "hiz_mps", "set_pose_sonuc",
]


def komut_satiri_oku():
    ayristirici = argparse.ArgumentParser(description="Gazebo hedef platform hareket scripti")
    ayristirici.add_argument("--sabit", action="store_true",
                             help="hiz_mps ne olursa olsun platformu başlangıç konumunda sabit tut (SABIT faz)")
    ayristirici.add_argument("--senaryo", choices=("normal", "kayip", "anlik_kacis"), default="normal",
                             help="normal: düz+yay+durma, kayip: kaçış, anlik_kacis: 0.5 -> 3.0 (1.5 sn) -> 0.5")
    ayristirici.add_argument("--tetik-dosyasi", default=None, dest="tetik",
                             help="verilirse platform BEKLIYOR fazında bekler; dosya oluşunca harekete geçer")
    argumanlar = ayristirici.parse_args()
    return True, {"sabit": argumanlar.sabit, "senaryo": argumanlar.senaryo, "tetik": argumanlar.tetik}


def tip_dogru_mu(deger, tip):
    if tip == "sayi":
        return isinstance(deger, (int, float)) and not isinstance(deger, bool) and math.isfinite(deger)
    if tip == "bool":
        return isinstance(deger, bool)
    if tip == "metin":
        return isinstance(deger, str) and len(deger) > 0
    return False


def ayar_coz_ve_dogrula(ham, sabit_zorla, kayip_senaryosu):
    sema = [
        ("dunya", "dunya_adi", "metin"),
        ("hedef_model", "hedef_model_adi", "metin"),
        ("baslangic", "baslangic_x", "sayi"),
        ("baslangic", "baslangic_y", "sayi"),
        ("baslangic", "baslangic_z", "sayi"),
        ("baslangic", "baslangic_yaw_deg", "sayi"),
        ("hedef_hareket", "hiz_mps", "sayi"),
        ("hedef_hareket", "duz_mesafe_m", "sayi"),
        ("hedef_hareket", "yay_yaricap_m", "sayi"),
        ("hedef_hareket", "yay_acisi_deg", "sayi"),
        ("hedef_hareket", "sola_donus", "bool"),
        ("hedef_hareket", "sabit_sure_sn", "sayi"),
        ("hedef_hareket", "durduktan_sonra_bekleme_sn", "sayi"),
        ("zamanlama", "guncelleme_hz", "sayi"),
        ("zamanlama", "min_kabul_edilebilir_hz", "sayi"),
        ("zamanlama", "maksimum_calisma_timeout_sn", "sayi"),
        ("zamanlama", "servis_timeout_ms", "sayi"),
        ("zamanlama", "maks_ardisik_basarisiz_adim", "sayi"),
        ("zamanlama", "on_dogrulama_deneme_sayisi", "sayi"),
        ("zamanlama", "on_dogrulama_bekleme_sn", "sayi"),
        ("iletisim", "iletisim_yontemi", "metin"),
        ("iletisim", "cli_subprocess_timeout_sn", "sayi"),
        ("kayit", "csv_dosyasi", "metin"),
        ("kayit", "csv_flush_aralik_adim", "sayi"),
        ("log", "ilerleme_log_aralik_adim", "sayi"),
    ]
    tam_sayi_alanlar = [
        "servis_timeout_ms", "maks_ardisik_basarisiz_adim", "on_dogrulama_deneme_sayisi",
        "csv_flush_aralik_adim", "ilerleme_log_aralik_adim",
    ]
    gecerli_yontemler = ("otomatik", "python", "cli")

    p = {}
    for bolum, ad, tip in sema:
        bolum_verisi = ham.get(bolum)
        if not isinstance(bolum_verisi, dict):
            return False, "Ayarlarda eksik/hatalı bölüm: '" + bolum + "'"
        if ad not in bolum_verisi:
            return False, "Ayarlarda eksik parametre: '" + bolum + "." + ad + "'"
        if not tip_dogru_mu(bolum_verisi[ad], tip):
            return False, "Parametre tipi/değeri hatalı: '" + bolum + "." + ad + "' (beklenen: " + tip + ")"
        p[ad] = bolum_verisi[ad]

    pencere = ham["zamanlama"].get("hz_pencere_suresi_sn")
    if pencere is not None and not (tip_dogru_mu(pencere, "sayi") and pencere > 0):
        return False, "zamanlama.hz_pencere_suresi_sn varsa pozitif sayı olmalı"
    p["hz_pencere_suresi_sn"] = pencere

    for ad in tam_sayi_alanlar:
        if not float(p[ad]).is_integer():
            return False, "Parametre tam sayı olmalı: " + ad
        p[ad] = int(p[ad])

    kontroller = [
        (p["hiz_mps"] >= 0, "hiz_mps negatif olamaz"),
        (p["guncelleme_hz"] > 0, "guncelleme_hz > 0 olmalı"),
        (p["min_kabul_edilebilir_hz"] > 0, "min_kabul_edilebilir_hz > 0 olmalı"),
        (p["guncelleme_hz"] >= p["min_kabul_edilebilir_hz"],
         "guncelleme_hz, min_kabul_edilebilir_hz değerinden küçük olamaz"),
        (p["maksimum_calisma_timeout_sn"] > 0, "maksimum_calisma_timeout_sn > 0 olmalı"),
        (p["servis_timeout_ms"] > 0, "servis_timeout_ms > 0 olmalı"),
        (p["cli_subprocess_timeout_sn"] > 0, "cli_subprocess_timeout_sn > 0 olmalı"),
        (p["maks_ardisik_basarisiz_adim"] > 0, "maks_ardisik_basarisiz_adim > 0 olmalı"),
        (p["on_dogrulama_deneme_sayisi"] > 0, "on_dogrulama_deneme_sayisi > 0 olmalı"),
        (p["on_dogrulama_bekleme_sn"] >= 0, "on_dogrulama_bekleme_sn negatif olamaz"),
        (p["csv_flush_aralik_adim"] > 0, "csv_flush_aralik_adim > 0 olmalı"),
        (p["ilerleme_log_aralik_adim"] > 0, "ilerleme_log_aralik_adim > 0 olmalı"),
        (p["durduktan_sonra_bekleme_sn"] >= 0, "durduktan_sonra_bekleme_sn negatif olamaz"),
        (p["sabit_sure_sn"] >= 0, "sabit_sure_sn negatif olamaz"),
        (p["iletisim_yontemi"] in gecerli_yontemler,
         "iletisim_yontemi şunlardan biri olmalı: " + ", ".join(gecerli_yontemler)),
    ]
    for kosul, mesaj in kontroller:
        if not kosul:
            return False, "Ayar doğrulama hatası: " + mesaj

    if kayip_senaryosu:
        pass
    elif p["hiz_mps"] > 0 and not sabit_zorla:
        hareket_kontrolleri = [
            (p["duz_mesafe_m"] >= 0, "duz_mesafe_m negatif olamaz"),
            (p["yay_yaricap_m"] > 0, "hiz_mps > 0 iken yay_yaricap_m > 0 olmalı"),
            (p["yay_acisi_deg"] > 0, "hiz_mps > 0 iken yay_acisi_deg > 0 olmalı"),
        ]
        for kosul, mesaj in hareket_kontrolleri:
            if not kosul:
                return False, "Ayar doğrulama hatası: " + mesaj
    else:
        if not p["sabit_sure_sn"] > 0:
            return False, "Ayar doğrulama hatası: hiz_mps == 0 iken sabit_sure_sn > 0 olmalı"
    return True, p


def senkron_ayar_dogrula(senkron_ayar):
    if not isinstance(senkron_ayar, dict):
        return False, "'senkron' bölümü sözlük olmalı (--tetik-dosyasi için gerekli)"
    if not (tip_dogru_mu(senkron_ayar.get("tetik_bekleme_timeout_sn"), "sayi") and senkron_ayar["tetik_bekleme_timeout_sn"] > 0):
        return False, "senkron.tetik_bekleme_timeout_sn eksik/hatalı (pozitif sayı)"
    return True, "SENKRON_AYARLARI_GECERLI"


def sinyal_yakalayici_kur(kesme):
    def yakala(sinyal_no, kare):
        kesme["istendi"] = True
        kesme["sinyal"] = sinyal_no
    try:
        signal.signal(signal.SIGTERM, yakala)
        signal.signal(signal.SIGINT, yakala)
    except (ValueError, OSError) as hata:
        return False, "SINYAL_YAKALAYICI_KURULAMADI: " + str(hata)
    return True, "SINYAL_YAKALAYICI_KURULDU"


def tetik_var_mi(tetik_yolu):
    try:
        return True, os.path.exists(tetik_yolu)
    except OSError as hata:
        return False, "TETIK_KONTROL_HATASI: " + str(hata)


def bekliyor_durumu(plan):
    return True, {"faz": "BEKLIYOR", "x": plan["x0"], "y": plan["y0"], "z": plan["z"], "yaw_rad": plan["yaw0_rad"],
                  "vx": 0.0, "vy": 0.0, "hiz_mps": 0.0, "bitti": False}


def yaw_den_quaternion(yaw_rad):
    if not math.isfinite(yaw_rad):
        return False, "yaw_rad sonlu bir sayı değil"
    yari = yaw_rad * 0.5
    return True, (0.0, 0.0, math.sin(yari), math.cos(yari))


def kayip_senaryosu_ayar_dogrula(kayip_ayar, zamanlama_ayar):
    if not isinstance(kayip_ayar, dict) or not isinstance(zamanlama_ayar, dict):
        return False, "'kayip_senaryosu' ve 'zamanlama' bölümleri sözlük olmalı"
    if not isinstance(kayip_ayar.get("on_takip_aktif"), bool):
        return False, "kayip_senaryosu.on_takip_aktif eksik/hatalı (bool)"
    for ad in ("on_takip_hiz_mps", "on_takip_sure_sn", "kacis_hiz_mps", "kacis_mesafe_m"):
        if not (tip_dogru_mu(kayip_ayar.get(ad), "sayi") and kayip_ayar[ad] > 0):
            return False, "kayip_senaryosu." + ad + " eksik/hatalı (pozitif sayı)"
    if not tip_dogru_mu(kayip_ayar.get("kacis_yon_deg"), "sayi"):
        return False, "kayip_senaryosu.kacis_yon_deg eksik/hatalı (sayı)"
    if not (tip_dogru_mu(zamanlama_ayar.get("maksimum_calisma_timeout_sn"), "sayi")
            and zamanlama_ayar["maksimum_calisma_timeout_sn"] > 0):
        return False, "zamanlama.maksimum_calisma_timeout_sn eksik/hatalı"
    on_sure = kayip_ayar["on_takip_sure_sn"] if kayip_ayar["on_takip_aktif"] else 0.0
    hareket_suresi = on_sure + kayip_ayar["kacis_mesafe_m"] / kayip_ayar["kacis_hiz_mps"]
    if hareket_suresi >= zamanlama_ayar["maksimum_calisma_timeout_sn"]:
        return False, ("kayip_senaryosu planlanan hareket süresi (" + str(hareket_suresi)
                       + " sn) maksimum_calisma_timeout_sn değerini aşıyor")
    return True, "KAYIP_SENARYOSU_AYARLARI_GECERLI"


def kayip_yol_planla(p, kayip_ayar):
    yaw0 = math.radians(p["baslangic_yaw_deg"])
    on_sure = kayip_ayar["on_takip_sure_sn"] if kayip_ayar["on_takip_aktif"] else 0.0
    on_mesafe = kayip_ayar["on_takip_hiz_mps"] * on_sure
    kacis_yon = math.radians(kayip_ayar["kacis_yon_deg"])
    kacis_sure = kayip_ayar["kacis_mesafe_m"] / kayip_ayar["kacis_hiz_mps"]
    kacis_x = p["baslangic_x"] + on_mesafe * math.cos(yaw0)
    kacis_y = p["baslangic_y"] + on_mesafe * math.sin(yaw0)
    return True, {
        "mod": "KAYIP", "x0": p["baslangic_x"], "y0": p["baslangic_y"], "z": p["baslangic_z"],
        "yaw0_rad": yaw0, "hiz": kayip_ayar["kacis_hiz_mps"],
        "on_hiz": kayip_ayar["on_takip_hiz_mps"], "on_sure_sn": on_sure,
        "kacis_x": kacis_x, "kacis_y": kacis_y, "kacis_yon_rad": kacis_yon,
        "kacis_hiz": kayip_ayar["kacis_hiz_mps"], "kacis_sure_sn": kacis_sure,
        "kacis_x_son": kacis_x + kayip_ayar["kacis_mesafe_m"] * math.cos(kacis_yon),
        "kacis_y_son": kacis_y + kayip_ayar["kacis_mesafe_m"] * math.sin(kacis_yon),
        "toplam_sure_sn": on_sure + kacis_sure + p["durduktan_sonra_bekleme_sn"],
    }

def anlik_kacis_ayar_dogrula(ak_ayar, zamanlama_ayar):
    if not isinstance(ak_ayar, dict) or not isinstance(zamanlama_ayar, dict):
        return False, "'anlik_kacis_senaryosu' ve 'zamanlama' bölümleri sözlük olmalı"
    for ad in ("normal_hiz_mps", "on_takip_sure_sn", "kacis_hiz_mps", "kacis_sure_sn", "sonrasi_sure_sn"):
        if not (tip_dogru_mu(ak_ayar.get(ad), "sayi") and ak_ayar[ad] > 0):
            return False, "anlik_kacis_senaryosu." + ad + " eksik/hatalı (pozitif sayı)"
    if not tip_dogru_mu(ak_ayar.get("kacis_yon_deg"), "sayi"):
        return False, "anlik_kacis_senaryosu.kacis_yon_deg eksik/hatalı (sayı)"
    if ak_ayar["kacis_hiz_mps"] <= ak_ayar["normal_hiz_mps"]:
        return False, "anlik_kacis_senaryosu.kacis_hiz_mps, normal_hiz_mps değerinden büyük olmalı"
    if not (tip_dogru_mu(zamanlama_ayar.get("maksimum_calisma_timeout_sn"), "sayi")
            and zamanlama_ayar["maksimum_calisma_timeout_sn"] > 0):
        return False, "zamanlama.maksimum_calisma_timeout_sn eksik/hatalı"
    hareket_suresi = ak_ayar["on_takip_sure_sn"] + ak_ayar["kacis_sure_sn"] + ak_ayar["sonrasi_sure_sn"]
    if hareket_suresi >= zamanlama_ayar["maksimum_calisma_timeout_sn"]:
        return False, ("anlik_kacis_senaryosu planlanan hareket süresi (" + str(hareket_suresi)
                       + " sn) maksimum_calisma_timeout_sn değerini aşıyor")
    return True, "ANLIK_KACIS_AYARLARI_GECERLI"


def anlik_kacis_yol_planla(p, ak_ayar):
    yaw0 = math.radians(p["baslangic_yaw_deg"])
    yon = math.radians(ak_ayar["kacis_yon_deg"])
    normal_hiz = ak_ayar["normal_hiz_mps"]
    kacis_hiz = ak_ayar["kacis_hiz_mps"]
    on_sure = ak_ayar["on_takip_sure_sn"]
    kacis_sure = ak_ayar["kacis_sure_sn"]
    sonrasi_sure = ak_ayar["sonrasi_sure_sn"]

    x1 = p["baslangic_x"] + normal_hiz * on_sure * math.cos(yaw0)
    y1 = p["baslangic_y"] + normal_hiz * on_sure * math.sin(yaw0)
    x2 = x1 + kacis_hiz * kacis_sure * math.cos(yon)
    y2 = y1 + kacis_hiz * kacis_sure * math.sin(yon)
    x3 = x2 + normal_hiz * sonrasi_sure * math.cos(yon)
    y3 = y2 + normal_hiz * sonrasi_sure * math.sin(yon)
    return True, {
        "mod": "ANLIK_KACIS", "x0": p["baslangic_x"], "y0": p["baslangic_y"], "z": p["baslangic_z"],
        "yaw0_rad": yaw0, "yon_rad": yon, "hiz": normal_hiz,
        "normal_hiz": normal_hiz, "kacis_hiz": kacis_hiz,
        "on_sure_sn": on_sure, "kacis_sure_sn": kacis_sure, "sonrasi_sure_sn": sonrasi_sure,
        "x1": x1, "y1": y1, "x2": x2, "y2": y2, "x3": x3, "y3": y3,
        "toplam_sure_sn": on_sure + kacis_sure + sonrasi_sure + p["durduktan_sonra_bekleme_sn"],
    }


def yol_planla(p, sabit_zorla):
    yaw0 = math.radians(p["baslangic_yaw_deg"])
    plan = {
        "x0": p["baslangic_x"],
        "y0": p["baslangic_y"],
        "z": p["baslangic_z"],
        "yaw0_rad": yaw0,
        "hiz": p["hiz_mps"],
    }
    if p["hiz_mps"] == 0 or sabit_zorla:
        plan["mod"] = "SABIT"
        plan["hiz"] = 0.0
        plan["toplam_sure_sn"] = p["sabit_sure_sn"]
        return True, plan

    duz = p["duz_mesafe_m"]
    yaricap = p["yay_yaricap_m"]
    aci = math.radians(p["yay_acisi_deg"])
    isaret = float(p["sola_donus"]) - float(not p["sola_donus"])

    x1 = p["baslangic_x"] + duz * math.cos(yaw0)
    y1 = p["baslangic_y"] + duz * math.sin(yaw0)
    merkez_x = x1 - isaret * yaricap * math.sin(yaw0)
    merkez_y = y1 + isaret * yaricap * math.cos(yaw0)

    yay_uzunluk = yaricap * aci
    hareket_suresi = (duz + yay_uzunluk) / p["hiz_mps"]

    plan["mod"] = "HAREKET"
    plan["duz_mesafe_m"] = duz
    plan["yaricap_m"] = yaricap
    plan["yay_acisi_rad"] = aci
    plan["yay_uzunluk_m"] = yay_uzunluk
    plan["isaret"] = isaret
    plan["merkez_x"] = merkez_x
    plan["merkez_y"] = merkez_y
    plan["hareket_suresi_sn"] = hareket_suresi
    plan["toplam_sure_sn"] = hareket_suresi + p["durduktan_sonra_bekleme_sn"]
    return True, plan


def yay_noktasi(plan, phi):
    yaw = plan["yaw0_rad"] + plan["isaret"] * phi
    x = plan["merkez_x"] + plan["isaret"] * plan["yaricap_m"] * math.sin(yaw)
    y = plan["merkez_y"] - plan["isaret"] * plan["yaricap_m"] * math.cos(yaw)
    return x, y, yaw


def hedef_durumu_hesapla(t, plan):
    if t < 0:
        return False, "Negatif zaman verildi"
    z = plan["z"]
    if plan["mod"] == "SABIT":
        return True, {
            "faz": "SABIT", "x": plan["x0"], "y": plan["y0"], "z": z,
            "yaw_rad": plan["yaw0_rad"], "vx": 0.0, "vy": 0.0, "hiz_mps": 0.0,
            "bitti": t >= plan["toplam_sure_sn"],
        }

    if plan["mod"] == "KAYIP":
        bitti = t >= plan["toplam_sure_sn"]
        yaw = plan["yaw0_rad"]
        if t < plan["on_sure_sn"]:
            yol = plan["on_hiz"] * t
            return True, {
                "faz": "ON_TAKIP", "x": plan["x0"] + yol * math.cos(yaw), "y": plan["y0"] + yol * math.sin(yaw),
                "z": z, "yaw_rad": yaw, "vx": plan["on_hiz"] * math.cos(yaw), "vy": plan["on_hiz"] * math.sin(yaw),
                "hiz_mps": plan["on_hiz"], "bitti": bitti,
            }
        gecen = t - plan["on_sure_sn"]
        if gecen < plan["kacis_sure_sn"]:
            yol = plan["kacis_hiz"] * gecen
            yon = plan["kacis_yon_rad"]
            return True, {
                "faz": "KACIS", "x": plan["kacis_x"] + yol * math.cos(yon), "y": plan["kacis_y"] + yol * math.sin(yon),
                "z": z, "yaw_rad": yaw, "vx": plan["kacis_hiz"] * math.cos(yon), "vy": plan["kacis_hiz"] * math.sin(yon),
                "hiz_mps": plan["kacis_hiz"], "bitti": bitti,
            }
        return True, {
            "faz": "DURDU", "x": plan["kacis_x_son"], "y": plan["kacis_y_son"], "z": z, "yaw_rad": yaw,
            "vx": 0.0, "vy": 0.0, "hiz_mps": 0.0, "bitti": bitti,
        }

    if plan["mod"] == "ANLIK_KACIS":
        bitti = t >= plan["toplam_sure_sn"]
        yaw = plan["yaw0_rad"]
        yon = plan["yon_rad"]
        if t < plan["on_sure_sn"]:
            yol = plan["normal_hiz"] * t
            return True, {
                "faz": "ON_TAKIP", "x": plan["x0"] + yol * math.cos(yaw), "y": plan["y0"] + yol * math.sin(yaw),
                "z": z, "yaw_rad": yaw,
                "vx": plan["normal_hiz"] * math.cos(yaw), "vy": plan["normal_hiz"] * math.sin(yaw),
                "hiz_mps": plan["normal_hiz"], "bitti": bitti,
            }
        gecen = t - plan["on_sure_sn"]
        if gecen < plan["kacis_sure_sn"]:
            yol = plan["kacis_hiz"] * gecen
            return True, {
                "faz": "ANLIK_KACIS", "x": plan["x1"] + yol * math.cos(yon), "y": plan["y1"] + yol * math.sin(yon),
                "z": z, "yaw_rad": yaw,
                "vx": plan["kacis_hiz"] * math.cos(yon), "vy": plan["kacis_hiz"] * math.sin(yon),
                "hiz_mps": plan["kacis_hiz"], "bitti": bitti,
            }
        gecen = gecen - plan["kacis_sure_sn"]
        if gecen < plan["sonrasi_sure_sn"]:
            yol = plan["normal_hiz"] * gecen
            return True, {
                "faz": "DEVAM", "x": plan["x2"] + yol * math.cos(yon), "y": plan["y2"] + yol * math.sin(yon),
                "z": z, "yaw_rad": yaw,
                "vx": plan["normal_hiz"] * math.cos(yon), "vy": plan["normal_hiz"] * math.sin(yon),
                "hiz_mps": plan["normal_hiz"], "bitti": bitti,
            }
        return True, {
            "faz": "DURDU", "x": plan["x3"], "y": plan["y3"], "z": z, "yaw_rad": yaw,
            "vx": 0.0, "vy": 0.0, "hiz_mps": 0.0, "bitti": bitti,
        }

    yol = plan["hiz"] * t
    bitti = t >= plan["toplam_sure_sn"]
    if yol <= plan["duz_mesafe_m"]:
        yaw = plan["yaw0_rad"]
        return True, {
            "faz": "DUZ",
            "x": plan["x0"] + yol * math.cos(yaw),
            "y": plan["y0"] + yol * math.sin(yaw),
            "z": z, "yaw_rad": yaw,
            "vx": plan["hiz"] * math.cos(yaw), "vy": plan["hiz"] * math.sin(yaw),
            "hiz_mps": plan["hiz"], "bitti": bitti,
        }
    if yol < plan["duz_mesafe_m"] + plan["yay_uzunluk_m"]:
        phi = (yol - plan["duz_mesafe_m"]) / plan["yaricap_m"]
        x, y, yaw = yay_noktasi(plan, phi)
        return True, {
            "faz": "YAY", "x": x, "y": y, "z": z, "yaw_rad": yaw,
            "vx": plan["hiz"] * math.cos(yaw), "vy": plan["hiz"] * math.sin(yaw),
            "hiz_mps": plan["hiz"], "bitti": bitti,
        }
    x, y, yaw = yay_noktasi(plan, plan["yay_acisi_rad"])
    return True, {
        "faz": "DURDU", "x": x, "y": y, "z": z, "yaw_rad": yaw,
        "vx": 0.0, "vy": 0.0, "hiz_mps": 0.0, "bitti": bitti,
    }


def python_baglama_hazirla(transport_adaylari, msgs_adaylari):
    hatalar = []
    for transport_adi in transport_adaylari:
        try:
            transport_modulu = importlib.import_module(transport_adi)
        except ImportError as hata:
            hatalar.append(transport_adi + ": " + str(hata))
            continue
        for msgs_adi in msgs_adaylari:
            try:
                pose_modulu = importlib.import_module(msgs_adi + ".pose_pb2")
                boolean_modulu = importlib.import_module(msgs_adi + ".boolean_pb2")
            except ImportError as hata:
                hatalar.append(msgs_adi + ": " + str(hata))
                continue
            try:
                dugum = transport_modulu.Node()
            except Exception as hata:
                hatalar.append(transport_adi + " Node(): " + str(hata))
                continue
            return True, {
                "yontem": "python",
                "node": dugum,
                "Pose": pose_modulu.Pose,
                "Boolean": boolean_modulu.Boolean,
                "ayrinti": transport_adi + " + " + msgs_adi,
            }
    return False, "Python gz.transport/gz.msgs bağlaması bulunamadı: " + " | ".join(hatalar)


def cli_baglama_hazirla(gz_komutu, istek_tipi, yanit_tipi):
    yol = shutil.which(gz_komutu)
    if yol is None:
        return False, "'" + gz_komutu + "' komutu PATH içinde bulunamadı"
    return True, {
        "yontem": "cli", "gz_yolu": yol,
        "istek_tipi": istek_tipi, "yanit_tipi": yanit_tipi,
        "ayrinti": "gz service CLI (" + yol + ")",
    }


def set_pose_python(baglanti, servis, model_adi, x, y, z, quat, timeout_ms):
    qx, qy, qz, qw = quat
    istek = baglanti["Pose"]()
    istek.name = model_adi
    istek.position.x = x
    istek.position.y = y
    istek.position.z = z
    istek.orientation.x = qx
    istek.orientation.y = qy
    istek.orientation.z = qz
    istek.orientation.w = qw
    try:
        sonuc, yanit = baglanti["node"].request(
            servis, istek, baglanti["Pose"], baglanti["Boolean"], timeout_ms)
    except Exception as hata:
        return False, "ISTISNA: " + str(hata).replace("\n", " ")
    if not sonuc:
        return False, "YANIT_YOK_VEYA_TIMEOUT"
    if yanit.data is True:
        return True, "ONAYLANDI"
    return False, "REDDEDILDI(Boolean.data=False)"


def set_pose_cli(baglanti, servis, model_adi, x, y, z, quat, timeout_ms, subprocess_timeout_sn):
    qx, qy, qz, qw = quat
    istek_metni = (
        'name: "' + model_adi + '" '
        + "position: {x: " + repr(x) + " y: " + repr(y) + " z: " + repr(z) + "} "
        + "orientation: {x: " + repr(qx) + " y: " + repr(qy)
        + " z: " + repr(qz) + " w: " + repr(qw) + "}"
    )
    komut = [
        baglanti["gz_yolu"], "service", "-s", servis,
        "--reqtype", baglanti["istek_tipi"],
        "--reptype", baglanti["yanit_tipi"],
        "--timeout", str(timeout_ms),
        "--req", istek_metni,
    ]
    try:
        sonuc = subprocess.run(komut, capture_output=True, text=True, timeout=subprocess_timeout_sn)
    except subprocess.TimeoutExpired:
        return False, "CLI_SUBPROCESS_TIMEOUT"
    except OSError as hata:
        return False, "CLI_ISTISNA: " + str(hata).replace("\n", " ")
    cikti = (sonuc.stdout + " " + sonuc.stderr).lower()
    if "data: true" in cikti:
        return True, "ONAYLANDI"
    if "data: false" in cikti:
        return False, "REDDEDILDI(data: false)"
    return False, "YANIT_YOK_VEYA_TIMEOUT: " + cikti.strip().replace("\n", " ")


def set_pose_gonder(baglanti, dunya_adi, model_adi, x, y, z, yaw_rad, timeout_ms, subprocess_timeout_sn):
    ok, quat = yaw_den_quaternion(yaw_rad)
    if not ok:
        return False, quat
    servis = "/world/" + dunya_adi + "/set_pose"
    if baglanti["yontem"] == "python":
        return set_pose_python(baglanti, servis, model_adi, x, y, z, quat, timeout_ms)
    if baglanti["yontem"] == "cli":
        return set_pose_cli(baglanti, servis, model_adi, x, y, z, quat, timeout_ms, subprocess_timeout_sn)
    return False, "Bilinmeyen iletişim yöntemi: " + str(baglanti["yontem"])


def on_dogrulama(baglanti, p, plan):
    son_mesaj = "hiç deneme yapılmadı"
    for deneme in range(p["on_dogrulama_deneme_sayisi"]):
        ok, mesaj = set_pose_gonder(
            baglanti, p["dunya_adi"], p["hedef_model_adi"],
            plan["x0"], plan["y0"], plan["z"], plan["yaw0_rad"],
            p["servis_timeout_ms"], p["cli_subprocess_timeout_sn"])
        if ok:
            return True, "Ön doğrulama başarılı (deneme " + str(deneme) + ")"
        son_mesaj = mesaj
        time.sleep(p["on_dogrulama_bekleme_sn"])
    return False, "Ön doğrulama başarısız: " + son_mesaj


def iletisim_kur_ve_dene(p, plan):
    yontem = p["iletisim_yontemi"]
    if yontem == "python":
        sira = ["python"]
    elif yontem == "cli":
        sira = ["cli"]
    else:
        sira = ["python", "cli"]

    for tur in sira:
        if tur == "python":
            ok, baglanti = python_baglama_hazirla(_TRANSPORT_MODUL_ADAYLARI, _MSGS_MODUL_ADAYLARI)
        else:
            ok, baglanti = cli_baglama_hazirla(_GZ_KOMUTU, _ISTEK_TIPI, _YANIT_TIPI)
        if not ok:
            print("[UYARI] '" + tur + "' yöntemi hazırlanamadı: " + str(baglanti))
            continue
        print("[BILGI] '" + tur + "' yöntemi deneniyor: " + baglanti["ayrinti"])
        ok, mesaj = on_dogrulama(baglanti, p, plan)
        if ok:
            print("[BILGI] " + mesaj + " -> aktif yöntem: " + tur)
            return True, baglanti
        print("[UYARI] '" + tur + "' yöntemi ile " + mesaj)
    return False, "Hiçbir yöntemle set_pose servisi doğrulanamadı (Gazebo çalışıyor mu? dünya/model adı doğru mu?)"


def csv_ac(yol, kolonlar):
    try:
        dosya = open(yol, "w", newline="", encoding="utf-8")
    except OSError as hata:
        return False, "CSV açılamadı: " + str(hata)
    try:
        yazici = csv.DictWriter(dosya, fieldnames=kolonlar, extrasaction="raise")
        yazici.writeheader()
        dosya.flush()
    except (OSError, ValueError) as hata:
        dosya.close()
        return False, "CSV başlığı yazılamadı: " + str(hata)
    return True, (dosya, yazici)


def csv_satir_olustur(kolonlar, epoch, elapsed, durum, sonuc_metni):
    degerler = {
        "timestamp_epoch": epoch, "elapsed_sn": elapsed, "faz": durum["faz"],
        "x": durum["x"], "y": durum["y"], "z": durum["z"], "yaw_rad": durum["yaw_rad"],
        "vx": durum["vx"], "vy": durum["vy"], "hiz_mps": durum["hiz_mps"],
        "set_pose_sonuc": sonuc_metni,
    }
    eksik = [ad for ad in degerler if ad not in kolonlar]
    if eksik:
        return False, "csv_kolonlar içinde eksik sütun(lar): " + ", ".join(eksik)
    bilinmeyen = [ad for ad in kolonlar if ad not in degerler]
    if bilinmeyen:
        return False, "csv_kolonlar içinde tanınmayan sütun(lar): " + ", ".join(bilinmeyen)
    return True, {ad: degerler[ad] for ad in kolonlar}


def csv_satir_yaz(yazici, satir):
    try:
        yazici.writerow(satir)
    except (OSError, ValueError) as hata:
        return False, "CSV satırı yazılamadı: " + str(hata)
    return True, "yazıldı"


def csv_flush(dosya):
    try:
        dosya.flush()
    except OSError as hata:
        return False, "CSV flush hatası: " + str(hata)
    return True, "flush edildi"


def csv_kapat(dosya):
    if dosya.closed:
        return True, "CSV zaten kapalı"
    try:
        dosya.flush()
        dosya.close()
    except OSError as hata:
        return False, "CSV kapatılamadı: " + str(hata)
    return True, "CSV güvenle kapatıldı"


def hz_istatistik_hesapla(araliklar, pencere_sn):
    if len(araliklar) == 0:
        return False, "Hz hesaplamak için yeterli adım yok"
    toplam = sum(araliklar)
    en_uzun = max(araliklar)
    if toplam <= 0 or en_uzun <= 0:
        return False, "Zaman aralıkları geçersiz (<= 0)"
    ani_minimum = 1.0 / en_uzun
    minimum = ani_minimum
    if pencere_sn is not None:
        sayac = {}
        kumulatif = 0.0
        for aralik in araliklar:
            kumulatif += aralik
            indeks = int(kumulatif // pencere_sn)
            sayac[indeks] = sayac.get(indeks, 0) + 1
        tam_pencereler = [adet for indeks, adet in sayac.items() if indeks < max(sayac)]
        if len(tam_pencereler) > 0:
            minimum = min(tam_pencereler) / pencere_sn
    return True, {"ortalama_hz": len(araliklar) / toplam, "minimum_hz": minimum, "ani_minimum_hz": ani_minimum}


def hz_dogrula(istatistik, min_kabul_hz):
    ort = round(istatistik["ortalama_hz"], _ONDALIK)
    mn = round(istatistik["minimum_hz"], _ONDALIK)
    esik = round(min_kabul_hz, _ONDALIK)
    if istatistik["ortalama_hz"] < min_kabul_hz or istatistik["minimum_hz"] < min_kabul_hz:
        return False, ("GÜNCELLEME FREKANSI YETERSİZ: ortalama=" + str(ort) + " Hz, minimum=" + str(mn)
                       + " Hz, kabul edilebilir en düşük=" + str(esik) + " Hz")
    return True, ("Frekans yeterli: ortalama=" + str(ort) + " Hz, minimum=" + str(mn)
                  + " Hz (eşik " + str(esik) + " Hz)")


def hareket_dongusu(baglanti, plan, p, csv_dosya, csv_yazici, tetik_yolu, tetik_timeout_sn, kesme):
    adim_suresi = 1.0 / p["guncelleme_hz"]
    adim_zamanlari = []
    araliklar = []
    basarisiz = []
    ardisik = []
    onceki_adim_zamani = None
    t0 = time.monotonic()
    hedef_zaman = t0
    bitti = False
    hareket_t0 = t0 if tetik_yolu is None else None
    rapor = {"adim_sayisi": 0, "basarisiz_adim_sayisi": 0, "araliklar": araliklar, "gecen_sure_sn": 0.0,
             "kesildi": False, "tetiklendi": tetik_yolu is None}

    try:
        while not bitti and not kesme["istendi"]:
            simdi = time.monotonic()
            t = simdi - t0
            rapor["gecen_sure_sn"] = t
            epoch = time.time()

            if hareket_t0 is None:
                ok, var = tetik_var_mi(tetik_yolu)
                if not ok:
                    print("[HATA] " + str(var))
                    return False, rapor
                if var:
                    hareket_t0 = simdi
                    rapor["tetiklendi"] = True
                    print("[TETIK] Tetik dosyası bulundu, platform hareketi başlıyor (t=" + str(round(t, _ONDALIK)) + " s)")
                elif t > tetik_timeout_sn:
                    print("[HATA] tetik_bekleme_timeout_sn aşıldı; tetik gelmedi")
                    return False, rapor
            if hareket_t0 is None:
                ok, durum = bekliyor_durumu(plan)
            else:
                hareket_t = simdi - hareket_t0
                if hareket_t > p["maksimum_calisma_timeout_sn"]:
                    print("[HATA] maksimum_calisma_timeout_sn aşıldı; döngü güvenli şekilde kırıldı")
                    return False, rapor
                ok, durum = hedef_durumu_hesapla(hareket_t, plan)
            if not ok:
                print("[HATA] Hedef durumu hesaplanamadı: " + str(durum))
                return False, rapor

            adim = len(adim_zamanlari)
            adim_zamanlari.append(simdi)
            rapor["adim_sayisi"] = len(adim_zamanlari)
            if onceki_adim_zamani is not None:
                araliklar.append(simdi - onceki_adim_zamani)
            onceki_adim_zamani = simdi

            pose_ok, sonuc_metni = set_pose_gonder(
                baglanti, p["dunya_adi"], p["hedef_model_adi"],
                durum["x"], durum["y"], durum["z"], durum["yaw_rad"],
                p["servis_timeout_ms"], p["cli_subprocess_timeout_sn"])

            ok, satir = csv_satir_olustur(_CSV_KOLONLAR, epoch, t, durum, sonuc_metni)
            if not ok:
                print("[HATA] " + str(satir))
                return False, rapor
            ok, mesaj = csv_satir_yaz(csv_yazici, satir)
            if not ok:
                print("[HATA] " + mesaj)
                return False, rapor

            if pose_ok:
                ardisik.clear()
            else:
                basarisiz.append(sonuc_metni)
                ardisik.append(sonuc_metni)
                rapor["basarisiz_adim_sayisi"] = len(basarisiz)
                print("[UYARI] set_pose BAŞARISIZ (adım " + str(adim) + ", faz " + durum["faz"] + "): " + sonuc_metni)
                if len(ardisik) >= p["maks_ardisik_basarisiz_adim"]:
                    print("[HATA] Ardışık set_pose hatası sınırı aşıldı; durduruluyor")
                    return False, rapor

            if adim % p["csv_flush_aralik_adim"] == 0:
                ok, mesaj = csv_flush(csv_dosya)
                if not ok:
                    print("[HATA] " + mesaj)
                    return False, rapor

            if adim % p["ilerleme_log_aralik_adim"] == 0:
                print("[ADIM " + str(adim) + "] t=" + str(round(t, _ONDALIK)) + " s faz=" + durum["faz"]
                      + " x=" + str(round(durum["x"], _ONDALIK)) + " y=" + str(round(durum["y"], _ONDALIK))
                      + " yaw=" + str(round(durum["yaw_rad"], _ONDALIK)) + " set_pose=" + sonuc_metni)

            bitti = durum["bitti"]

            hedef_zaman += adim_suresi
            kalan = hedef_zaman - time.monotonic()
            if kalan > 0:
                time.sleep(kalan)
            else:
                hedef_zaman = time.monotonic()
    except KeyboardInterrupt:
        print("[UYARI] Kullanıcı tarafından kesildi (Ctrl+C)")
        return False, rapor

    if kesme["istendi"] and not bitti:
        rapor["kesildi"] = True
        print("[UYARI] Sinyal alındı (" + str(kesme["sinyal"]) + "); döngüden temiz çıkılıyor")
    rapor["basarisiz_adim_sayisi"] = len(basarisiz)
    return True, rapor


def main():
    ok, komut = komut_satiri_oku()
    if not ok:
        print("[HATA] Komut satırı okunamadı")
        return False
    if komut["sabit"] and komut["senaryo"] != "normal":
        print("[HATA] --sabit yalnızca --senaryo normal ile kullanılabilir")
        return False

    kesme = {"istendi": False, "sinyal": None}
    ok, mesaj = sinyal_yakalayici_kur(kesme)
    if not ok:
        print("[HATA] " + mesaj)
        return False

    ham = ayarlari_getir()
    ok, p = ayar_coz_ve_dogrula(ham, komut["sabit"], komut["senaryo"] != "normal")
    if not ok:
        print("[HATA] " + str(p))
        return False

    if komut["senaryo"] == "kayip":
        ok, mesaj = kayip_senaryosu_ayar_dogrula(ham.get("kayip_senaryosu"), ham["zamanlama"])
        if not ok:
            print("[HATA] " + mesaj)
            return False
        ok, plan = kayip_yol_planla(p, ham["kayip_senaryosu"])
    elif komut["senaryo"] == "anlik_kacis":
        ok, mesaj = anlik_kacis_ayar_dogrula(ham.get("anlik_kacis_senaryosu"), ham["zamanlama"])
        if not ok:
            print("[HATA] " + mesaj)
            return False
        ok, plan = anlik_kacis_yol_planla(p, ham["anlik_kacis_senaryosu"])
    else:
        ok, plan = yol_planla(p, komut["sabit"])
    if not ok:
        print("[HATA] Yol planlanamadı: " + str(plan))
        return False

    print("[BILGI] Senaryo=" + komut["senaryo"] + " Mod=" + plan["mod"] + " hiz_mps=" + str(plan["hiz"])
          + " planlanan toplam süre=" + str(round(plan["toplam_sure_sn"], _ONDALIK)) + " s")
    if plan["toplam_sure_sn"] > p["maksimum_calisma_timeout_sn"]:
        print("[HATA] Planlanan süre maksimum_calisma_timeout_sn değerini aşıyor; main.py sabitlerini düzeltin")
        return False

    tetik_timeout_sn = None
    if komut["tetik"] is not None:
        ok, mesaj = senkron_ayar_dogrula(ham.get("senkron"))
        if not ok:
            print("[HATA] " + mesaj)
            return False
        tetik_timeout_sn = ham["senkron"]["tetik_bekleme_timeout_sn"]

    ok, baglanti = iletisim_kur_ve_dene(p, plan)
    if not ok:
        print("[HATA] " + str(baglanti))
        return False
    if kesme["istendi"]:
        print("[UYARI] Başlamadan önce sonlandırma sinyali alındı; çıkılıyor")
        return False

    ok, csv_tutamac = csv_ac(p["csv_dosyasi"], _CSV_KOLONLAR)
    if not ok:
        print("[HATA] " + str(csv_tutamac))
        return False
    csv_dosya, csv_yazici = csv_tutamac

    dongu_ok = False
    rapor = None
    try:
        dongu_ok, rapor = hareket_dongusu(baglanti, plan, p, csv_dosya, csv_yazici, komut["tetik"], tetik_timeout_sn, kesme)
    except Exception as hata:
        print("[HATA] Beklenmeyen istisna: " + str(hata))
        dongu_ok = False
    finally:
        kapat_ok, kapat_mesaj = csv_kapat(csv_dosya)
        print("[BILGI] " + kapat_mesaj if kapat_ok else "[HATA] " + kapat_mesaj)

    sonuc = dongu_ok and kapat_ok
    print("============================================================")
    print("ÖZET (iletişim yöntemi: " + baglanti["yontem"] + ")")
    if rapor is None:
        print("[HATA] Rapor üretilemedi")
        return False

    print("  Gönderilen adım sayısı : " + str(rapor["adim_sayisi"]))
    print("  Başarısız set_pose     : " + str(rapor["basarisiz_adim_sayisi"]))
    print("  Geçen süre (sn)        : " + str(round(rapor["gecen_sure_sn"], _ONDALIK)))
    if komut["tetik"] is not None:
        print("  Tetiklendi             : " + str(rapor["tetiklendi"]))
    if rapor["kesildi"]:
        print("  Sinyal ile temiz çıkış : True (kayıt güvenle kapatıldı)")

    if rapor["basarisiz_adim_sayisi"] > 0:
        print("[HATA] set_pose çağrılarının hepsi doğrulanamadı -> doğrulama BAŞARISIZ")
        sonuc = False

    ok, istatistik = hz_istatistik_hesapla(rapor["araliklar"], p["hz_pencere_suresi_sn"])
    if not ok:
        print("[HATA] " + str(istatistik))
        sonuc = False
    else:
        hz_ok, hz_mesaj = hz_dogrula(istatistik, p["min_kabul_edilebilir_hz"])
        if hz_ok:
            print("  " + hz_mesaj)
        else:
            print("[UYARI] " + hz_mesaj)
            sonuc = False

    print("  CSV dosyası            : " + p["csv_dosyasi"])
    print("DOĞRULAMA SONUCU: " + ("BAŞARILI" if sonuc else "BAŞARISIZ"))
    print("============================================================")
    return sonuc


if __name__ == "__main__":
    sys.exit(int(not main()))
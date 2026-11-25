#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
AŞAMA 1 - Gazebo Harmonic hareketli hedef (hedef_kare_platform) bağımsız test scripti.

- TÜM parametreler ayarlar.json'dan okunur (kodda gömülü sayı yok).
- Platform /world/<dünya>/set_pose servisi ile >= min_kabul_edilebilir_hz hızında taşınır.
- Önce gz.transport Python bağlaması denenir, yoksa/başarısızsa `gz service` CLI'ına düşülür.
- Her fonksiyon bool veya (bool, veri) döner ve çağrıldığı her yerde kontrol edilir.
- Her set_pose yanıtı doğrulanır; ortalama Hz ve en düşük saniyelik pencere Hz'i raporlanır.
- Her adım hedef_gercek.csv dosyasına yazılır.

Kullanım:  python3 hedef_hareket.py [--ayar ayarlar.json]
"""

import argparse
import csv
import importlib
import json
import math
import os
import shutil
import subprocess
import sys
import time


# --------------------------------------------------------------------------
# Ayar okuma ve doğrulama
# --------------------------------------------------------------------------
def komut_satiri_oku():
    ayristirici = argparse.ArgumentParser(description="Gazebo hedef platform hareket scripti")
    ayristirici.add_argument(
        "--ayar",
        default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "ayarlar.json"),
        help="ayarlar.json yolu",
    )
    argumanlar = ayristirici.parse_args()
    return True, argumanlar.ayar


def ayar_oku(dosya_yolu):
    if not os.path.isfile(dosya_yolu):
        return False, "Ayar dosyası bulunamadı: " + dosya_yolu
    try:
        with open(dosya_yolu, "r", encoding="utf-8") as dosya:
            veri = json.load(dosya)
    except (OSError, ValueError) as hata:
        return False, "Ayar dosyası okunamadı veya JSON bozuk: " + str(hata)
    if not isinstance(veri, dict):
        return False, "Ayar dosyasının kökü bir JSON nesnesi olmalı"
    return True, veri


def tip_dogru_mu(deger, tip):
    if tip == "sayi":
        return isinstance(deger, (int, float)) and not isinstance(deger, bool) and math.isfinite(deger)
    if tip == "bool":
        return isinstance(deger, bool)
    if tip == "metin":
        return isinstance(deger, str) and len(deger) > 0
    if tip == "liste":
        return isinstance(deger, list) and len(deger) > 0 and all(isinstance(e, str) for e in deger)
    return False


def csv_kolonlari_dogrula(kolonlar):
    beklenen = (
        "timestamp_epoch", "elapsed_sn", "faz", "x", "y", "z",
        "yaw_rad", "vx", "vy", "hiz_mps", "set_pose_sonuc",
    )
    eksik = [ad for ad in beklenen if ad not in kolonlar]
    if eksik:
        return False, "csv_kolonlar içinde eksik sütun(lar): " + ", ".join(eksik)
    bilinmeyen = [ad for ad in kolonlar if ad not in beklenen]
    if bilinmeyen:
        return False, "csv_kolonlar içinde tanınmayan sütun(lar): " + ", ".join(bilinmeyen)
    if len(set(kolonlar)) != len(kolonlar):
        return False, "csv_kolonlar içinde tekrarlayan sütun adı var"
    return True, "CSV kolonları geçerli"


def ayar_coz_ve_dogrula(ham):
    """Hiyerarşik JSON'u düz sözlüğe çevirir; tip, kolon ve mantık kontrolü yapar."""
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
        ("zamanlama", "hz_pencere_suresi_sn", "sayi"),
        ("zamanlama", "maksimum_calisma_timeout_sn", "sayi"),
        ("zamanlama", "servis_timeout_ms", "sayi"),
        ("zamanlama", "maks_ardisik_basarisiz_adim", "sayi"),
        ("zamanlama", "on_dogrulama_deneme_sayisi", "sayi"),
        ("zamanlama", "on_dogrulama_bekleme_sn", "sayi"),
        ("iletisim", "iletisim_yontemi", "metin"),
        ("iletisim", "gz_komutu", "metin"),
        ("iletisim", "istek_tipi", "metin"),
        ("iletisim", "yanit_tipi", "metin"),
        ("iletisim", "transport_modul_adaylari", "liste"),
        ("iletisim", "msgs_modul_adaylari", "liste"),
        ("iletisim", "cli_subprocess_timeout_sn", "sayi"),
        ("kayit", "csv_dosyasi", "metin"),
        ("kayit", "csv_flush_aralik_adim", "sayi"),
        ("kayit", "csv_kolonlar", "liste"),
        ("log", "ilerleme_log_aralik_adim", "sayi"),
        ("log", "ondalik_hane", "sayi"),
    ]
    tam_sayi_alanlar = [
        "servis_timeout_ms", "maks_ardisik_basarisiz_adim", "on_dogrulama_deneme_sayisi",
        "csv_flush_aralik_adim", "ilerleme_log_aralik_adim", "ondalik_hane",
    ]
    gecerli_yontemler = ("otomatik", "python", "cli")

    p = {}
    for bolum, ad, tip in sema:
        bolum_verisi = ham.get(bolum)
        if not isinstance(bolum_verisi, dict):
            return False, "ayarlar.json'da eksik/hatalı bölüm: '" + bolum + "'"
        if ad not in bolum_verisi:
            return False, "ayarlar.json'da eksik parametre: '" + bolum + "." + ad + "'"
        if not tip_dogru_mu(bolum_verisi[ad], tip):
            return False, "Parametre tipi/değeri hatalı: '" + bolum + "." + ad + "' (beklenen: " + tip + ")"
        p[ad] = bolum_verisi[ad]

    for ad in tam_sayi_alanlar:
        if not float(p[ad]).is_integer():
            return False, "Parametre tam sayı olmalı: " + ad
        p[ad] = int(p[ad])

    kolon_ok, kolon_mesaj = csv_kolonlari_dogrula(p["csv_kolonlar"])
    if not kolon_ok:
        return False, "Ayar doğrulama hatası: " + kolon_mesaj

    kontroller = [
        (p["hiz_mps"] >= 0, "hiz_mps negatif olamaz"),
        (p["guncelleme_hz"] > 0, "guncelleme_hz > 0 olmalı"),
        (p["min_kabul_edilebilir_hz"] > 0, "min_kabul_edilebilir_hz > 0 olmalı"),
        (p["hz_pencere_suresi_sn"] > 0, "hz_pencere_suresi_sn > 0 olmalı"),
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
        (p["ondalik_hane"] >= 0, "ondalik_hane negatif olamaz"),
        (p["durduktan_sonra_bekleme_sn"] >= 0, "durduktan_sonra_bekleme_sn negatif olamaz"),
        (p["sabit_sure_sn"] >= 0, "sabit_sure_sn negatif olamaz"),
        (p["iletisim_yontemi"] in gecerli_yontemler,
         "iletisim_yontemi şunlardan biri olmalı: " + ", ".join(gecerli_yontemler)),
    ]
    for kosul, mesaj in kontroller:
        if not kosul:
            return False, "Ayar doğrulama hatası: " + mesaj

    if p["hiz_mps"] > 0:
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


# --------------------------------------------------------------------------
# Yol planı ve hedef durumu (saf matematik)
# --------------------------------------------------------------------------
def yaw_den_quaternion(yaw_rad):
    if not math.isfinite(yaw_rad):
        return False, "yaw_rad sonlu bir sayı değil"
    yari = yaw_rad * 0.5
    return True, (0.0, 0.0, math.sin(yari), math.cos(yari))


def yol_planla(p):
    yaw0 = math.radians(p["baslangic_yaw_deg"])
    plan = {
        "x0": p["baslangic_x"],
        "y0": p["baslangic_y"],
        "z": p["baslangic_z"],
        "yaw0_rad": yaw0,
        "hiz": p["hiz_mps"],
    }
    if p["hiz_mps"] == 0:
        plan["mod"] = "SABIT"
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
    """Yay üzerinde phi (rad) kadar dönülmüş nokta ve yönelimi döndürür."""
    if not math.isfinite(phi):
        return False, "Yay açısı (phi) sonlu bir sayı değil"
    yaw = plan["yaw0_rad"] + plan["isaret"] * phi
    x = plan["merkez_x"] + plan["isaret"] * plan["yaricap_m"] * math.sin(yaw)
    y = plan["merkez_y"] - plan["isaret"] * plan["yaricap_m"] * math.cos(yaw)
    if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(yaw)):
        return False, "Yay noktası hesaplaması sonlu olmayan değer üretti"
    return True, (x, y, yaw)


def hedef_durumu_hesapla(t, plan):
    if not math.isfinite(t) or t < 0:
        return False, "Geçersiz veya negatif zaman verildi"
    z = plan["z"]
    if plan["mod"] == "SABIT":
        return True, {
            "faz": "SABIT", "x": plan["x0"], "y": plan["y0"], "z": z,
            "yaw_rad": plan["yaw0_rad"], "vx": 0.0, "vy": 0.0, "hiz_mps": 0.0,
            "bitti": t >= plan["toplam_sure_sn"],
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
        ok, nokta = yay_noktasi(plan, phi)
        if not ok:
            return False, nokta
        x, y, yaw = nokta
        return True, {
            "faz": "YAY", "x": x, "y": y, "z": z, "yaw_rad": yaw,
            "vx": plan["hiz"] * math.cos(yaw), "vy": plan["hiz"] * math.sin(yaw),
            "hiz_mps": plan["hiz"], "bitti": bitti,
        }
    ok, nokta = yay_noktasi(plan, plan["yay_acisi_rad"])
    if not ok:
        return False, nokta
    x, y, yaw = nokta
    return True, {
        "faz": "DURDU", "x": x, "y": y, "z": z, "yaw_rad": yaw,
        "vx": 0.0, "vy": 0.0, "hiz_mps": 0.0, "bitti": bitti,
    }


# --------------------------------------------------------------------------
# set_pose iletişimi
# --------------------------------------------------------------------------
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
    if not sonuc or yanit is None:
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
    if sonuc.returncode != 0:
        hata_detay = (sonuc.stderr or sonuc.stdout).strip().replace("\n", " ")
        return False, "CLI_HATA_KODU(" + str(sonuc.returncode) + "): " + hata_detay
    stdout_kucuk = sonuc.stdout.lower()
    if "data: true" in stdout_kucuk:
        return True, "ONAYLANDI"
    if "data: false" in stdout_kucuk:
        return False, "REDDEDILDI(data: false)"
    birlesik = (sonuc.stdout + " " + sonuc.stderr).strip().replace("\n", " ")
    return False, "YANIT_YOK_VEYA_TIMEOUT: " + birlesik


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
    """Başlangıç pozunu gönderip servisin gerçekten cevap verdiğini doğrular."""
    son_mesaj = "hiç deneme yapılmadı"
    toplam_deneme = p["on_dogrulama_deneme_sayisi"]
    for deneme_no in range(1, toplam_deneme + 1):
        ok, mesaj = set_pose_gonder(
            baglanti, p["dunya_adi"], p["hedef_model_adi"],
            plan["x0"], plan["y0"], plan["z"], plan["yaw0_rad"],
            p["servis_timeout_ms"], p["cli_subprocess_timeout_sn"])
        if ok:
            return True, "Ön doğrulama başarılı (deneme " + str(deneme_no) + "/" + str(toplam_deneme) + ")"
        son_mesaj = mesaj
        if deneme_no < toplam_deneme:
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
            ok, baglanti = python_baglama_hazirla(p["transport_modul_adaylari"], p["msgs_modul_adaylari"])
        else:
            ok, baglanti = cli_baglama_hazirla(p["gz_komutu"], p["istek_tipi"], p["yanit_tipi"])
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


# --------------------------------------------------------------------------
# CSV
# --------------------------------------------------------------------------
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
    kolon_ok, kolon_mesaj = csv_kolonlari_dogrula(kolonlar)
    if not kolon_ok:
        return False, kolon_mesaj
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


# --------------------------------------------------------------------------
# Hz istatistikleri
# --------------------------------------------------------------------------
def hz_istatistik_hesapla(adim_zamanlari, araliklar, pencere_suresi_sn):
    if len(araliklar) == 0 or len(adim_zamanlari) == 0:
        return False, "Hz hesaplamak için yeterli adım yok"
    if pencere_suresi_sn <= 0:
        return False, "hz_pencere_suresi_sn > 0 olmalı"
    toplam = sum(araliklar)
    en_uzun = max(araliklar)
    if toplam <= 0 or en_uzun <= 0:
        return False, "Zaman aralıkları geçersiz (<= 0)"

    baslangic = adim_zamanlari[0]
    tam_pencere_sayisi = int((adim_zamanlari[-1] - baslangic) / pencere_suresi_sn)
    if tam_pencere_sayisi == 0:
        return False, "Toplam çalışma süresi Hz pencere süresinden kısa; saniyelik Hz doğrulanamadı"

    sayaclar = [0] * tam_pencere_sayisi
    for zaman in adim_zamanlari:
        indeks = int((zaman - baslangic) / pencere_suresi_sn)
        if 0 <= indeks < tam_pencere_sayisi:
            sayaclar[indeks] += 1

    return True, {
        "ortalama_hz": len(araliklar) / toplam,
        "min_saniyelik_hz": min(sayaclar) / pencere_suresi_sn,
        "en_dusuk_anlik_hz": 1.0 / en_uzun,
        "tam_pencere_sayisi": tam_pencere_sayisi,
    }


def hz_dogrula(istatistik, min_kabul_hz, ondalik):
    ort = round(istatistik["ortalama_hz"], ondalik)
    min_sn = round(istatistik["min_saniyelik_hz"], ondalik)
    anlik = round(istatistik["en_dusuk_anlik_hz"], ondalik)
    esik = round(min_kabul_hz, ondalik)
    ozet = (
        "ortalama=" + str(ort) + " Hz, min_saniyelik=" + str(min_sn)
        + " Hz (" + str(istatistik["tam_pencere_sayisi"]) + " tam pencere), "
        + "en_dusuk_anlik=" + str(anlik) + " Hz (eşik=" + str(esik) + " Hz)"
    )
    if istatistik["ortalama_hz"] < min_kabul_hz or istatistik["min_saniyelik_hz"] < min_kabul_hz:
        return False, "GÜNCELLEME FREKANSI YETERSİZ: " + ozet
    return True, "Frekans yeterli: " + ozet


# --------------------------------------------------------------------------
# Ana hareket döngüsü
# --------------------------------------------------------------------------
def hareket_dongusu(baglanti, plan, p, csv_dosya, csv_yazici):
    adim_suresi = 1.0 / p["guncelleme_hz"]
    ondalik = p["ondalik_hane"]
    adim_zamanlari = []
    araliklar = []
    basarisiz = []
    ardisik = []
    onceki_adim_zamani = None
    t0 = time.monotonic()
    hedef_zaman = t0
    bitti = False
    rapor = {
        "adim_sayisi": 0,
        "basarisiz_adim_sayisi": 0,
        "adim_zamanlari": adim_zamanlari,
        "araliklar": araliklar,
        "gecen_sure_sn": 0.0,
    }

    try:
        while not bitti:
            simdi = time.monotonic()
            t = simdi - t0
            rapor["gecen_sure_sn"] = t
            if t > p["maksimum_calisma_timeout_sn"]:
                print("[HATA] maksimum_calisma_timeout_sn aşıldı; döngü güvenli şekilde kırıldı")
                return False, rapor
            epoch = time.time()

            ok, durum = hedef_durumu_hesapla(t, plan)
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

            ok, satir = csv_satir_olustur(p["csv_kolonlar"], epoch, t, durum, sonuc_metni)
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
                print("[ADIM " + str(adim) + "] t=" + str(round(t, ondalik)) + " s faz=" + durum["faz"]
                      + " x=" + str(round(durum["x"], ondalik)) + " y=" + str(round(durum["y"], ondalik))
                      + " yaw=" + str(round(durum["yaw_rad"], ondalik)) + " set_pose=" + sonuc_metni)

            bitti = durum["bitti"]
            if bitti:
                break

            hedef_zaman += adim_suresi
            kalan = hedef_zaman - time.monotonic()
            if kalan > 0:
                time.sleep(kalan)
            else:
                hedef_zaman = time.monotonic()
    except KeyboardInterrupt:
        print("[UYARI] Kullanıcı tarafından kesildi (Ctrl+C)")
        return False, rapor

    rapor["basarisiz_adim_sayisi"] = len(basarisiz)
    return True, rapor


# --------------------------------------------------------------------------
# main
# --------------------------------------------------------------------------
def main():
    ok, ayar_yolu = komut_satiri_oku()
    if not ok:
        print("[HATA] Komut satırı okunamadı")
        return False

    ok, ham = ayar_oku(ayar_yolu)
    if not ok:
        print("[HATA] " + str(ham))
        return False

    ok, p = ayar_coz_ve_dogrula(ham)
    if not ok:
        print("[HATA] " + str(p))
        return False

    ok, plan = yol_planla(p)
    if not ok:
        print("[HATA] Yol planlanamadı: " + str(plan))
        return False

    print("[BILGI] Mod=" + plan["mod"] + " hiz_mps=" + str(p["hiz_mps"])
          + " planlanan toplam süre=" + str(round(plan["toplam_sure_sn"], p["ondalik_hane"])) + " s")
    if plan["toplam_sure_sn"] > p["maksimum_calisma_timeout_sn"]:
        print("[HATA] Planlanan süre maksimum_calisma_timeout_sn değerini aşıyor; ayarlar.json'ı düzeltin")
        return False

    ok, baglanti = iletisim_kur_ve_dene(p, plan)
    if not ok:
        print("[HATA] " + str(baglanti))
        return False

    ok, csv_tutamac = csv_ac(p["csv_dosyasi"], p["csv_kolonlar"])
    if not ok:
        print("[HATA] " + str(csv_tutamac))
        return False
    csv_dosya, csv_yazici = csv_tutamac

    dongu_ok = False
    rapor = None
    try:
        dongu_ok, rapor = hareket_dongusu(baglanti, plan, p, csv_dosya, csv_yazici)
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
    print("  Geçen süre (sn)        : " + str(round(rapor["gecen_sure_sn"], p["ondalik_hane"])))

    if rapor["basarisiz_adim_sayisi"] > 0:
        print("[HATA] set_pose çağrılarının hepsi doğrulanamadı -> doğrulama BAŞARISIZ")
        sonuc = False

    ok, istatistik = hz_istatistik_hesapla(
        rapor["adim_zamanlari"], rapor["araliklar"], p["hz_pencere_suresi_sn"])
    if not ok:
        print("[HATA] " + str(istatistik))
        sonuc = False
    else:
        hz_ok, hz_mesaj = hz_dogrula(istatistik, p["min_kabul_edilebilir_hz"], p["ondalik_hane"])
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
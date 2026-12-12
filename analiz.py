# -*- coding: utf-8 -*-
"""
analiz.py - hedef_gercek.csv (Gazebo ENU yer gerçeği) ile gorev_kaydi.csv (ArduPilot NED/BODY)
çevrimdışı analizi, eksen bazlı P/I/D metrikleri ve çoklu uçuş karşılaştırma tablosu.
Koordinat sözleşmesi: Gazebo ENU x = NED e (Doğu), ENU y = NED n (Kuzey).
Kullanım:
  Tek uçuş       : python3 analiz.py [--hedef hedef_gercek.csv] [--gorev gorev_kaydi.csv]
  Karşılaştırma  : python3 analiz.py klasor_p klasor_pid [...]
"""

import argparse
import csv
import json
import math
import os
import sys

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon

import durum_makinesi as d
from main import ayarlari_getir


# Koordinat, kolon ve grafik sabitleri (ayar değil)
_ONDALIK = 3
_ENU_N_ISARET = 1.0
_ENU_E_ISARET = 1.0
_INIS_PLATFORM_YAW_KULLAN = True
_UZATMA_FAZLARI = ("DURDU", "SABIT")
_TAKIP_DURUM_ADI = "TAKIP"
_KAYIP_DURUM_ADI = "KAYIP_KURTARMA"
_INIS_OLAY_ADI = "INIS_DISARM"

_HEDEF_KOLONLARI = {
    "zaman": "timestamp_epoch", "faz": "faz", "yaw": "yaw_rad",
    "enu_n": "y", "enu_e": "x", "enu_vn": "vy", "enu_ve": "vx", "hiz": "hiz_mps",
}
_GOREV_ZORUNLU_KOLONLAR = {
    "zaman": "timestamp_epoch", "elapsed": "elapsed_sn", "adim": "adim", "durum": "durum",
    "irtifa": "irtifa_m", "drone_n": "drone_n", "drone_e": "drone_e",
    "drone_vn": "drone_vn", "drone_ve": "drone_ve", "drone_vd": "drone_vd",
    "tespit_var": "tespit_var", "kam_n": "kamera_hata_n", "kam_e": "kamera_hata_e",
    "kam_yatay": "kamera_yatay_hata_m", "kest_n": "kestirim_n", "kest_e": "kestirim_e",
    "kest_vn": "kestirim_vn", "kest_ve": "kestirim_ve", "kest_hiz": "kestirim_hiz_mps",
    "komut_vd": "komut_vd", "ucgen": "ucgen_ret_sayisi", "olay": "olay",
}
_GOREV_OPSIYONEL_KOLONLAR = {
    "hata_x_px": "hata_x_px", "hata_y_px": "hata_y_px", "piksel_hatasi_px": "piksel_hatasi_px",
    "merkez_sayaci": "merkez_sayaci",
    "pid_x_p": "pid_x_p", "pid_x_i": "pid_x_i", "pid_x_d": "pid_x_d",
    "pid_y_p": "pid_y_p", "pid_y_i": "pid_y_i", "pid_y_d": "pid_y_d",
    "ff_ileri": "ff_ileri", "ff_sag": "ff_sag",
    "komut_ileri": "komut_ileri", "komut_sag": "komut_sag",
    "komut_vn": "komut_vn", "komut_ve": "komut_ve",
}
_GOREV_KOLONLARI = dict(_GOREV_ZORUNLU_KOLONLAR, **_GOREV_OPSIYONEL_KOLONLAR)

_GRAFIK_DPI = 130
_YORUNGE_FIGSIZE = (7.5, 7.5)
_HATA_FIGSIZE = (10.0, 8.0)
_HIZ_FIGSIZE = (10.0, 8.0)
_PID_FIGSIZE = (10.5, 9.5)
_CIZGI_KALINLIK = 1.8
_INCE_CIZGI_KALINLIK = 1.1
_NOKTA_BOYUTU = 70.0
_YAZI_BOYUTU = 9.0
_GRID_ALFA = 0.35
_DIKEY_CIZGI_ALFA = 0.6
_KARE_ALFA = 0.25
_ESIK_STIL = "--"
_DIKEY_STIL = ":"
_KOMUT_STIL = "--"
_RENK_PLATFORM = "tab:red"
_RENK_DRONE = "tab:blue"
_RENK_KAMERA = "tab:orange"
_RENK_KESTIRIM = "tab:green"
_RENK_ESIK = "gray"
_RENK_INIS = "black"
_RENK_BASLANGIC = "tab:green"
_RENK_VN = "tab:blue"
_RENK_VE = "tab:orange"
_RENK_P = "tab:blue"
_RENK_I = "tab:green"
_RENK_D = "tab:red"
_RENK_FF = "tab:purple"


# --------------------------------------------------------------------------
# Yardımcılar
# --------------------------------------------------------------------------
def sayi_mi(deger):
    return isinstance(deger, (int, float)) and not isinstance(deger, bool) and math.isfinite(deger)


def anahtar_listeleri():
    hedef = ["zaman", "faz", "yaw", "enu_n", "enu_e", "enu_vn", "enu_ve", "hiz"]
    gorev_zorunlu = list(_GOREV_ZORUNLU_KOLONLAR.keys())
    gorev_opsiyonel = list(_GOREV_OPSIYONEL_KOLONLAR.keys())
    return True, {"hedef": hedef, "gorev_zorunlu": gorev_zorunlu, "gorev_opsiyonel": gorev_opsiyonel}


# --------------------------------------------------------------------------
# Ayar doğrulama
# --------------------------------------------------------------------------
def analiz_ayar_dogrula(analiz_ayar, goruntu_ayar, takip_ayar, ucus_ayar):
    if not all(isinstance(x, dict) for x in (analiz_ayar, goruntu_ayar, takip_ayar, ucus_ayar)):
        return False, "'analiz', 'goruntu', 'takip' ve 'ucus' bölümleri sözlük olmalı"
    cikti_adlari = (
        "ozet_json_dosyasi", "grafik_yorunge_dosyasi",
        "grafik_hata_dosyasi", "grafik_hiz_dosyasi", "grafik_pid_dosyasi",
    )
    for ad in cikti_adlari:
        if not (isinstance(analiz_ayar.get(ad), str) and len(analiz_ayar[ad]) > 0):
            return False, "analiz." + ad + " eksik/hatalı (metin)"
    dosyalar = [analiz_ayar[ad] for ad in cikti_adlari]
    if len(set(dosyalar)) != len(dosyalar):
        return False, "analiz çıktı dosya adları birbirinden farklı olmalı"
    for ad in ("son_durdu_uzatma_sn", "maks_esleme_bosluk_sn", "maks_inis_hatasi_m"):
        if not (sayi_mi(analiz_ayar.get(ad)) and analiz_ayar[ad] > 0):
            return False, "analiz." + ad + " eksik/hatalı (pozitif sayı)"
    for bolum, ad in (
        (goruntu_ayar, "hedef_kenar_m"),
        (takip_ayar, "takip_irtifasi_m"),
        (takip_ayar, "irtifa_ust_bant_m"),
        (takip_ayar, "irtifa_alt_bant_m"),
        (takip_ayar, "merkez_tolerans_px"),
        (ucus_ayar, "min_hiz_komut_hz"),
    ):
        if not (sayi_mi(bolum.get(ad)) and bolum[ad] > 0):
            return False, ad + " eksik/hatalı (pozitif sayı bekleniyor)"
    return True, "ANALIZ_AYARLARI_GECERLI"


# --------------------------------------------------------------------------
# CSV okuma
# --------------------------------------------------------------------------
def csv_oku(yol, zorunlu_kolonlar, sayisal_kolonlar, bos_izinli_kolonlar, zaman_kolonu, opsiyonel_kolonlar=()):
    if not os.path.isfile(yol):
        return False, "CSV bulunamadı: " + yol
    if os.path.getsize(yol) <= 0:
        return False, "CSV boş: " + yol
    satirlar = []
    try:
        with open(yol, "r", newline="", encoding="utf-8") as dosya:
            okuyucu = csv.DictReader(dosya)
            kolonlar = okuyucu.fieldnames
            if kolonlar is None:
                return False, "CSV başlığı yok: " + yol
            eksik = [k for k in zorunlu_kolonlar if k not in kolonlar]
            if eksik:
                return False, "CSV'de eksik kolon(lar) (" + yol + "): " + ", ".join(eksik)
            mevcut_opsiyonel = [k for k in opsiyonel_kolonlar if k in kolonlar]
            eksik_opsiyonel = [k for k in opsiyonel_kolonlar if k not in kolonlar]
            tum_sayisal = list(sayisal_kolonlar) + mevcut_opsiyonel
            tum_bos_izinli = set(bos_izinli_kolonlar) | set(mevcut_opsiyonel)

            for sira, ham in enumerate(okuyucu):
                satir = dict(ham)
                for kolon in eksik_opsiyonel:
                    satir[kolon] = None
                for kolon in tum_sayisal:
                    deger = ham.get(kolon)
                    if deger is None or deger.strip() == "":
                        if kolon in tum_bos_izinli:
                            satir[kolon] = None
                            continue
                        return False, "CSV'de boş zorunlu değer (" + yol + ", satır " + str(sira) + ", " + kolon + ")"
                    try:
                        sayi = float(deger)
                    except ValueError:
                        return False, "CSV'de sayısal olmayan değer (" + yol + ", satır " + str(sira) + ", " + kolon + ")"
                    if not math.isfinite(sayi):
                        return False, "CSV'de sonlu olmayan değer (" + yol + ", satır " + str(sira) + ", " + kolon + ")"
                    satir[kolon] = sayi
                satirlar.append(satir)
    except (OSError, csv.Error) as hata:
        return False, "CSV okunamadı (" + yol + "): " + str(hata)
    if len(satirlar) == 0:
        return False, "CSV'de veri satırı yok: " + yol
    zamanlar = [s[zaman_kolonu] for s in satirlar]
    for onceki, simdiki in zip(zamanlar, zamanlar[1:]):
        if simdiki <= onceki:
            return False, "timestamp_epoch artan sırada değil: " + yol
    return True, satirlar


# --------------------------------------------------------------------------
# Yer gerçeği dizileri ve zaman eşleme
# --------------------------------------------------------------------------
def hedef_dizileri_olustur(hedef_satirlari, hk):
    return True, {
        "t": np.array([s[hk["zaman"]] for s in hedef_satirlari], dtype=float),
        "n": np.array([_ENU_N_ISARET * s[hk["enu_n"]] for s in hedef_satirlari], dtype=float),
        "e": np.array([_ENU_E_ISARET * s[hk["enu_e"]] for s in hedef_satirlari], dtype=float),
        "vn": np.array([_ENU_N_ISARET * s[hk["enu_vn"]] for s in hedef_satirlari], dtype=float),
        "ve": np.array([_ENU_E_ISARET * s[hk["enu_ve"]] for s in hedef_satirlari], dtype=float),
        "hiz": np.array([s[hk["hiz"]] for s in hedef_satirlari], dtype=float),
        "yaw": np.array([s[hk["yaw"]] for s in hedef_satirlari], dtype=float),
        "son_faz": hedef_satirlari[len(hedef_satirlari) - 1][hk["faz"]],
    }


def hedef_durumu_zamanda(hd, t, analiz_ayar):
    """Yer gerçeği platform durumunu t anında verir (interpolasyon / ilk konum / DURDU uzatma)."""
    son = len(hd["t"]) - 1
    if t < hd["t"][0]:
        bosluk = hd["t"][0] - t
        if bosluk > analiz_ayar["maks_esleme_bosluk_sn"]:
            return False, "ESLESMEDI(hedef kaydından " + str(bosluk) + " sn önce)"
        indeks = 0
        tip = "ilk"
    elif t > hd["t"][son]:
        bosluk = t - hd["t"][son]
        if hd["son_faz"] not in _UZATMA_FAZLARI:
            return False, "ESLESMEDI(hedef kaydı sonrası, son faz=" + str(hd["son_faz"]) + ")"
        if bosluk > analiz_ayar["son_durdu_uzatma_sn"]:
            return False, "ESLESMEDI(son_durdu_uzatma_sn aşıldı: " + str(bosluk) + " sn)"
        indeks = son
        tip = "uzatma"
    else:
        return True, {
            "n": float(np.interp(t, hd["t"], hd["n"])), "e": float(np.interp(t, hd["t"], hd["e"])),
            "vn": float(np.interp(t, hd["t"], hd["vn"])), "ve": float(np.interp(t, hd["t"], hd["ve"])),
            "hiz": float(np.interp(t, hd["t"], hd["hiz"])), "yaw": float(np.interp(t, hd["t"], hd["yaw"])),
            "tip": "interp",
        }
    return True, {"n": float(hd["n"][indeks]), "e": float(hd["e"][indeks]), "vn": float(hd["vn"][indeks]),
                  "ve": float(hd["ve"][indeks]), "hiz": float(hd["hiz"][indeks]),
                  "yaw": float(hd["yaw"][indeks]), "tip": tip}


def zaman_esle_ve_hesapla(hedef_satirlari, gorev_satirlari, analiz_ayar):
    hk = _HEDEF_KOLONLARI
    gk = _GOREV_KOLONLARI
    ok, hd = hedef_dizileri_olustur(hedef_satirlari, hk)
    if not ok:
        return False, hd

    kayitlar = []
    dongu_zamanlari = []
    inis_satiri = None
    eslesmeyen = 0
    telemetri_yok = 0
    for satir in gorev_satirlari:
        olay = satir[gk["olay"]] if satir[gk["olay"]] is not None else ""
        if olay == _INIS_OLAY_ADI:
            inis_satiri = satir
            continue
        dongu_zamanlari.append(satir[gk["zaman"]])
        if satir[gk["drone_n"]] is None or satir[gk["drone_e"]] is None:
            telemetri_yok += 1
            continue
        kayit = {
            "t": satir[gk["zaman"]], "elapsed": satir[gk["elapsed"]], "durum": satir[gk["durum"]],
            "irtifa": satir[gk["irtifa"]], "drone_n": satir[gk["drone_n"]], "drone_e": satir[gk["drone_e"]],
            "drone_vn": satir[gk["drone_vn"]], "drone_ve": satir[gk["drone_ve"]],
            "komut_ileri": satir.get(gk["komut_ileri"]), "komut_sag": satir.get(gk["komut_sag"]),
            "komut_vn": satir.get(gk["komut_vn"]), "komut_ve": satir.get(gk["komut_ve"]),
            "tespit_var": (satir[gk["tespit_var"]] is not None and satir[gk["tespit_var"]] > 0),
            "hata_x_px": satir.get(gk["hata_x_px"]), "hata_y_px": satir.get(gk["hata_y_px"]),
            "piksel_hatasi_px": satir.get(gk["piksel_hatasi_px"]),
            "merkez_sayaci": satir.get(gk["merkez_sayaci"]),
            "pid_x_p": satir.get(gk["pid_x_p"]), "pid_x_i": satir.get(gk["pid_x_i"]), "pid_x_d": satir.get(gk["pid_x_d"]),
            "pid_y_p": satir.get(gk["pid_y_p"]), "pid_y_i": satir.get(gk["pid_y_i"]), "pid_y_d": satir.get(gk["pid_y_d"]),
            "ff_ileri": satir.get(gk["ff_ileri"]), "ff_sag": satir.get(gk["ff_sag"]),
            "kam_n": satir[gk["kam_n"]], "kam_e": satir[gk["kam_e"]], "kam_yatay": satir[gk["kam_yatay"]],
            "kest_hiz": satir[gk["kest_hiz"]], "ucgen": satir[gk["ucgen"]],
            "eslesti": False, "hedef_n": None, "hedef_e": None, "hedef_vn": None, "hedef_ve": None,
            "hedef_hiz": None, "gercek_hata_n": None, "gercek_hata_e": None, "gercek_yatay": None,
            "kam_fark": None, "kest_hiz_hata": None,
        }
        ok, durum = hedef_durumu_zamanda(hd, kayit["t"], analiz_ayar)
        if not ok:
            eslesmeyen += 1
            kayitlar.append(kayit)
            continue
        kayit["eslesti"] = True
        kayit["hedef_n"] = durum["n"]
        kayit["hedef_e"] = durum["e"]
        kayit["hedef_vn"] = durum["vn"]
        kayit["hedef_ve"] = durum["ve"]
        kayit["hedef_hiz"] = durum["hiz"]
        kayit["gercek_hata_n"] = durum["n"] - kayit["drone_n"]
        kayit["gercek_hata_e"] = durum["e"] - kayit["drone_e"]
        kayit["gercek_yatay"] = math.hypot(kayit["gercek_hata_n"], kayit["gercek_hata_e"])
        if kayit["tespit_var"] and kayit["kam_n"] is not None and kayit["kam_e"] is not None:
            kayit["kam_fark"] = math.hypot(kayit["kam_n"] - kayit["gercek_hata_n"],
                                           kayit["kam_e"] - kayit["gercek_hata_e"])
        if kayit["kest_hiz"] is not None:
            kayit["kest_hiz_hata"] = abs(kayit["kest_hiz"] - durum["hiz"])
        kayitlar.append(kayit)

    if len(kayitlar) == 0:
        return False, "Eşleştirilecek normal döngü satırı yok (telemetri_yok=" + str(telemetri_yok) + ")"
    return True, {"kayitlar": kayitlar, "dongu_zamanlari": dongu_zamanlari, "inis_satiri": inis_satiri,
                  "hd": hd, "eslesmeyen": eslesmeyen, "telemetri_yok": telemetri_yok}


# --------------------------------------------------------------------------
# Metrikler
# --------------------------------------------------------------------------
def istatistik(degerler):
    if len(degerler) == 0:
        return False, "VERI_YOK"
    return True, {
        "ortalama": sum(degerler) / len(degerler),
        "rms": math.sqrt(sum(x * x for x in degerler) / len(degerler)),
        "maks": max(degerler),
        "adet": len(degerler),
    }


def pid_bilesen_istatistigi(kayitlar, anahtar):
    degerler = [k[anahtar] for k in kayitlar if k[anahtar] is not None]
    if len(degerler) == 0:
        return None
    mutlak = [abs(x) for x in degerler]
    return {
        "ort_mutlak": sum(mutlak) / len(mutlak),
        "rms": math.sqrt(sum(x * x for x in degerler) / len(degerler)),
        "maks_mutlak": max(mutlak),
        "ortalama": sum(degerler) / len(degerler),
        "adet": len(degerler),
    }


def pid_ozeti_hesapla(kayitlar):
    takip_satirlari = [k for k in kayitlar if k["durum"] in (_TAKIP_DURUM_ADI, "SON_ORTALAMA") and k["tespit_var"]]
    if len(takip_satirlari) == 0:
        takip_satirlari = [k for k in kayitlar if k["tespit_var"]]
    x_p = pid_bilesen_istatistigi(takip_satirlari, "pid_x_p")
    x_i = pid_bilesen_istatistigi(takip_satirlari, "pid_x_i")
    x_d = pid_bilesen_istatistigi(takip_satirlari, "pid_x_d")
    y_p = pid_bilesen_istatistigi(takip_satirlari, "pid_y_p")
    y_i = pid_bilesen_istatistigi(takip_satirlari, "pid_y_i")
    y_d = pid_bilesen_istatistigi(takip_satirlari, "pid_y_d")
    if all(v is None for v in (x_p, x_i, x_d, y_p, y_i, y_d)):
        return None
    return {
        "x": {"p": x_p, "i": x_i, "d": x_d},
        "y": {"p": y_p, "i": y_i, "d": y_d},
    }


def inis_dogrula(es, analiz_ayar, goruntu_ayar, gk):
    satir = es["inis_satiri"]
    if satir is None:
        return False, "INIS_DISARM_SATIRI_YOK"
    ok, durum = hedef_durumu_zamanda(es["hd"], satir[gk["zaman"]], analiz_ayar)
    if not ok:
        return False, "INIS_PLATFORM_ESLEMESI_BASARISIZ: " + str(durum)
    if satir[gk["drone_n"]] is None or satir[gk["drone_e"]] is None:
        return False, "INIS_DISARM_SATIRINDA_KONUM_YOK"
    d_n = satir[gk["drone_n"]] - durum["n"]
    d_e = satir[gk["drone_e"]] - durum["e"]
    if _INIS_PLATFORM_YAW_KULLAN:
        dx = d_e * math.cos(durum["yaw"]) + d_n * math.sin(durum["yaw"])
        dy = -d_e * math.sin(durum["yaw"]) + d_n * math.cos(durum["yaw"])
    else:
        dx = d_e
        dy = d_n
    yarim = goruntu_ayar["hedef_kenar_m"] / 2.0
    merkez_hatasi = math.hypot(d_n, d_e)
    return True, {
        "inis_dx_m": dx, "inis_dy_m": dy, "inis_dx_dunya_dogu_m": d_e, "inis_dy_dunya_kuzey_m": d_n,
        "inis_merkez_hatasi_m": merkez_hatasi,
        "platform_icinde": abs(dx) <= yarim and abs(dy) <= yarim,
        "inis_hatasi_esik_altinda": merkez_hatasi <= analiz_ayar["maks_inis_hatasi_m"],
        "son_irtifa_m": satir[gk["irtifa"]], "inis_elapsed_sn": satir[gk["elapsed"]],
        "drone_n": satir[gk["drone_n"]], "drone_e": satir[gk["drone_e"]],
        "platform_n": durum["n"], "platform_e": durum["e"], "platform_yaw_rad": durum["yaw"],
        "platform_eslesme_tipi": durum["tip"],
    }


def adim_yaniti_hesapla(kayitlar, durma_esigi=0.1):
    """
    İlk TAKIP yaklaşımından adım yanıtı metriklerini hesaplar:
    - baslangic_mesafe_m: ilk eşleşen TAKIP anındaki yatay hedef mesafesi (d0)
    - yukselme_suresi_sn: %10 -> %90 ilerleme yükselme süresi (rise time, lineer interpolasyonlu)
    - asma_m / asma_yuzde: başlangıç hedef doğrultusu boyunca hedefi geçme miktarı (overshoot)
    """
    ilk_indeks = None
    for i, k in enumerate(kayitlar):
        if k["durum"] == _TAKIP_DURUM_ADI and k["eslesti"]:
            ilk_indeks = i
            break
    if ilk_indeks is None:
        return None

    ilk = kayitlar[ilk_indeks]
    r_n0 = ilk["gercek_hata_n"]
    r_e0 = ilk["gercek_hata_e"]
    d0 = math.hypot(r_n0, r_e0)
    if d0 < 0.3:
        return None
    u_n = r_n0 / d0
    u_e = r_e0 / d0

    seri = []
    hareketli_goruldu = False
    t90_gecici = None
    for k in kayitlar[ilk_indeks:]:
        if k["durum"] == "TARAMA":
            break
        if t90_gecici is not None and k["durum"] not in (_TAKIP_DURUM_ADI, "SON_ORTALAMA"):
            break
        if not k["eslesti"]:
            continue
        if k["hedef_hiz"] is not None and k["hedef_hiz"] > durma_esigi:
            hareketli_goruldu = True
        e_par = k["gercek_hata_n"] * u_n + k["gercek_hata_e"] * u_e
        ilerleme = 1.0 - (e_par / d0)
        if t90_gecici is None and ilerleme >= 0.90:
            t90_gecici = k["elapsed"]
        if hareketli_goruldu and t90_gecici is not None and (k["elapsed"] - t90_gecici) > 8.0:
            break
        seri.append((k["elapsed"], e_par, ilerleme))

    if len(seri) < 2:
        return None

    def esik_zamani(esik):
        for (t_a, _ea, p_a), (t_b, _eb, p_b) in zip(seri, seri[1:]):
            if p_a >= esik:
                return t_a
            if p_b >= esik:
                dp = p_b - p_a
                if dp <= 0.0:
                    return t_b
                return t_a + (esik - p_a) * (t_b - t_a) / dp
        return None

    t10 = esik_zamani(0.10)
    t90 = esik_zamani(0.90)
    yukselme_suresi = None if (t10 is None or t90 is None or t90 < t10) else (t90 - t10)
    asma_m = max(0.0, max(-e_par for _t, e_par, _p in seri))
    asma_yuzde = 100.0 * asma_m / d0
    return {
        "baslangic_mesafe_m": d0,
        "yukselme_suresi_sn": yukselme_suresi,
        "asma_m": asma_m,
        "asma_yuzde": asma_yuzde,
    }


def metrikleri_hesapla(es, analiz_ayar, goruntu_ayar, takip_ayar, ucus_ayar, inis_ayar=None):
    gk = _GOREV_KOLONLARI
    kayitlar = es["kayitlar"]
    zamanlar = es["dongu_zamanlari"]
    araliklar = [sonraki - once for once, sonraki in zip(zamanlar, zamanlar[1:])]
    if len(araliklar) == 0 or sum(araliklar) <= 0:
        return False, "Hz hesaplamak için yeterli döngü satırı yok"
    ortalama_hz = len(araliklar) / sum(araliklar)

    elapsed_listesi = [k["elapsed"] for k in kayitlar]
    if es["inis_satiri"] is not None:
        elapsed_listesi.append(es["inis_satiri"][gk["elapsed"]])
    toplam_sure = max(elapsed_listesi)

    tespit_adedi = sum(1 for k in kayitlar if k["tespit_var"])
    ucgen_degerleri = [k["ucgen"] for k in kayitlar if k["ucgen"] is not None]
    ucgen_toplam = max(ucgen_degerleri) if ucgen_degerleri else 0.0

    gecisler = []
    durum_sureleri = {}
    for onceki, sonraki in zip(kayitlar, kayitlar[1:]):
        durum_sureleri[onceki["durum"]] = durum_sureleri.get(onceki["durum"], 0.0) + (sonraki["elapsed"] - onceki["elapsed"])
        if onceki["durum"] != sonraki["durum"]:
            gecisler.append({"elapsed_sn": sonraki["elapsed"], "kimden": onceki["durum"], "kime": sonraki["durum"]})

    ust_irtifa = takip_ayar["takip_irtifasi_m"] + takip_ayar["irtifa_ust_bant_m"]
    alt_irtifa = takip_ayar["takip_irtifasi_m"] - takip_ayar["irtifa_alt_bant_m"]

    alcak = [
        k for k in kayitlar
        if k["irtifa"] is not None and alt_irtifa <= k["irtifa"] <= ust_irtifa
        and k["durum"] == _TAKIP_DURUM_ADI
    ]
    alcak_eslesen = [k for k in alcak if k["eslesti"]]
    ok_g, gercek_ist = istatistik([k["gercek_yatay"] for k in alcak_eslesen])
    ok_k, kamera_ist = istatistik([k["kam_yatay"] for k in alcak if k["tespit_var"] and k["kam_yatay"] is not None])
    ok_px, piksel_ist = istatistik([k["piksel_hatasi_px"] for k in alcak if k["tespit_var"] and k["piksel_hatasi_px"] is not None])
    ok_h, hiz_ist = istatistik([k["kest_hiz_hata"] for k in alcak_eslesen if k["kest_hiz_hata"] is not None])
    alcak_metrik = {
        "adim_sayisi": len(alcak), "eslesen_adim_sayisi": len(alcak_eslesen),
        "gercek_yatay_hata_m": gercek_ist if ok_g else None,
        "kamera_yatay_hata_m": kamera_ist if ok_k else None,
        "piksel_hatasi_px": piksel_ist if ok_px else None,
        "kestirici_hiz_hatasi_ortalama_mps": hiz_ist["ortalama"] if ok_h else None,
    }

    durma_esigi = inis_ayar["durma_hiz_esigi_mps"] if isinstance(inis_ayar, dict) else 0.1
    hareketli_3m = [
        k for k in kayitlar
        if k["durum"] == _TAKIP_DURUM_ADI
        and k["irtifa"] is not None and alt_irtifa <= k["irtifa"] <= ust_irtifa
        and k["eslesti"] and k["hedef_hiz"] is not None and k["hedef_hiz"] > durma_esigi
    ]
    ok_hm, hareketli_3m_ist = istatistik([k["gercek_yatay"] for k in hareketli_3m])
    ok_hm_px, hareketli_3m_px = istatistik(
        [k["piksel_hatasi_px"] for k in hareketli_3m if k["tespit_var"] and k["piksel_hatasi_px"] is not None]
    )
    adim_yaniti = adim_yaniti_hesapla(kayitlar, durma_esigi=durma_esigi)

    kayip_sayisi = 1 if (len(kayitlar) > 0 and kayitlar[0]["durum"] == _KAYIP_DURUM_ADI) else 0
    kayip_sayisi += sum(1 for g in gecisler if g["kime"] == _KAYIP_DURUM_ADI)
    toplam_kayip_suresi = durum_sureleri.get(_KAYIP_DURUM_ADI, 0.0)
    kam_farklar = [k["kam_fark"] for k in kayitlar if k["kam_fark"] is not None]
    ok_f, fark_ist = istatistik(kam_farklar)

    pid_ozet = pid_ozeti_hesapla(kayitlar)
    ok_i, inis = inis_dogrula(es, analiz_ayar, goruntu_ayar, gk)
    return True, {
        "toplam_sure_sn": toplam_sure, "adim_sayisi": len(zamanlar), "ortalama_hz": ortalama_hz,
        "min_hiz_komut_hz": ucus_ayar["min_hiz_komut_hz"],
        "hz_yeterli": ortalama_hz >= ucus_ayar["min_hiz_komut_hz"],
        "tespit_orani_yuzde": 100.0 * tespit_adedi / len(zamanlar),
        "ucgen_ret_gozlemi": ucgen_toplam,
        "eslesmeyen_satir": es["eslesmeyen"], "telemetri_yok_satir": es["telemetri_yok"],
        "durum_gecisleri": gecisler, "durum_sureleri_sn": durum_sureleri,
        "alcak_takip": alcak_metrik,
        "hareketli_3m_takip": {
            "adim_sayisi": len(hareketli_3m),
            "gercek_yatay_hata_m": hareketli_3m_ist if ok_hm else None,
            "piksel_hatasi_px": hareketli_3m_px if ok_hm_px else None,
        },
        "adim_yaniti": adim_yaniti,
        "pid_bilesenleri": pid_ozet,
        "kayip_sayisi": kayip_sayisi,
        "toplam_kayip_suresi_sn": toplam_kayip_suresi,
        "kamera_vs_gercek_fark_m": fark_ist if ok_f else None,
        "inis": inis if ok_i else None, "inis_hata_mesaji": None if ok_i else str(inis),
    }


# --------------------------------------------------------------------------
# Grafikler
# --------------------------------------------------------------------------
def dizi(kayitlar, anahtar):
    return np.array([np.nan if k[anahtar] is None else k[anahtar] for k in kayitlar], dtype=float)


def grafik_kaydet(fig, yol):
    try:
        fig.tight_layout()
        fig.savefig(yol, dpi=_GRAFIK_DPI)
    except Exception as hata:
        plt.close(fig)
        return False, "GRAFIK_KAYDEDILEMEDI(" + yol + "): " + str(hata)
    plt.close(fig)
    if not os.path.isfile(yol) or os.path.getsize(yol) <= 0:
        return False, "GRAFIK_DOSYASI_YOK_VEYA_BOS: " + yol
    return True, yol


def grafik_yorunge(es, met, analiz_ayar, goruntu_ayar):
    kayitlar = es["kayitlar"]
    hd = es["hd"]
    fig, ax = plt.subplots(figsize=_YORUNGE_FIGSIZE)
    ax.plot(hd["e"], hd["n"], color=_RENK_PLATFORM, linewidth=_CIZGI_KALINLIK, label="Gerçek platform yörüngesi")
    ax.plot(dizi(kayitlar, "drone_e"), dizi(kayitlar, "drone_n"), color=_RENK_DRONE,
            linewidth=_INCE_CIZGI_KALINLIK, label="Drone yörüngesi")
    ax.scatter([hd["e"][0]], [hd["n"][0]], s=_NOKTA_BOYUTU, color=_RENK_BASLANGIC,
               label="Platform başlangıcı")
    inis = met["inis"]
    if inis is not None:
        yarim = goruntu_ayar["hedef_kenar_m"] / 2.0
        koseler = []
        for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
            px = sx * yarim
            py = sy * yarim
            koseler.append((inis["platform_e"] + px * math.cos(inis["platform_yaw_rad"]) - py * math.sin(inis["platform_yaw_rad"]),
                            inis["platform_n"] + px * math.sin(inis["platform_yaw_rad"]) + py * math.cos(inis["platform_yaw_rad"])))
        ax.add_patch(Polygon(koseler, closed=True, facecolor=_RENK_PLATFORM, edgecolor=_RENK_PLATFORM,
                             alpha=_KARE_ALFA, label="Son platform karesi"))
        ax.scatter([inis["drone_e"]], [inis["drone_n"]], s=_NOKTA_BOYUTU, color=_RENK_INIS, marker="x",
                   label="Gerçek disarm iniş noktası")
    ax.set_xlabel("Doğu (m)", fontsize=_YAZI_BOYUTU)
    ax.set_ylabel("Kuzey (m)", fontsize=_YAZI_BOYUTU)
    ax.set_title("2D yörünge: platform ve drone", fontsize=_YAZI_BOYUTU)
    ax.set_aspect("equal", adjustable="datalim")
    ax.grid(True, alpha=_GRID_ALFA)
    ax.legend(fontsize=_YAZI_BOYUTU)
    return grafik_kaydet(fig, analiz_ayar["grafik_yorunge_dosyasi"])


def grafik_hata_irtifa(es, met, analiz_ayar, takip_ayar):
    kayitlar = es["kayitlar"]
    x = dizi(kayitlar, "elapsed")
    fig, (ust, alt) = plt.subplots(2, 1, sharex=True, figsize=_HATA_FIGSIZE)
    ust.plot(x, dizi(kayitlar, "irtifa"), color=_RENK_DRONE, linewidth=_CIZGI_KALINLIK, label="İrtifa h(t)")
    ust.axhline(takip_ayar["takip_irtifasi_m"] + takip_ayar["irtifa_ust_bant_m"],
                color=_RENK_KESTIRIM, linestyle=_ESIK_STIL, linewidth=_INCE_CIZGI_KALINLIK,
                label="Takip üst bandı")
    ust.axhline(takip_ayar["takip_irtifasi_m"] - takip_ayar["irtifa_alt_bant_m"],
                color=_RENK_KAMERA, linestyle=_ESIK_STIL, linewidth=_INCE_CIZGI_KALINLIK,
                label="Takip alt bandı")
    for gecis in met["durum_gecisleri"]:
        for eksen in (ust, alt):
            eksen.axvline(gecis["elapsed_sn"], color=_RENK_ESIK, linestyle=_DIKEY_STIL, alpha=_DIKEY_CIZGI_ALFA)
        ust.text(gecis["elapsed_sn"], ust.get_ylim()[1], gecis["kimden"] + "→" + gecis["kime"], rotation="vertical",
                 va="top", ha="right", fontsize=_YAZI_BOYUTU)
    ust.set_ylabel("İrtifa (m)", fontsize=_YAZI_BOYUTU)
    ust.set_title("İrtifa ve durum geçişleri", fontsize=_YAZI_BOYUTU)
    ust.grid(True, alpha=_GRID_ALFA)
    ust.legend(fontsize=_YAZI_BOYUTU)
    alt.plot(x, dizi(kayitlar, "gercek_yatay"), color=_RENK_PLATFORM, linewidth=_CIZGI_KALINLIK,
             label="Yer-gerçeği yatay hata")
    alt.plot(x, dizi(kayitlar, "kam_yatay"), color=_RENK_KAMERA, linewidth=_INCE_CIZGI_KALINLIK,
             label="Kamera yatay hata")
    alt.axhline(analiz_ayar["maks_inis_hatasi_m"], color=_RENK_INIS, linestyle=_ESIK_STIL,
                label="Maks. iniş hatası")
    alt.set_xlabel("Görev süresi (sn)", fontsize=_YAZI_BOYUTU)
    alt.set_ylabel("Yatay hata (m)", fontsize=_YAZI_BOYUTU)
    alt.grid(True, alpha=_GRID_ALFA)
    alt.legend(fontsize=_YAZI_BOYUTU)
    return grafik_kaydet(fig, analiz_ayar["grafik_hata_dosyasi"])


def grafik_hiz_kestirim(es, analiz_ayar):
    kayitlar = es["kayitlar"]
    x = dizi(kayitlar, "elapsed")
    fig, (ust, alt) = plt.subplots(2, 1, sharex=True, figsize=_HIZ_FIGSIZE)
    ust.plot(x, dizi(kayitlar, "hedef_hiz"), color=_RENK_PLATFORM, linewidth=_CIZGI_KALINLIK,
             label="Gerçek platform hızı")
    ust.plot(x, dizi(kayitlar, "kest_hiz"), color=_RENK_KESTIRIM, linewidth=_INCE_CIZGI_KALINLIK,
             label="Alpha-Beta kestirilen hız")
    ust.set_ylabel("Hız (m/s)", fontsize=_YAZI_BOYUTU)
    ust.set_title("Platform hızı ve kestirim", fontsize=_YAZI_BOYUTU)
    ust.grid(True, alpha=_GRID_ALFA)
    ust.legend(fontsize=_YAZI_BOYUTU)

    body_var = any(k["komut_ileri"] is not None for k in kayitlar)
    alt.plot(x, dizi(kayitlar, "drone_vn"), color=_RENK_VN, linewidth=_CIZGI_KALINLIK, label="Drone vn (NED)")
    alt.plot(x, dizi(kayitlar, "drone_ve"), color=_RENK_VE, linewidth=_CIZGI_KALINLIK, label="Drone ve (NED)")
    if body_var:
        alt.plot(x, dizi(kayitlar, "komut_ileri"), color=_RENK_VN, linewidth=_INCE_CIZGI_KALINLIK,
                 linestyle=_KOMUT_STIL, label="Komut ileri (BODY)")
        alt.plot(x, dizi(kayitlar, "komut_sag"), color=_RENK_VE, linewidth=_INCE_CIZGI_KALINLIK,
                 linestyle=_KOMUT_STIL, label="Komut sağ (BODY)")
    else:
        alt.plot(x, dizi(kayitlar, "komut_vn"), color=_RENK_VN, linewidth=_INCE_CIZGI_KALINLIK,
                 linestyle=_KOMUT_STIL, label="Komut vn")
        alt.plot(x, dizi(kayitlar, "komut_ve"), color=_RENK_VE, linewidth=_INCE_CIZGI_KALINLIK,
                 linestyle=_KOMUT_STIL, label="Komut ve")
    alt.set_xlabel("Görev süresi (sn)", fontsize=_YAZI_BOYUTU)
    alt.set_ylabel("Hız (m/s)", fontsize=_YAZI_BOYUTU)
    alt.grid(True, alpha=_GRID_ALFA)
    alt.legend(fontsize=_YAZI_BOYUTU)
    return grafik_kaydet(fig, analiz_ayar["grafik_hiz_dosyasi"])


def grafik_pid_bilesenleri(es, met, analiz_ayar, takip_ayar):
    kayitlar = es["kayitlar"]
    if met["pid_bilesenleri"] is None:
        return True, "PID_KOLONLARI_YOK_ATLANDI"
    x = dizi(kayitlar, "elapsed")
    fig, (ust, orta, alt) = plt.subplots(3, 1, sharex=True, figsize=_PID_FIGSIZE)

    ust.plot(x, dizi(kayitlar, "hata_x_px"), color=_RENK_VN, linewidth=_INCE_CIZGI_KALINLIK, label="hata_x (px)")
    ust.plot(x, dizi(kayitlar, "hata_y_px"), color=_RENK_VE, linewidth=_INCE_CIZGI_KALINLIK, label="hata_y (px)")
    ust.plot(x, dizi(kayitlar, "piksel_hatasi_px"), color=_RENK_INIS, linewidth=_CIZGI_KALINLIK, label="Toplam piksel hatası")
    ust.axhline(takip_ayar["merkez_tolerans_px"], color=_RENK_KESTIRIM, linestyle=_ESIK_STIL,
                label="Merkez toleransı (" + str(int(takip_ayar["merkez_tolerans_px"])) + " px)")
    ust.set_ylabel("Hata (px)", fontsize=_YAZI_BOYUTU)
    ust.set_title("Piksel hatası ve eksen bazlı PID bileşenleri", fontsize=_YAZI_BOYUTU)
    ust.grid(True, alpha=_GRID_ALFA)
    ust.legend(fontsize=_YAZI_BOYUTU, ncol=2)

    orta.plot(x, dizi(kayitlar, "pid_x_p"), color=_RENK_P, linewidth=_CIZGI_KALINLIK, label="PID_X P")
    orta.plot(x, dizi(kayitlar, "pid_x_i"), color=_RENK_I, linewidth=_CIZGI_KALINLIK, label="PID_X I")
    orta.plot(x, dizi(kayitlar, "pid_x_d"), color=_RENK_D, linewidth=_INCE_CIZGI_KALINLIK, label="PID_X D")
    orta.plot(x, dizi(kayitlar, "ff_sag"), color=_RENK_FF, linewidth=_INCE_CIZGI_KALINLIK,
              linestyle=_KOMUT_STIL, label="FF sağ")
    orta.set_ylabel("X çıkış (m/s)", fontsize=_YAZI_BOYUTU)
    orta.grid(True, alpha=_GRID_ALFA)
    orta.legend(fontsize=_YAZI_BOYUTU, ncol=4)

    alt.plot(x, dizi(kayitlar, "pid_y_p"), color=_RENK_P, linewidth=_CIZGI_KALINLIK, label="PID_Y P")
    alt.plot(x, dizi(kayitlar, "pid_y_i"), color=_RENK_I, linewidth=_CIZGI_KALINLIK, label="PID_Y I")
    alt.plot(x, dizi(kayitlar, "pid_y_d"), color=_RENK_D, linewidth=_INCE_CIZGI_KALINLIK, label="PID_Y D")
    alt.plot(x, dizi(kayitlar, "ff_ileri"), color=_RENK_FF, linewidth=_INCE_CIZGI_KALINLIK,
             linestyle=_KOMUT_STIL, label="FF ileri")
    alt.set_xlabel("Görev süresi (sn)", fontsize=_YAZI_BOYUTU)
    alt.set_ylabel("Y çıkış (m/s)", fontsize=_YAZI_BOYUTU)
    alt.grid(True, alpha=_GRID_ALFA)
    alt.legend(fontsize=_YAZI_BOYUTU, ncol=4)

    for gecis in met["durum_gecisleri"]:
        for eksen in (ust, orta, alt):
            eksen.axvline(gecis["elapsed_sn"], color=_RENK_ESIK, linestyle=_DIKEY_STIL, alpha=_DIKEY_CIZGI_ALFA)

    return grafik_kaydet(fig, analiz_ayar["grafik_pid_dosyasi"])


# --------------------------------------------------------------------------
# Çıktılar
# --------------------------------------------------------------------------
def json_hazirla(nesne):
    if isinstance(nesne, dict):
        return {str(k): json_hazirla(v) for k, v in nesne.items()}
    if isinstance(nesne, (list, tuple)):
        return [json_hazirla(v) for v in nesne]
    if isinstance(nesne, (bool, np.bool_)):
        return bool(nesne)
    if isinstance(nesne, (int, np.integer)):
        return int(nesne)
    if isinstance(nesne, (float, np.floating)):
        return float(nesne) if math.isfinite(float(nesne)) else None
    return nesne


def ozet_json_yaz(yol, ozet):
    try:
        with open(yol, "w", encoding="utf-8") as dosya:
            json.dump(json_hazirla(ozet), dosya, ensure_ascii=False, indent=2, allow_nan=False)
        with open(yol, "r", encoding="utf-8") as dosya:
            geri = json.load(dosya)
    except (OSError, ValueError) as hata:
        return False, "OZET_JSON_YAZILAMADI(" + yol + "): " + str(hata)
    if not isinstance(geri, dict) or os.path.getsize(yol) <= 0:
        return False, "OZET_JSON_DOGRULANAMADI: " + yol
    return True, yol


def _pid_satir_metni(eksen_verisi):
    def f(bilesen):
        if bilesen is None:
            return "-"
        return f"{bilesen['ort_mutlak']:.{_ONDALIK}f} (maks {bilesen['maks_mutlak']:.{_ONDALIK}f})"
    return "P=" + f(eksen_verisi["p"]) + " | I=" + f(eksen_verisi["i"]) + " | D=" + f(eksen_verisi["d"])


def rapor_yazdir(met, kriterler, basarili, analiz_ayar):
    def y(deger):
        return "-" if deger is None else str(round(deger, _ONDALIK))

    baslik = "GÖREV ANALİZ RAPORU"
    print("=" * len(baslik))
    print(baslik)
    print("=" * len(baslik))
    print("Toplam süre / adım          : " + y(met["toplam_sure_sn"]) + " sn / " + str(met["adim_sayisi"]))
    print("Ortalama komut Hz           : " + y(met["ortalama_hz"]) + " (min " + y(met["min_hiz_komut_hz"]) + ")")
    print("Tespit oranı / üçgen ret    : %" + y(met["tespit_orani_yuzde"]) + " / " + y(met["ucgen_ret_gozlemi"]))
    print("Eşleşmeyen / telemetri yok  : " + str(met["eslesmeyen_satir"]) + " / " + str(met["telemetri_yok_satir"]))
    print("Durum geçişleri:")
    for g in met["durum_gecisleri"]:
        print("  t=" + y(g["elapsed_sn"]) + " " + g["kimden"] + " -> " + g["kime"])
    print("Durum süreleri (sn):")
    for ad, sure in met["durum_sureleri_sn"].items():
        print("  " + str(ad) + ": " + y(sure))
    alcak = met["alcak_takip"]
    print("Alçak irtifa takip (adım " + str(alcak["adim_sayisi"]) + ", eşleşen " + str(alcak["eslesen_adim_sayisi"]) + "):")
    gi = alcak["gercek_yatay_hata_m"]
    ki = alcak["kamera_yatay_hata_m"]
    pxi = alcak["piksel_hatasi_px"]
    print("  Yer-gerçeği ort/RMS/maks    : " + (y(gi["ortalama"]) + " / " + y(gi["rms"]) + " / " + y(gi["maks"]) if gi else "-") + " m")
    print("  Kamera ort/maks             : " + (y(ki["ortalama"]) + " / " + y(ki["maks"]) if ki else "-") + " m")
    print("  Piksel hatası ort/maks      : " + (y(pxi["ortalama"]) + " / " + y(pxi["maks"]) if pxi else "-") + " px")
    print("  Kestirici hız hatası ort    : " + y(alcak["kestirici_hiz_hatasi_ortalama_mps"]) + " m/s")
    hm = met["hareketli_3m_takip"]["gercek_yatay_hata_m"]
    print("  Hareketli 3m ort/maks       : " + (y(hm["ortalama"]) + " / " + y(hm["maks"]) if hm else "-") + " m")
    ay = met.get("adim_yaniti")
    if ay is not None:
        print("Adım yanıtı (ilk TAKIP, d0=" + y(ay["baslangic_mesafe_m"]) + " m):")
        print("  Yükselme süresi (%10-%90)   : " + y(ay["yukselme_suresi_sn"]) + " sn")
        print("  Aşma (overshoot)            : " + y(ay["asma_m"]) + " m (%" + y(ay["asma_yuzde"]) + ")")
    pid = met["pid_bilesenleri"]
    if pid is not None:
        print("PID bileşenleri (ort |.| ve maks |.|, m/s):")
        print("  PID_X : " + _pid_satir_metni(pid["x"]))
        print("  PID_Y : " + _pid_satir_metni(pid["y"]))
    print("Kayıp sayısı / toplam süre  : " + str(met["kayip_sayisi"]) + " / " + y(met["toplam_kayip_suresi_sn"]) + " sn")
    fark = met["kamera_vs_gercek_fark_m"]
    print("Kamera vs gerçek fark ort   : " + (y(fark["ortalama"]) if fark else "-") + " m")
    inis = met["inis"]
    if inis is None:
        print("İNİŞ: doğrulanamadı -> " + str(met["inis_hata_mesaji"]))
    else:
        print("İNİŞ: dx=" + y(inis["inis_dx_m"]) + " dy=" + y(inis["inis_dy_m"]) + " m (platform çerçevesi), merkez hatası="
              + y(inis["inis_merkez_hatasi_m"]) + " m, son irtifa=" + y(inis["son_irtifa_m"]) + " m")
        print("  platform_icinde=" + str(inis["platform_icinde"]) + ", hata<=eşik(" + y(analiz_ayar["maks_inis_hatasi_m"])
              + ")=" + str(inis["inis_hatasi_esik_altinda"]))
    print("Kriterler:")
    for ad, deger in kriterler.items():
        print("  " + ad + ": " + str(deger))
    print("ANALİZ SONUCU: " + ("BAŞARILI" if basarili else "BAŞARISIZ"))
    return True, "RAPOR_YAZILDI"


# --------------------------------------------------------------------------
# Ana akış
# --------------------------------------------------------------------------
def veri_yukle_ve_hesapla(veri, hedef_yolu, gorev_yolu):
    analiz_ayar, goruntu_ayar, takip_ayar, ucus_ayar, inis_ayar = (
        veri["analiz"], veri["goruntu"], veri["takip"], veri["ucus"], veri["inis_gorevi"])
    ok, mesaj = analiz_ayar_dogrula(analiz_ayar, goruntu_ayar, takip_ayar, ucus_ayar)
    if not ok:
        return False, mesaj
    ok, anahtarlar = anahtar_listeleri()
    if not ok:
        return False, str(anahtarlar)
    hk = _HEDEF_KOLONLARI
    gk = _GOREV_KOLONLARI

    hedef_zorunlu = [hk[a] for a in anahtarlar["hedef"]]
    hedef_sayisal = [hk[a] for a in anahtarlar["hedef"] if a != "faz"]
    ok, hedef_satirlari = csv_oku(hedef_yolu, hedef_zorunlu, hedef_sayisal, [], hk["zaman"])
    if not ok:
        return False, str(hedef_satirlari)

    gorev_zorunlu = [gk[a] for a in anahtarlar["gorev_zorunlu"]]
    gorev_sayisal = [gk[a] for a in anahtarlar["gorev_zorunlu"] if a not in ("durum", "olay")]
    gorev_bos_izinli = [gk[a] for a in anahtarlar["gorev_zorunlu"] if a not in ("durum", "olay", "zaman", "elapsed", "adim")]
    gorev_opsiyonel = [gk[a] for a in anahtarlar["gorev_opsiyonel"]]
    ok, gorev_satirlari = csv_oku(
        gorev_yolu, gorev_zorunlu, gorev_sayisal, gorev_bos_izinli, gk["zaman"],
        opsiyonel_kolonlar=gorev_opsiyonel,
    )
    if not ok:
        return False, str(gorev_satirlari)

    ok, es = zaman_esle_ve_hesapla(hedef_satirlari, gorev_satirlari, analiz_ayar)
    if not ok:
        return False, str(es)
    ok, met = metrikleri_hesapla(es, analiz_ayar, goruntu_ayar, takip_ayar, ucus_ayar, inis_ayar)
    if not ok:
        return False, str(met)
    return True, {"es": es, "met": met}


def _pid_kompakt_metin(pid_ozet, eksen):
    if pid_ozet is None or pid_ozet.get(eksen) is None:
        return "-"
    e = pid_ozet[eksen]
    parcalar = []
    for k in ("p", "i", "d"):
        v = e.get(k)
        parcalar.append("-" if v is None else f"{v['ort_mutlak']:.{_ONDALIK}f}")
    return "/".join(parcalar)


def karsilastirma_tablosu_yazdir(satirlar):
    def fmt(deger, ondalik=_ONDALIK):
        return "-" if deger is None else f"{deger:.{ondalik}f}"

    basliklar = [
        "Senaryo", "Takip Ort (m)", "Takip Maks (m)", "Hata Ort (px)",
        "Rise (sn)", "Aşma (%)", "Kayıp", "Kayıp (sn)", "İniş (m)",
        "PID_X |P|/|I|/|D|", "PID_Y |P|/|I|/|D|",
    ]
    matris = []
    for s in satirlar:
        matris.append([
            s["senaryo"], fmt(s["takip_ort_m"]), fmt(s["takip_maks_m"]), fmt(s["hata_ort_px"], 1),
            fmt(s["rise_sn"], 2), fmt(s["asma_yuzde"], 1),
            str(s["kayip_sayisi"]), fmt(s["kayip_sure_sn"]), fmt(s["inis_hata_m"]),
            s["pid_x_ozet"], s["pid_y_ozet"],
        ])
    genislikler = [
        max(len(basliklar[i]), *(len(r[i]) for r in matris))
        for i in range(len(basliklar))
    ]
    ayirac = "-+-".join("-" * w for w in genislikler)
    print(" | ".join(basliklar[i].ljust(genislikler[i]) if i == 0 else basliklar[i].rjust(genislikler[i])
                     for i in range(len(basliklar))))
    print(ayirac)
    for r in matris:
        print(" | ".join(r[i].ljust(genislikler[i]) if i == 0 else r[i].rjust(genislikler[i])
                         for i in range(len(r))))
    return True, "TABLO_YAZILDI"


def klasorleri_karsilastir(veri, klasorler):
    satirlar = []
    for klasor in klasorler:
        if not os.path.isdir(klasor):
            print("[HATA] Klasör bulunamadı: " + str(klasor))
            return False
        hedef_yolu = os.path.join(klasor, veri["kayit"]["csv_dosyasi"])
        gorev_yolu = os.path.join(klasor, veri["gorev_kaydi"]["csv_dosyasi"])
        ok, sonuc = veri_yukle_ve_hesapla(veri, hedef_yolu, gorev_yolu)
        if not ok:
            print("[HATA] (" + klasor + ") " + str(sonuc))
            return False
        met = sonuc["met"]
        # Hareketli takip verisi varsa onu, sabit hedef testlerinde alçak takip verisini kullan
        takip_ist = met["hareketli_3m_takip"]["gercek_yatay_hata_m"]
        if takip_ist is None:
            takip_ist = met["alcak_takip"]["gercek_yatay_hata_m"]
        px_ist = met["hareketli_3m_takip"]["piksel_hatasi_px"]
        if px_ist is None:
            px_ist = met["alcak_takip"]["piksel_hatasi_px"]
        inis = met["inis"]
        pid = met["pid_bilesenleri"]
        ay = met.get("adim_yaniti")
        satirlar.append({
            "senaryo": os.path.basename(os.path.normpath(klasor)),
            "takip_ort_m": None if takip_ist is None else takip_ist["ortalama"],
            "takip_maks_m": None if takip_ist is None else takip_ist["maks"],
            "hata_ort_px": None if px_ist is None else px_ist["ortalama"],
            "rise_sn": None if ay is None else ay["yukselme_suresi_sn"],
            "asma_yuzde": None if ay is None else ay["asma_yuzde"],
            "kayip_sayisi": met["kayip_sayisi"],
            "kayip_sure_sn": met["toplam_kayip_suresi_sn"],
            "inis_hata_m": None if inis is None else inis["inis_merkez_hatasi_m"],
            "pid_x_ozet": _pid_kompakt_metin(pid, "x"),
            "pid_y_ozet": _pid_kompakt_metin(pid, "y"),
        })
    ok, mesaj = karsilastirma_tablosu_yazdir(satirlar)
    if not ok:
        print("[HATA] Tablo yazdırılamadı: " + str(mesaj))
        return False
    return True


def analiz_calistir(veri, hedef_yolu, gorev_yolu):
    analiz_ayar, goruntu_ayar, takip_ayar = (veri["analiz"], veri["goruntu"], veri["takip"])
    ok, sonuc = veri_yukle_ve_hesapla(veri, hedef_yolu, gorev_yolu)
    if not ok:
        print("[HATA] " + str(sonuc))
        return False
    es, met = sonuc["es"], sonuc["met"]

    grafik_sonuclari = []
    for isim, fonksiyon in (
        ("yorunge", lambda: grafik_yorunge(es, met, analiz_ayar, goruntu_ayar)),
        ("hata_irtifa", lambda: grafik_hata_irtifa(es, met, analiz_ayar, takip_ayar)),
        ("hiz_kestirim", lambda: grafik_hiz_kestirim(es, analiz_ayar)),
        ("pid_bilesenleri", lambda: grafik_pid_bilesenleri(es, met, analiz_ayar, takip_ayar)),
    ):
        ok, mesaj = fonksiyon()
        grafik_sonuclari.append(ok)
        print("[GRAFIK " + isim + "] " + str(ok) + " | " + str(mesaj))

    inis = met["inis"]
    kriterler = {
        "hz_yeterli": bool(met["hz_yeterli"]),
        "inis_disarm_mevcut": es["inis_satiri"] is not None,
        "platform_icinde": bool(inis is not None and inis["platform_icinde"]),
        "inis_hatasi_esik_altinda": bool(inis is not None and inis["inis_hatasi_esik_altinda"]),
        "alcak_takip_metrigi_var": met["alcak_takip"]["gercek_yatay_hata_m"] is not None,
        "grafikler_yazildi": all(grafik_sonuclari),
        "ozet_json_yazildi": True,
    }
    basarili = all(kriterler.values())
    ozet = {"metrikler": met, "kriterler": kriterler, "basarili": basarili,
            "dosyalar": {"hedef_csv": hedef_yolu, "gorev_csv": gorev_yolu}}
    ok, mesaj = ozet_json_yaz(analiz_ayar["ozet_json_dosyasi"], ozet)
    print("[OZET JSON] " + str(ok) + " | " + str(mesaj))
    if not ok:
        kriterler["ozet_json_yazildi"] = False
        basarili = False
    ok, mesaj = rapor_yazdir(met, kriterler, basarili, analiz_ayar)
    if not ok:
        print("[HATA] Rapor yazdırılamadı: " + str(mesaj))
        return False
    return basarili


def coklu_hedef_tablosu_hesapla(kayit_yolu, sdf_yolu, sdf_zorla=False):
    """coklu_hedef_kaydi.json + hareketli_inis.sdf üzerinden hedef başına satır metriklerini hesaplar."""
    if not os.path.isfile(kayit_yolu):
        return False, "COKLU_KAYIT_BULUNAMADI: " + str(kayit_yolu)
    try:
        with open(kayit_yolu, "r", encoding="utf-8") as dosya:
            kayit = json.load(dosya)
    except (OSError, ValueError) as hata:
        return False, "COKLU_KAYIT_OKUNAMADI: " + str(hata)

    ok_sdf, sdf_modeller = d.sdf_model_merkezleri_oku(sdf_yolu)
    if not ok_sdf:
        sdf_modeller = {}

    maks_tur = kayit.get("maks_tur", 2)
    toplam_wp = kayit.get("toplam_wp", 0)
    satirlar = []
    for h in kayit.get("hedefler", []):
        inildi = bool(h.get("inildi"))
        inis_ned = h.get("inis_ned") if inildi else None
        sdf_model = h.get("sdf_model")
        gercek_merkez = None
        if not sdf_zorla and isinstance(h.get("gercek_merkez_ned"), dict):
            gercek_merkez = h["gercek_merkez_ned"]
        elif sdf_model and sdf_model in sdf_modeller:
            gercek_merkez = sdf_modeller[sdf_model]
        elif isinstance(h.get("sdf_merkez_ned"), dict):
            gercek_merkez = h["sdf_merkez_ned"]

        inis_hatasi_m = None
        if inildi and isinstance(inis_ned, dict) and isinstance(gercek_merkez, dict):
            inis_hatasi_m = math.hypot(inis_ned["n"] - gercek_merkez["n"], inis_ned["e"] - gercek_merkez["e"])
        elif inildi and sayi_mi(h.get("inis_hatasi_m")):
            inis_hatasi_m = float(h["inis_hatasi_m"])

        tur = h.get("tur")
        wp_no = h.get("wp_no")
        sure = h.get("kilit_inis_sure_sn")
        satirlar.append({
            "ad": h.get("ad", ""),
            "hedef": h.get("etiket") or h.get("ad", "-"),
            "inildi": inildi,
            "tur_metin": (str(tur) + "/" + str(maks_tur)) if (inildi and tur is not None) else "-",
            "wp_metin": ("WP " + str(wp_no) + ("/" + str(toplam_wp) if toplam_wp else "")) if (inildi and wp_no is not None) else "-",
            "kilit_inis_sure_sn": sure if (inildi and sayi_mi(sure)) else None,
            "inis_hatasi_m": inis_hatasi_m,
        })
    return True, {"senaryo": kayit.get("senaryo"), "gorev_sonucu": kayit.get("gorev_sonucu"), "satirlar": satirlar}


def coklu_hedef_tablosu_yazdir(satirlar):
    """Çoklu hedef analizi için hedef sayısı kadar satırdan oluşan tek özet tabloyu basar."""
    if len(satirlar) == 0:
        return False, "TABLO_SATIRI_YOK"

    basliklar = ["Hedef", "Tur", "Waypoint", "Kilit->İniş (sn)", "İniş Hatası (m)"]
    matris = []
    for s in satirlar:
        sure_str = "-" if s["kilit_inis_sure_sn"] is None else ("{:.2f}".format(s["kilit_inis_sure_sn"]))
        hata_str = "-" if s["inis_hatasi_m"] is None else ("{:.3f}".format(s["inis_hatasi_m"]))
        matris.append([s["hedef"], s["tur_metin"], s["wp_metin"], sure_str, hata_str])

    genislikler = [
        max(len(basliklar[i]), *(len(r[i]) for r in matris))
        for i in range(len(basliklar))
    ]
    ayirac = "-+-".join("-" * w for w in genislikler)
    print(" | ".join(basliklar[i].ljust(genislikler[i]) if i == 0 else basliklar[i].rjust(genislikler[i])
                     for i in range(len(basliklar))))
    print(ayirac)
    for r in matris:
        print(" | ".join(r[i].ljust(genislikler[i]) if i == 0 else r[i].rjust(genislikler[i])
                         for i in range(len(basliklar))))
    return True, "TABLO_YAZILDI"


def coklu_hedef_analiz_calistir(veri, kayit_yolu=None, sdf_yolu=None):
    analiz_ayar = veri["analiz"]
    hedef_kayit = kayit_yolu if kayit_yolu is not None else analiz_ayar.get("coklu_hedef_kayit_dosyasi", "coklu_hedef_kaydi.json")
    hedef_sdf = sdf_yolu if sdf_yolu is not None else analiz_ayar.get("sdf_dosyasi", "hareketli_inis.sdf")
    if not os.path.isfile(hedef_sdf):
        betik_sdf = os.path.join(os.path.dirname(os.path.abspath(__file__)), hedef_sdf)
        if os.path.isfile(betik_sdf):
            hedef_sdf = betik_sdf

    ok, sonuc = coklu_hedef_tablosu_hesapla(hedef_kayit, hedef_sdf, sdf_zorla=(sdf_yolu is not None))
    if not ok:
        print("[HATA] " + str(sonuc))
        return False
    ok_t, mesaj = coklu_hedef_tablosu_yazdir(sonuc["satirlar"])
    if not ok_t:
        print("[HATA] " + str(mesaj))
        return False
    return True


def main():
    ayristirici = argparse.ArgumentParser(description="Yer-gerçeği görev analizi")
    ayristirici.add_argument("klasorler", nargs="*",
                             help="Karşılaştırılacak uçuş klasörleri (verilirse tek tablo basar)")
    ayristirici.add_argument("--hedef", default=None)
    ayristirici.add_argument("--gorev", default=None)
    ayristirici.add_argument("--coklu", default=None,
                             help="Çoklu hedef kayıt JSON dosyası (varsayılan: coklu_hedef_kaydi.json)")
    ayristirici.add_argument("--sdf", default=None,
                             help="Hedef merkezlerinin okunacağı SDF dosyası (varsayılan: hareketli_inis.sdf)")
    argumanlar = ayristirici.parse_args()

    veri = ayarlari_getir()
    if len(argumanlar.klasorler) > 0:
        if argumanlar.hedef is not None or argumanlar.gorev is not None:
            print("[HATA] Klasör listesi ile --hedef/--gorev birlikte kullanılamaz")
            return False
        return klasorleri_karsilastir(veri, argumanlar.klasorler)

    varsayilan_coklu = veri["analiz"].get("coklu_hedef_kayit_dosyasi", "coklu_hedef_kaydi.json")
    coklu_secildi = (
        argumanlar.coklu is not None
        or argumanlar.sdf is not None
        or (
            argumanlar.hedef is None
            and argumanlar.gorev is None
            and veri["tarama"].get("coklu_hedef_modu")
            and os.path.isfile(varsayilan_coklu)
        )
    )
    if coklu_secildi:
        return coklu_hedef_analiz_calistir(veri, kayit_yolu=argumanlar.coklu, sdf_yolu=argumanlar.sdf)

    hedef_yolu = argumanlar.hedef if argumanlar.hedef is not None else veri["kayit"]["csv_dosyasi"]
    gorev_yolu = argumanlar.gorev if argumanlar.gorev is not None else veri["gorev_kaydi"]["csv_dosyasi"]
    if not (isinstance(hedef_yolu, str) and len(hedef_yolu) > 0 and isinstance(gorev_yolu, str) and len(gorev_yolu) > 0):
        print("[HATA] Hedef/görev CSV yolu belirlenemedi")
        return False
    return analiz_calistir(veri, hedef_yolu, gorev_yolu)


if __name__ == "__main__":
    sys.exit(int(not main()))

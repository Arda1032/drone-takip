# -*- coding: utf-8 -*-
"""
analiz.py - hedef_gercek.csv (Gazebo ENU yer gerçeği) ile gorev_kaydi.csv (ArduPilot NED) çevrimdışı analizi.
Koordinat sözleşmesi: Gazebo ENU x = NED e (Doğu), ENU y = NED n (Kuzey).
Kullanım: python3 analiz.py [--hedef hedef_gercek.csv] [--gorev gorev_kaydi.csv]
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
_GOREV_KOLONLARI = {
    "zaman": "timestamp_epoch", "elapsed": "elapsed_sn", "adim": "adim", "durum": "durum",
    "irtifa": "irtifa_m", "drone_n": "drone_n", "drone_e": "drone_e",
    "drone_vn": "drone_vn", "drone_ve": "drone_ve", "drone_vd": "drone_vd",
    "tespit_var": "tespit_var", "kam_n": "kamera_hata_n", "kam_e": "kamera_hata_e",
    "kam_yatay": "kamera_yatay_hata_m", "kest_n": "kestirim_n", "kest_e": "kestirim_e",
    "kest_vn": "kestirim_vn", "kest_ve": "kestirim_ve", "kest_hiz": "kestirim_hiz_mps",
    "komut_vn": "komut_vn", "komut_ve": "komut_ve", "komut_vd": "komut_vd",
    "ucgen": "ucgen_ret_sayisi", "olay": "olay",
}

_GRAFIK_DPI = 130
_YORUNGE_FIGSIZE = (7.5, 7.5)
_HATA_FIGSIZE = (10.0, 8.0)
_HIZ_FIGSIZE = (10.0, 8.0)
_CIZGI_KALINLIK = 1.8
_INCE_CIZGI_KALINLIK = 1.0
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


# --------------------------------------------------------------------------
# Yardımcılar
# --------------------------------------------------------------------------
def sayi_mi(deger):
    return isinstance(deger, (int, float)) and not isinstance(deger, bool) and math.isfinite(deger)


def anahtar_listeleri():
    hedef = ["zaman", "faz", "yaw", "enu_n", "enu_e", "enu_vn", "enu_ve", "hiz"]
    gorev = ["zaman", "elapsed", "adim", "durum", "irtifa", "drone_n", "drone_e", "drone_vn", "drone_ve",
             "drone_vd", "tespit_var", "kam_n", "kam_e", "kam_yatay", "kest_n", "kest_e", "kest_vn", "kest_ve",
             "kest_hiz", "komut_vn", "komut_ve", "komut_vd", "ucgen", "olay"]
    return True, {"hedef": hedef, "gorev": gorev}


# --------------------------------------------------------------------------
# Ayar doğrulama
# --------------------------------------------------------------------------
def analiz_ayar_dogrula(analiz_ayar, goruntu_ayar, takip_ayar, ucus_ayar):
    if not all(isinstance(x, dict) for x in (analiz_ayar, goruntu_ayar, takip_ayar, ucus_ayar)):
        return False, "'analiz', 'goruntu', 'takip' ve 'ucus' bölümleri sözlük olmalı"
    for ad in ("ozet_json_dosyasi", "grafik_yorunge_dosyasi", "grafik_hata_dosyasi", "grafik_hiz_dosyasi"):
        if not (isinstance(analiz_ayar.get(ad), str) and len(analiz_ayar[ad]) > 0):
            return False, "analiz." + ad + " eksik/hatalı (metin)"
    dosyalar = [analiz_ayar[ad] for ad in ("ozet_json_dosyasi", "grafik_yorunge_dosyasi",
                                           "grafik_hata_dosyasi", "grafik_hiz_dosyasi")]
    if len(set(dosyalar)) != len(dosyalar):
        return False, "analiz çıktı dosya adları birbirinden farklı olmalı"
    for ad in ("son_durdu_uzatma_sn", "maks_esleme_bosluk_sn", "maks_inis_hatasi_m"):
        if not (sayi_mi(analiz_ayar.get(ad)) and analiz_ayar[ad] > 0):
            return False, "analiz." + ad + " eksik/hatalı (pozitif sayı)"
    for bolum, ad in ((goruntu_ayar, "hedef_kenar_m"), (takip_ayar, "takip_irtifasi_m"),
                      (takip_ayar, "irtifa_bant_m"), (takip_ayar, "takip_yatay_tolerans_m"),
                      (ucus_ayar, "min_hiz_komut_hz")):
        if not (sayi_mi(bolum.get(ad)) and bolum[ad] > 0):
            return False, ad + " eksik/hatalı (pozitif sayı bekleniyor)"
    return True, "ANALIZ_AYARLARI_GECERLI"


# --------------------------------------------------------------------------
# CSV okuma
# --------------------------------------------------------------------------
def csv_oku(yol, zorunlu_kolonlar, sayisal_kolonlar, bos_izinli_kolonlar, zaman_kolonu):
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
            for sira, ham in enumerate(okuyucu):
                satir = dict(ham)
                for kolon in sayisal_kolonlar:
                    deger = ham.get(kolon)
                    if deger is None or deger.strip() == "":
                        if kolon in bos_izinli_kolonlar:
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
            "komut_vn": satir[gk["komut_vn"]], "komut_ve": satir[gk["komut_ve"]],
            "tespit_var": (satir[gk["tespit_var"]] is not None and satir[gk["tespit_var"]] > 0),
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
    return True, {"ortalama": sum(degerler) / len(degerler),
                  "rms": math.sqrt(sum(x * x for x in degerler) / len(degerler)),
                  "maks": max(degerler), "adet": len(degerler)}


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

    esik_irtifa = takip_ayar["takip_irtifasi_m"] + takip_ayar["irtifa_bant_m"]
    alcak = [k for k in kayitlar if k["irtifa"] is not None and k["irtifa"] <= esik_irtifa
             and k["durum"] == _TAKIP_DURUM_ADI]
    alcak_eslesen = [k for k in alcak if k["eslesti"]]
    ok_g, gercek_ist = istatistik([k["gercek_yatay"] for k in alcak_eslesen])
    ok_k, kamera_ist = istatistik([k["kam_yatay"] for k in alcak if k["tespit_var"] and k["kam_yatay"] is not None])
    ok_h, hiz_ist = istatistik([k["kest_hiz_hata"] for k in alcak_eslesen if k["kest_hiz_hata"] is not None])
    alcak_metrik = {
        "adim_sayisi": len(alcak), "eslesen_adim_sayisi": len(alcak_eslesen),
        "gercek_yatay_hata_m": gercek_ist if ok_g else None,
        "kamera_yatay_hata_m": kamera_ist if ok_k else None,
        "kestirici_hiz_hatasi_ortalama_mps": hiz_ist["ortalama"] if ok_h else None,
    }
    durma_esigi = inis_ayar["durma_hiz_esigi_mps"] if isinstance(inis_ayar, dict) else 0.1
    alt_irtifa = takip_ayar["takip_irtifasi_m"] - takip_ayar["irtifa_bant_m"]
    ust_irtifa = takip_ayar["takip_irtifasi_m"] + takip_ayar["irtifa_bant_m"]
    hareketli_3m = [
        k for k in kayitlar
        if k["durum"] == _TAKIP_DURUM_ADI
        and k["irtifa"] is not None and alt_irtifa <= k["irtifa"] <= ust_irtifa
        and k["eslesti"] and k["hedef_hiz"] is not None and k["hedef_hiz"] > durma_esigi
    ]
    ok_hm, hareketli_3m_ist = istatistik([k["gercek_yatay"] for k in hareketli_3m])
    kayip_sayisi = 1 if (len(kayitlar) > 0 and kayitlar[0]["durum"] == _KAYIP_DURUM_ADI) else 0
    kayip_sayisi += sum(1 for g in gecisler if g["kime"] == _KAYIP_DURUM_ADI)
    toplam_kayip_suresi = durum_sureleri.get(_KAYIP_DURUM_ADI, 0.0)
    kam_farklar = [k["kam_fark"] for k in kayitlar if k["kam_fark"] is not None]
    ok_f, fark_ist = istatistik(kam_farklar)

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
        },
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
    alt.axhline(takip_ayar["takip_yatay_tolerans_m"], color=_RENK_KESTIRIM, linestyle=_ESIK_STIL,
                label="Takip toleransı")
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
    alt.plot(x, dizi(kayitlar, "drone_vn"), color=_RENK_VN, linewidth=_CIZGI_KALINLIK, label="Drone vn")
    alt.plot(x, dizi(kayitlar, "drone_ve"), color=_RENK_VE, linewidth=_CIZGI_KALINLIK, label="Drone ve")
    alt.plot(x, dizi(kayitlar, "komut_vn"), color=_RENK_VN, linewidth=_INCE_CIZGI_KALINLIK,
             linestyle=_KOMUT_STIL, label="Komut vn")
    alt.plot(x, dizi(kayitlar, "komut_ve"), color=_RENK_VE, linewidth=_INCE_CIZGI_KALINLIK,
             linestyle=_KOMUT_STIL, label="Komut ve")
    alt.set_xlabel("Görev süresi (sn)", fontsize=_YAZI_BOYUTU)
    alt.set_ylabel("Hız (m/s)", fontsize=_YAZI_BOYUTU)
    alt.grid(True, alpha=_GRID_ALFA)
    alt.legend(fontsize=_YAZI_BOYUTU)
    return grafik_kaydet(fig, analiz_ayar["grafik_hiz_dosyasi"])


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
    print("  Yer-gerçeği ort/RMS/maks    : " + (y(gi["ortalama"]) + " / " + y(gi["rms"]) + " / " + y(gi["maks"]) if gi else "-") + " m")
    print("  Kamera ort/maks             : " + (y(ki["ortalama"]) + " / " + y(ki["maks"]) if ki else "-") + " m")
    print("  Kestirici hız hatası ort    : " + y(alcak["kestirici_hiz_hatasi_ortalama_mps"]) + " m/s")
    hm = met["hareketli_3m_takip"]["gercek_yatay_hata_m"]
    print("  Hareketli 3m ort/maks       : " + (y(hm["ortalama"]) + " / " + y(hm["maks"]) if hm else "-") + " m")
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
    gorev_zorunlu = [gk[a] for a in anahtarlar["gorev"]]
    gorev_sayisal = [gk[a] for a in anahtarlar["gorev"] if a not in ("durum", "olay")]
    gorev_bos_izinli = [gk[a] for a in anahtarlar["gorev"] if a not in ("durum", "olay", "zaman", "elapsed", "adim")]
    ok, gorev_satirlari = csv_oku(gorev_yolu, gorev_zorunlu, gorev_sayisal, gorev_bos_izinli, gk["zaman"])
    if not ok:
        return False, str(gorev_satirlari)

    ok, es = zaman_esle_ve_hesapla(hedef_satirlari, gorev_satirlari, analiz_ayar)
    if not ok:
        return False, str(es)
    ok, met = metrikleri_hesapla(es, analiz_ayar, goruntu_ayar, takip_ayar, ucus_ayar, inis_ayar)
    if not ok:
        return False, str(met)
    return True, {"es": es, "met": met}


def karsilastirma_tablosu_yazdir(satirlar):
    def fmt(deger):
        return "-" if deger is None else f"{deger:.{_ONDALIK}f}"

    basliklar = [
        "Senaryo", "Takip Ort (m)", "Takip Maks (m)",
        "Kayıp (adet)", "Kayıp Süre (sn)", "İniş Hatası (m)",
    ]
    matris = []
    for s in satirlar:
        matris.append([
            s["senaryo"], fmt(s["takip_ort_m"]), fmt(s["takip_maks_m"]),
            str(s["kayip_sayisi"]), fmt(s["kayip_sure_sn"]), fmt(s["inis_hata_m"]),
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
        hm = met["hareketli_3m_takip"]["gercek_yatay_hata_m"]
        inis = met["inis"]
        satirlar.append({
            "senaryo": os.path.basename(os.path.normpath(klasor)),
            "takip_ort_m": None if hm is None else hm["ortalama"],
            "takip_maks_m": None if hm is None else hm["maks"],
            "kayip_sayisi": met["kayip_sayisi"],
            "kayip_sure_sn": met["toplam_kayip_suresi_sn"],
            "inis_hata_m": None if inis is None else inis["inis_merkez_hatasi_m"],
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
    for isim, fonksiyon in (("yorunge", lambda: grafik_yorunge(es, met, analiz_ayar, goruntu_ayar)),
                            ("hata_irtifa", lambda: grafik_hata_irtifa(es, met, analiz_ayar, takip_ayar)),
                            ("hiz_kestirim", lambda: grafik_hiz_kestirim(es, analiz_ayar))):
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


def main():
    ayristirici = argparse.ArgumentParser(description="Yer-gerçeği görev analizi")
    ayristirici.add_argument("klasorler", nargs="*",
                             help="Karşılaştırılacak uçuş klasörleri (verilirse tek tablo basar)")
    ayristirici.add_argument("--hedef", default=None)
    ayristirici.add_argument("--gorev", default=None)
    argumanlar = ayristirici.parse_args()

    veri = ayarlari_getir()
    if len(argumanlar.klasorler) > 0:
        if argumanlar.hedef is not None or argumanlar.gorev is not None:
            print("[HATA] Klasör listesi ile --hedef/--gorev birlikte kullanılamaz")
            return False
        return klasorleri_karsilastir(veri, argumanlar.klasorler)

    hedef_yolu = argumanlar.hedef if argumanlar.hedef is not None else veri["kayit"]["csv_dosyasi"]
    gorev_yolu = argumanlar.gorev if argumanlar.gorev is not None else veri["gorev_kaydi"]["csv_dosyasi"]
    if not (isinstance(hedef_yolu, str) and len(hedef_yolu) > 0 and isinstance(gorev_yolu, str) and len(gorev_yolu) > 0):
        print("[HATA] Hedef/görev CSV yolu belirlenemedi")
        return False
    return analiz_calistir(veri, hedef_yolu, gorev_yolu)


if __name__ == "__main__":
    sys.exit(int(not main()))
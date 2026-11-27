# -*- coding: utf-8 -*-
"""
analiz.py - Aşama 5: hedef_gercek.csv (Gazebo ENU yer gerçeği) ile gorev_kaydi.csv (ArduPilot NED) çevrimdışı analizi.
Koordinat sözleşmesi: Gazebo ENU x = NED e (Doğu), ENU y = NED n (Kuzey) (ayarlar.json "analiz" ile parametrik).
Tüm sayısal değerler, kolon ve dosya adları ayarlar.json'dan gelir. Tüm fonksiyonlar bool veya (bool, veri) döner.
Kullanım: python3 analiz.py --ayar ayarlar.json [--hedef hedef_gercek.csv] [--gorev gorev_kaydi.csv]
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


# --------------------------------------------------------------------------
# Yardımcılar
# --------------------------------------------------------------------------
def sayi_mi(deger):
    return isinstance(deger, (int, float)) and not isinstance(deger, bool) and math.isfinite(deger)


def tam_sayi_mi(deger):
    return sayi_mi(deger) and float(deger).is_integer()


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
        return False, "'analiz', 'goruntu', 'takip' ve 'ucus' bölümleri JSON nesnesi olmalı"
    ok, anahtarlar = anahtar_listeleri()
    if not ok:
        return False, anahtarlar
    for bolum, ad in (("hedef", "hedef_kolonlari"), ("gorev", "gorev_kolonlari")):
        esleme = analiz_ayar.get(ad)
        if not isinstance(esleme, dict):
            return False, "analiz." + ad + " eksik/hatalı (sözlük)"
        for anahtar in anahtarlar[bolum]:
            if not (isinstance(esleme.get(anahtar), str) and len(esleme[anahtar]) > 0):
                return False, "analiz." + ad + "." + anahtar + " eksik/hatalı (metin)"
    for ad in ("enu_n_isaret", "enu_e_isaret"):
        if not (sayi_mi(analiz_ayar.get(ad)) and analiz_ayar[ad] != 0):
            return False, "analiz." + ad + " eksik/hatalı (sıfırdan farklı sayı)"
    if not isinstance(analiz_ayar.get("inis_platform_yaw_kullan"), bool):
        return False, "analiz.inis_platform_yaw_kullan eksik/hatalı (bool)"
    liste = analiz_ayar.get("uzatma_fazlari")
    if not (isinstance(liste, list) and len(liste) > 0 and all(isinstance(e, str) and len(e) > 0 for e in liste)):
        return False, "analiz.uzatma_fazlari eksik/hatalı (boş olmayan metin listesi)"
    metinler = ["takip_durum_adi", "inis_olay_adi", "ozet_json_dosyasi", "grafik_yorunge_dosyasi",
                "grafik_hata_dosyasi", "grafik_hiz_dosyasi", "esik_cizgi_stili", "dikey_cizgi_stili",
                "komut_cizgi_stili", "renk_platform", "renk_drone", "renk_kamera", "renk_kestirim",
                "renk_esik", "renk_inis", "renk_baslangic", "renk_vn", "renk_ve"]
    for ad in metinler:
        if not (isinstance(analiz_ayar.get(ad), str) and len(analiz_ayar[ad]) > 0):
            return False, "analiz." + ad + " eksik/hatalı (metin)"
    dosyalar = [analiz_ayar[ad] for ad in ("ozet_json_dosyasi", "grafik_yorunge_dosyasi",
                                           "grafik_hata_dosyasi", "grafik_hiz_dosyasi")]
    if len(set(dosyalar)) != len(dosyalar):
        return False, "analiz çıktı dosya adları birbirinden farklı olmalı"
    pozitif = ["son_durdu_uzatma_sn", "maks_esleme_bosluk_sn", "maks_inis_hatasi_m", "yuzde_carpani",
               "yarim_bolen", "cizgi_kalinlik", "ince_cizgi_kalinlik", "nokta_boyutu", "yazi_boyutu",
               "grid_alfa", "dikey_cizgi_alfa", "kare_alfa"]
    for ad in pozitif:
        if not (sayi_mi(analiz_ayar.get(ad)) and analiz_ayar[ad] > 0):
            return False, "analiz." + ad + " eksik/hatalı (pozitif sayı)"
    for ad in ("grid_alfa", "dikey_cizgi_alfa", "kare_alfa"):
        if analiz_ayar[ad] > 1.0:
            return False, "analiz." + ad + " 1.0 değerini aşamaz"
    if not (tam_sayi_mi(analiz_ayar.get("grafik_dpi")) and analiz_ayar["grafik_dpi"] > 0):
        return False, "analiz.grafik_dpi eksik/hatalı (pozitif tam sayı)"
    if not (tam_sayi_mi(analiz_ayar.get("ondalik_hane")) and analiz_ayar["ondalik_hane"] >= 0):
        return False, "analiz.ondalik_hane eksik/hatalı (negatif olmayan tam sayı)"
    for ad in ("yorunge_figsize", "hata_figsize", "hiz_figsize"):
        boyut = analiz_ayar.get(ad)
        if not (isinstance(boyut, list) and len(boyut) == 2 and all(sayi_mi(e) and e > 0 for e in boyut)):
            return False, "analiz." + ad + " eksik/hatalı ([genislik, yukseklik] pozitif sayılar)"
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
def hedef_dizileri_olustur(hedef_satirlari, hk, analiz_ayar):
    isaret_n = analiz_ayar["enu_n_isaret"]
    isaret_e = analiz_ayar["enu_e_isaret"]
    return True, {
        "t": np.array([s[hk["zaman"]] for s in hedef_satirlari], dtype=float),
        "n": np.array([isaret_n * s[hk["enu_n"]] for s in hedef_satirlari], dtype=float),
        "e": np.array([isaret_e * s[hk["enu_e"]] for s in hedef_satirlari], dtype=float),
        "vn": np.array([isaret_n * s[hk["enu_vn"]] for s in hedef_satirlari], dtype=float),
        "ve": np.array([isaret_e * s[hk["enu_ve"]] for s in hedef_satirlari], dtype=float),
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
        if hd["son_faz"] not in analiz_ayar["uzatma_fazlari"]:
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
    hk = analiz_ayar["hedef_kolonlari"]
    gk = analiz_ayar["gorev_kolonlari"]
    ok, hd = hedef_dizileri_olustur(hedef_satirlari, hk, analiz_ayar)
    if not ok:
        return False, hd

    kayitlar = []
    dongu_zamanlari = []
    inis_satiri = None
    eslesmeyen = 0
    telemetri_yok = 0
    for satir in gorev_satirlari:
        olay = satir[gk["olay"]] if satir[gk["olay"]] is not None else ""
        if olay == analiz_ayar["inis_olay_adi"]:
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
    if analiz_ayar["inis_platform_yaw_kullan"]:
        dx = d_e * math.cos(durum["yaw"]) + d_n * math.sin(durum["yaw"])
        dy = -d_e * math.sin(durum["yaw"]) + d_n * math.cos(durum["yaw"])
    else:
        dx = d_e
        dy = d_n
    yarim = goruntu_ayar["hedef_kenar_m"] / analiz_ayar["yarim_bolen"]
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


def metrikleri_hesapla(es, analiz_ayar, goruntu_ayar, takip_ayar, ucus_ayar):
    gk = analiz_ayar["gorev_kolonlari"]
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
             and k["durum"] == analiz_ayar["takip_durum_adi"]]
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
    kam_farklar = [k["kam_fark"] for k in kayitlar if k["kam_fark"] is not None]
    ok_f, fark_ist = istatistik(kam_farklar)

    ok_i, inis = inis_dogrula(es, analiz_ayar, goruntu_ayar, gk)
    return True, {
        "toplam_sure_sn": toplam_sure, "adim_sayisi": len(zamanlar), "ortalama_hz": ortalama_hz,
        "min_hiz_komut_hz": ucus_ayar["min_hiz_komut_hz"],
        "hz_yeterli": ortalama_hz >= ucus_ayar["min_hiz_komut_hz"],
        "tespit_orani_yuzde": analiz_ayar["yuzde_carpani"] * tespit_adedi / len(zamanlar),
        "ucgen_ret_gozlemi": ucgen_toplam,
        "eslesmeyen_satir": es["eslesmeyen"], "telemetri_yok_satir": es["telemetri_yok"],
        "durum_gecisleri": gecisler, "durum_sureleri_sn": durum_sureleri,
        "alcak_takip": alcak_metrik,
        "kamera_vs_gercek_fark_m": fark_ist if ok_f else None,
        "inis": inis if ok_i else None, "inis_hata_mesaji": None if ok_i else str(inis),
    }


# --------------------------------------------------------------------------
# Grafikler
# --------------------------------------------------------------------------
def dizi(kayitlar, anahtar):
    return np.array([np.nan if k[anahtar] is None else k[anahtar] for k in kayitlar], dtype=float)


def grafik_kaydet(fig, yol, dpi):
    try:
        fig.tight_layout()
        fig.savefig(yol, dpi=dpi)
    except Exception as hata:
        plt.close(fig)
        return False, "GRAFIK_KAYDEDILEMEDI(" + yol + "): " + str(hata)
    plt.close(fig)
    if not os.path.isfile(yol) or os.path.getsize(yol) <= 0:
        return False, "GRAFIK_DOSYASI_YOK_VEYA_BOS: " + yol
    return True, yol


def grafik_yorunge(es, met, analiz_ayar, goruntu_ayar):
    a = analiz_ayar
    kayitlar = es["kayitlar"]
    hd = es["hd"]
    fig, ax = plt.subplots(figsize=tuple(a["yorunge_figsize"]))
    ax.plot(hd["e"], hd["n"], color=a["renk_platform"], linewidth=a["cizgi_kalinlik"], label="Gerçek platform yörüngesi")
    ax.plot(dizi(kayitlar, "drone_e"), dizi(kayitlar, "drone_n"), color=a["renk_drone"],
            linewidth=a["ince_cizgi_kalinlik"], label="Drone yörüngesi")
    ax.scatter([hd["e"][0]], [hd["n"][0]], s=a["nokta_boyutu"], color=a["renk_baslangic"],
               label="Platform başlangıcı")
    inis = met["inis"]
    if inis is not None:
        yarim = goruntu_ayar["hedef_kenar_m"] / a["yarim_bolen"]
        koseler = []
        for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
            px = sx * yarim
            py = sy * yarim
            koseler.append((inis["platform_e"] + px * math.cos(inis["platform_yaw_rad"]) - py * math.sin(inis["platform_yaw_rad"]),
                            inis["platform_n"] + px * math.sin(inis["platform_yaw_rad"]) + py * math.cos(inis["platform_yaw_rad"])))
        ax.add_patch(Polygon(koseler, closed=True, facecolor=a["renk_platform"], edgecolor=a["renk_platform"],
                             alpha=a["kare_alfa"], label="Son platform karesi"))
        ax.scatter([inis["drone_e"]], [inis["drone_n"]], s=a["nokta_boyutu"], color=a["renk_inis"], marker="x",
                   label="Gerçek disarm iniş noktası")
    ax.set_xlabel("Doğu (m)", fontsize=a["yazi_boyutu"])
    ax.set_ylabel("Kuzey (m)", fontsize=a["yazi_boyutu"])
    ax.set_title("2D yörünge: platform ve drone", fontsize=a["yazi_boyutu"])
    ax.set_aspect("equal", adjustable="datalim")
    ax.grid(True, alpha=a["grid_alfa"])
    ax.legend(fontsize=a["yazi_boyutu"])
    return grafik_kaydet(fig, a["grafik_yorunge_dosyasi"], a["grafik_dpi"])


def grafik_hata_irtifa(es, met, analiz_ayar, takip_ayar):
    a = analiz_ayar
    kayitlar = es["kayitlar"]
    x = dizi(kayitlar, "elapsed")
    fig, (ust, alt) = plt.subplots(2, 1, sharex=True, figsize=tuple(a["hata_figsize"]))
    ust.plot(x, dizi(kayitlar, "irtifa"), color=a["renk_drone"], linewidth=a["cizgi_kalinlik"], label="İrtifa h(t)")
    for gecis in met["durum_gecisleri"]:
        for eksen in (ust, alt):
            eksen.axvline(gecis["elapsed_sn"], color=a["renk_esik"], linestyle=a["dikey_cizgi_stili"],
                          alpha=a["dikey_cizgi_alfa"])
        ust.text(gecis["elapsed_sn"], ust.get_ylim()[1], gecis["kimden"] + "→" + gecis["kime"], rotation="vertical",
                 va="top", ha="right", fontsize=a["yazi_boyutu"])
    ust.set_ylabel("İrtifa (m)", fontsize=a["yazi_boyutu"])
    ust.set_title("İrtifa ve durum geçişleri", fontsize=a["yazi_boyutu"])
    ust.grid(True, alpha=a["grid_alfa"])
    ust.legend(fontsize=a["yazi_boyutu"])
    alt.plot(x, dizi(kayitlar, "gercek_yatay"), color=a["renk_platform"], linewidth=a["cizgi_kalinlik"],
             label="Yer-gerçeği yatay hata")
    alt.plot(x, dizi(kayitlar, "kam_yatay"), color=a["renk_kamera"], linewidth=a["ince_cizgi_kalinlik"],
             label="Kamera yatay hata")
    alt.axhline(takip_ayar["takip_yatay_tolerans_m"], color=a["renk_kestirim"], linestyle=a["esik_cizgi_stili"],
                label="Takip toleransı")
    alt.axhline(a["maks_inis_hatasi_m"], color=a["renk_inis"], linestyle=a["esik_cizgi_stili"],
                label="Maks. iniş hatası")
    alt.set_xlabel("Görev süresi (sn)", fontsize=a["yazi_boyutu"])
    alt.set_ylabel("Yatay hata (m)", fontsize=a["yazi_boyutu"])
    alt.grid(True, alpha=a["grid_alfa"])
    alt.legend(fontsize=a["yazi_boyutu"])
    return grafik_kaydet(fig, a["grafik_hata_dosyasi"], a["grafik_dpi"])


def grafik_hiz_kestirim(es, analiz_ayar):
    a = analiz_ayar
    kayitlar = es["kayitlar"]
    x = dizi(kayitlar, "elapsed")
    fig, (ust, alt) = plt.subplots(2, 1, sharex=True, figsize=tuple(a["hiz_figsize"]))
    ust.plot(x, dizi(kayitlar, "hedef_hiz"), color=a["renk_platform"], linewidth=a["cizgi_kalinlik"],
             label="Gerçek platform hızı")
    ust.plot(x, dizi(kayitlar, "kest_hiz"), color=a["renk_kestirim"], linewidth=a["ince_cizgi_kalinlik"],
             label="Alpha-Beta kestirilen hız")
    ust.set_ylabel("Hız (m/s)", fontsize=a["yazi_boyutu"])
    ust.set_title("Platform hızı ve kestirim", fontsize=a["yazi_boyutu"])
    ust.grid(True, alpha=a["grid_alfa"])
    ust.legend(fontsize=a["yazi_boyutu"])
    alt.plot(x, dizi(kayitlar, "drone_vn"), color=a["renk_vn"], linewidth=a["cizgi_kalinlik"], label="Drone vn")
    alt.plot(x, dizi(kayitlar, "drone_ve"), color=a["renk_ve"], linewidth=a["cizgi_kalinlik"], label="Drone ve")
    alt.plot(x, dizi(kayitlar, "komut_vn"), color=a["renk_vn"], linewidth=a["ince_cizgi_kalinlik"],
             linestyle=a["komut_cizgi_stili"], label="Komut vn")
    alt.plot(x, dizi(kayitlar, "komut_ve"), color=a["renk_ve"], linewidth=a["ince_cizgi_kalinlik"],
             linestyle=a["komut_cizgi_stili"], label="Komut ve")
    alt.set_xlabel("Görev süresi (sn)", fontsize=a["yazi_boyutu"])
    alt.set_ylabel("Hız (m/s)", fontsize=a["yazi_boyutu"])
    alt.grid(True, alpha=a["grid_alfa"])
    alt.legend(fontsize=a["yazi_boyutu"])
    return grafik_kaydet(fig, a["grafik_hiz_dosyasi"], a["grafik_dpi"])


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
    n = analiz_ayar["ondalik_hane"]

    def y(deger):
        return "-" if deger is None else str(round(deger, n))

    print("=" * len("AŞAMA 5 - GÖREV ANALİZ RAPORU"))
    print("AŞAMA 5 - GÖREV ANALİZ RAPORU")
    print("=" * len("AŞAMA 5 - GÖREV ANALİZ RAPORU"))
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
def analiz_calistir(veri, hedef_yolu, gorev_yolu):
    analiz_ayar, goruntu_ayar, takip_ayar, ucus_ayar = (veri["analiz"], veri["goruntu"], veri["takip"], veri["ucus"])
    ok, mesaj = analiz_ayar_dogrula(analiz_ayar, goruntu_ayar, takip_ayar, ucus_ayar)
    if not ok:
        print("[HATA] " + mesaj)
        return False
    ok, anahtarlar = anahtar_listeleri()
    if not ok:
        print("[HATA] " + str(anahtarlar))
        return False
    hk = analiz_ayar["hedef_kolonlari"]
    gk = analiz_ayar["gorev_kolonlari"]

    hedef_zorunlu = [hk[a] for a in anahtarlar["hedef"]]
    hedef_sayisal = [hk[a] for a in anahtarlar["hedef"] if a != "faz"]
    ok, hedef_satirlari = csv_oku(hedef_yolu, hedef_zorunlu, hedef_sayisal, [], hk["zaman"])
    if not ok:
        print("[HATA] " + str(hedef_satirlari))
        return False
    gorev_zorunlu = [gk[a] for a in anahtarlar["gorev"]]
    gorev_sayisal = [gk[a] for a in anahtarlar["gorev"] if a not in ("durum", "olay")]
    gorev_bos_izinli = [gk[a] for a in anahtarlar["gorev"] if a not in ("durum", "olay", "zaman", "elapsed", "adim")]
    ok, gorev_satirlari = csv_oku(gorev_yolu, gorev_zorunlu, gorev_sayisal, gorev_bos_izinli, gk["zaman"])
    if not ok:
        print("[HATA] " + str(gorev_satirlari))
        return False

    ok, es = zaman_esle_ve_hesapla(hedef_satirlari, gorev_satirlari, analiz_ayar)
    if not ok:
        print("[HATA] " + str(es))
        return False
    ok, met = metrikleri_hesapla(es, analiz_ayar, goruntu_ayar, takip_ayar, ucus_ayar)
    if not ok:
        print("[HATA] " + str(met))
        return False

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
    ayristirici = argparse.ArgumentParser(description="Aşama 5: yer-gerçeği görev analizi")
    ayristirici.add_argument("--ayar", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "ayarlar.json"))
    ayristirici.add_argument("--hedef", default=None)
    ayristirici.add_argument("--gorev", default=None)
    argumanlar = ayristirici.parse_args()

    if not os.path.isfile(argumanlar.ayar):
        print("[HATA] Ayar dosyası bulunamadı: " + argumanlar.ayar)
        return False
    try:
        with open(argumanlar.ayar, "r", encoding="utf-8") as dosya:
            veri = json.load(dosya)
    except (OSError, ValueError) as hata:
        print("[HATA] Ayar dosyası okunamadı/bozuk: " + str(hata))
        return False
    for bolum in ("analiz", "goruntu", "takip", "ucus", "kayit", "gorev_kaydi"):
        if not isinstance(veri.get(bolum), dict):
            print("[HATA] ayarlar.json'da eksik bölüm: " + bolum)
            return False
    hedef_yolu = argumanlar.hedef if argumanlar.hedef is not None else veri["kayit"].get("csv_dosyasi")
    gorev_yolu = argumanlar.gorev if argumanlar.gorev is not None else veri["gorev_kaydi"].get("csv_dosyasi")
    if not (isinstance(hedef_yolu, str) and len(hedef_yolu) > 0 and isinstance(gorev_yolu, str) and len(gorev_yolu) > 0):
        print("[HATA] Hedef/görev CSV yolu belirlenemedi")
        return False
    return analiz_calistir(veri, hedef_yolu, gorev_yolu)


if __name__ == "__main__":
    sys.exit(int(not main()))

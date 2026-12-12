# -*- coding: utf-8 -*-
"""
goruntu.py - Gazebo kamera akışı, irtifa-uyarlamalı kırmızı kare tespiti (üçgen reddi),
piksel->NED hata, debug kaydı ve canlı OpenCV izleme penceresi.
Ayarlar main.py sabitlerinden sözlük olarak gelir. Tüm fonksiyonlar bool veya (bool, veri) döner.
"""

import importlib
import math
import threading
import time

import cv2
import numpy as np

from baglanti import sayi_mi, tam_sayi_mi


# Protokol, geometri ve çizim sabitleri (ayar değil)
_TRANSPORT_MODUL_ADAYLARI = ["gz.transport13", "gz.transport14", "gz.transport12"]
_MSGS_MODUL_ADAYLARI = ["gz.msgs10", "gz.msgs11", "gz.msgs9"]
_KARE_FORMATLARI = {
    "RGB_INT8": {"kanal": 3, "donusum": "COLOR_RGB2BGR"},
    "RGBA_INT8": {"kanal": 4, "donusum": "COLOR_RGBA2BGR"},
    "BGR_INT8": {"kanal": 3, "donusum": "KOPYA"},
}
_KARE_KOSE_SAYISI = 4
_UCGEN_KOSE_SAYISI = 3

_DEBUG_RENK_KABUL_BGR = (0, 255, 0)
_DEBUG_RENK_UCGEN_BGR = (0, 255, 255)
_DEBUG_RENK_DIGER_BGR = (255, 0, 0)
_DEBUG_CIZGI_KALINLIK_PX = 2
_DEBUG_CAPRAZ_BOYUT_PX = 12
_DEBUG_YAZI_OLCEGI = 0.4
_DEBUG_YAZI_KALINLIK_PX = 1
_DEBUG_YAZI_OFSET_PX = 6

_CANLI_PENCERE_ADI = "Kuasar Gorev 6 - Canli Kamera"
_CANLI_PENCERE_BEKLEME_MS = 1
_CANLI_PENCERE_MERKEZ_RENK_BGR = (255, 255, 255)
_CANLI_PENCERE_HUD_RENK_BGR = (255, 255, 255)
_CANLI_PENCERE_UYARI_RENK_BGR = (0, 0, 255)
_CANLI_PENCERE_HUD_OLCEK = 0.5
_CANLI_PENCERE_HUD_KALINLIK_PX = 1
_CANLI_PENCERE_HUD_X_PX = 10
_CANLI_PENCERE_HUD_Y_PX = 22
_CANLI_PENCERE_HUD_SATIR_ARALIK_PX = 20


# --------------------------------------------------------------------------
# Kamera iç parametreleri ve ayar doğrulama
# --------------------------------------------------------------------------
def kamera_parametreleri(kamera_ayar):
    """Yatay FOV ve çözünürlükten odak uzaklıklarını (fx, fy) ve optik merkezi (cx, cy) türetir."""
    genislik = kamera_ayar["genislik_px"]
    yukseklik = kamera_ayar["yukseklik_px"]
    tan_yari_yatay = math.tan(math.radians(kamera_ayar["fov_yatay_deg"]) / 2.0)
    fx = genislik / (2.0 * tan_yari_yatay)
    tan_yari_dikey = tan_yari_yatay * (yukseklik / genislik)
    fy = yukseklik / (2.0 * tan_yari_dikey)
    return {
        "fx": fx,
        "fy": fy,
        "cx": genislik / 2.0,
        "cy": yukseklik / 2.0,
    }


def goruntu_ayar_dogrula(kamera_ayar, goruntu_ayar):
    if not (tam_sayi_mi(kamera_ayar.get("genislik_px")) and kamera_ayar["genislik_px"] > 0
            and tam_sayi_mi(kamera_ayar.get("yukseklik_px")) and kamera_ayar["yukseklik_px"] > 0):
        return False, "kamera çözünürlüğü pozitif tam sayı olmalı"
    if not (sayi_mi(kamera_ayar.get("fov_yatay_deg")) and 0.0 < kamera_ayar["fov_yatay_deg"] < 180.0):
        return False, "kamera.fov_yatay_deg (0, 180) aralığında olmalı"
    if kamera_ayar["platform_yuksekligi_m"] < 0 or kamera_ayar["min_etkili_irtifa_m"] <= 0:
        return False, "kamera irtifa parametreleri geçersiz"
    if goruntu_ayar["maks_alan_px"] <= goruntu_ayar["min_alan_px"]:
        return False, "goruntu.maks_alan_px, min_alan_px değerinden büyük olmalı"
    if goruntu_ayar["dinamik_alan_alt_carpan"] >= goruntu_ayar["dinamik_alan_ust_carpan"]:
        return False, "goruntu.dinamik_alan_alt_carpan < dinamik_alan_ust_carpan olmalı"
    if goruntu_ayar["maks_en_boy_orani"] < goruntu_ayar["min_en_boy_orani"]:
        return False, "goruntu.maks_en_boy_orani >= min_en_boy_orani olmalı"
    if not (0.0 < goruntu_ayar["min_solidity"] <= 1.0 and 0.0 < goruntu_ayar["min_extent"] <= 1.0):
        return False, "goruntu.min_solidity ve min_extent (0, 1] aralığında olmalı"
    return True, "GORUNTU_AYARLARI_GECERLI"


# --------------------------------------------------------------------------
# Kamera akışı (yalnızca en son kare saklanır)
# --------------------------------------------------------------------------
def gz_baglama_hazirla(transport_adaylari, msgs_adaylari):
    hatalar = []
    for transport_adi in transport_adaylari:
        try:
            transport_modulu = importlib.import_module(transport_adi)
        except ImportError as hata:
            hatalar.append(transport_adi + ": " + str(hata))
            continue
        for msgs_adi in msgs_adaylari:
            try:
                image_modulu = importlib.import_module(msgs_adi + ".image_pb2")
            except ImportError as hata:
                hatalar.append(msgs_adi + ": " + str(hata))
                continue
            try:
                dugum = transport_modulu.Node()
            except Exception as hata:
                hatalar.append(transport_adi + " Node(): " + str(hata))
                continue
            return True, {"node": dugum, "Image": image_modulu.Image,
                          "ayrinti": transport_adi + " + " + msgs_adi}
    return False, "gz.transport/gz.msgs Python bağlaması bulunamadı: " + " | ".join(hatalar)


def kare_coz(msg, formatlar, genislik, yukseklik):
    """gz.msgs Image -> BGR uint8. Bilinmeyen/bozuk formatı reddeder (kırmızı asla maviye dönmez)."""
    try:
        enum_tipi = msg.DESCRIPTOR.fields_by_name["pixel_format_type"].enum_type
        format_adi = enum_tipi.values_by_number[msg.pixel_format_type].name
    except Exception as hata:
        return False, "PIKSEL_FORMATI_OKUNAMADI: " + str(hata)
    if format_adi not in formatlar:
        return False, "BILINMEYEN_PIKSEL_FORMATI(" + format_adi + ")"
    bilgi = formatlar[format_adi]
    kanal = bilgi["kanal"]
    if msg.width != genislik or msg.height != yukseklik:
        return False, ("COZUNURLUK_UYUSMUYOR(gelen=" + str(msg.width) + "x" + str(msg.height)
                       + ", beklenen=" + str(genislik) + "x" + str(yukseklik) + ")")
    if msg.step != genislik * kanal or len(msg.data) != genislik * yukseklik * kanal:
        return False, "VERI_BOYUTU_BOZUK(step=" + str(msg.step) + ", bayt=" + str(len(msg.data)) + ")"
    try:
        dizi = np.frombuffer(msg.data, dtype=np.uint8).reshape((yukseklik, genislik, kanal))
        if bilgi["donusum"] == "KOPYA":
            bgr = dizi.copy()
        else:
            bgr = cv2.cvtColor(dizi, getattr(cv2, bilgi["donusum"]))
    except Exception as hata:
        return False, "KARE_DONUSTURME_HATASI: " + str(hata)
    return True, bgr


def kare_callback(durum, msg):
    with durum["kilit"]:
        if durum["kapali"]:
            return False
    ok, sonuc = kare_coz(msg, durum["formatlar"], durum["genislik"], durum["yukseklik"])
    with durum["kilit"]:
        if not ok:
            durum["hata_sayisi"] += 1
            durum["son_hata"] = sonuc
            return False
        durum["kare"] = sonuc
        durum["zaman"] = time.monotonic()
        durum["sayac"] += 1
    return True


def kamera_kapat(durum):
    with durum["kilit"]:
        if durum["kapali"]:
            return True, "KAMERA_ZATEN_KAPALI"
        durum["kapali"] = True
    try:
        ok = durum["node"].unsubscribe(durum["topic"])
    except Exception as hata:
        return False, "ABONELIK_IPTAL_ISTISNASI: " + str(hata)
    if not ok:
        return False, "ABONELIK_IPTAL_EDILEMEDI"
    return True, "KAMERA_KAPATILDI"


def kamera_baslat(kamera_ayar):
    ok, baglama = gz_baglama_hazirla(_TRANSPORT_MODUL_ADAYLARI, _MSGS_MODUL_ADAYLARI)
    if not ok:
        return False, baglama
    durum = {
        "kilit": threading.Lock(), "node": baglama["node"], "topic": kamera_ayar["topic"],
        "formatlar": _KARE_FORMATLARI,
        "genislik": kamera_ayar["genislik_px"], "yukseklik": kamera_ayar["yukseklik_px"],
        "kare": None, "zaman": None, "sayac": 0, "hata_sayisi": 0, "son_hata": None, "kapali": False,
        "ayrinti": baglama["ayrinti"],
    }

    def geri_cagri(msg):
        return kare_callback(durum, msg)

    try:
        abone_ok = durum["node"].subscribe(baglama["Image"], durum["topic"], geri_cagri)
    except Exception as hata:
        return False, "ABONELIK_ISTISNASI: " + str(hata)
    if not abone_ok:
        return False, "ABONELIK_BASARISIZ(topic=" + durum["topic"] + ")"

    bitis = time.monotonic() + kamera_ayar["ilk_kare_timeout_sn"]
    while time.monotonic() < bitis:
        with durum["kilit"]:
            sayac = durum["sayac"]
        if sayac > 0:
            return True, durum
        time.sleep(kamera_ayar["bekleme_poll_sn"])

    with durum["kilit"]:
        son_hata = durum["son_hata"]
        hata_sayisi = durum["hata_sayisi"]
    kapat_ok, kapat_mesaj = kamera_kapat(durum)
    mesaj = ("ILK_KARE_GELMEDI_TIMEOUT(hatali_kare=" + str(hata_sayisi) + ", son_hata=" + str(son_hata) + ")")
    if not kapat_ok:
        mesaj = mesaj + " | " + kapat_mesaj
    return False, mesaj


def en_guncel_kare_al(kamera_durumu, kamera_ayar):
    with kamera_durumu["kilit"]:
        kare = kamera_durumu["kare"]
        zaman = kamera_durumu["zaman"]
        sayac = kamera_durumu["sayac"]
        kare_kopya = None if kare is None else kare.copy()
    if kare_kopya is None or zaman is None:
        return False, "KARE_YOK"
    yas = time.monotonic() - zaman
    if yas > kamera_ayar["maks_kare_yasi_sn"]:
        return False, "KARE_ESKI(yas=" + str(yas) + " sn > " + str(kamera_ayar["maks_kare_yasi_sn"]) + ")"
    return True, {"kare": kare_kopya, "zaman": zaman, "yas_sn": yas, "kare_no": sayac}


# --------------------------------------------------------------------------
# Tespit
# --------------------------------------------------------------------------
def aday_degerlendir(kontur, alan, goruntu_ayar, min_alan_px, maks_alan_px, hedef_kose_sayisi=_KARE_KOSE_SAYISI):
    """Tek konturu geometrik kriterlerle (dinamik alan sınırlarıyla) değerlendirir."""
    bilgi = {"gecerli": False, "neden": "", "kose_sayisi": 0, "kutu": None}
    try:
        cevre = cv2.arcLength(kontur, True)
        yaklasik = cv2.approxPolyDP(kontur, goruntu_ayar["approx_epsilon_orani"] * cevre, True)
        kose = len(yaklasik)
        bilgi["kose_sayisi"] = kose

        if kose != hedef_kose_sayisi:
            if kose == _UCGEN_KOSE_SAYISI:
                bilgi["neden"] = "UCGEN(kose=" + str(kose) + ")"
            else:
                bilgi["neden"] = "KOSE_SAYISI(" + str(kose) + ")"
            return True, bilgi
        if alan < min_alan_px:
            bilgi["neden"] = "ALAN_KUCUK(" + str(alan) + ")"
            return True, bilgi
        if alan > maks_alan_px:
            bilgi["neden"] = "ALAN_BUYUK(" + str(alan) + ")"
            return True, bilgi
        if not cv2.isContourConvex(yaklasik):
            bilgi["neden"] = "KONVEKS_DEGIL"
            return True, bilgi

        hull_alani = cv2.contourArea(cv2.convexHull(kontur))
        if hull_alani <= 0:
            bilgi["neden"] = "HULL_ALANI_SIFIR"
            return True, bilgi
        solidity = alan / hull_alani
        if solidity < goruntu_ayar["min_solidity"]:
            bilgi["neden"] = "SOLIDITY(" + str(solidity) + ")"
            return True, bilgi

        dikdortgen = cv2.minAreaRect(kontur)
        genislik, yukseklik = dikdortgen[1]
        if min(genislik, yukseklik) <= 0:
            bilgi["neden"] = "DEGENERE_DIKDORTGEN"
            return True, bilgi
        oran = genislik / yukseklik
        if not (goruntu_ayar["min_en_boy_orani"] <= oran <= goruntu_ayar["maks_en_boy_orani"]):
            bilgi["neden"] = "EN_BOY_ORANI(" + str(oran) + ")"
            return True, bilgi
        extent = alan / (genislik * yukseklik)
        if extent < goruntu_ayar["min_extent"]:
            bilgi["neden"] = "EXTENT(" + str(extent) + ")"
            return True, bilgi

        bilgi["gecerli"] = True
        bilgi["neden"] = "KARE_KABUL"
        bilgi["kutu"] = np.round(cv2.boxPoints(dikdortgen)).astype(np.int32)
        bilgi["skor"] = alan * solidity * extent
        return True, bilgi
    except Exception as hata:
        return False, "ADAY_DEGERLENDIRME_HATASI: " + str(hata)


def _maske_temizle(maske, goruntu_ayar):
    k = goruntu_ayar["morfoloji_cekirdek_px"]
    cekirdek = np.ones((k, k), dtype=np.uint8)
    if goruntu_ayar["morfoloji_acma_iterasyon"] > 0:
        maske = cv2.morphologyEx(maske, cv2.MORPH_OPEN, cekirdek,
                                 iterations=goruntu_ayar["morfoloji_acma_iterasyon"])
    if goruntu_ayar["morfoloji_kapama_iterasyon"] > 0:
        maske = cv2.morphologyEx(maske, cv2.MORPH_CLOSE, cekirdek,
                                 iterations=goruntu_ayar["morfoloji_kapama_iterasyon"])
    return maske


def _maskeden_kare_bul(maske, goruntu_ayar, dinamik_min_alan, dinamik_maks_alan, hedef_kose_sayisi=_KARE_KOSE_SAYISI):
    try:
        *_onceki, konturlar, _hiyerarsi = cv2.findContours(maske, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    except Exception as hata:
        return False, "TESPIT_ISLEME_HATASI: " + str(hata)

    gecerliler = []
    reddedilenler = []
    for kontur in konturlar:
        alan = cv2.contourArea(kontur)
        if alan < goruntu_ayar["ret_rapor_min_alan_px"]:
            continue
        momentler = cv2.moments(kontur)
        if momentler["m00"] <= 0:
            continue
        merkez = (momentler["m10"] / momentler["m00"], momentler["m01"] / momentler["m00"])
        ok, bilgi = aday_degerlendir(kontur, alan, goruntu_ayar, dinamik_min_alan, dinamik_maks_alan,
                                     hedef_kose_sayisi=hedef_kose_sayisi)
        if not ok:
            return False, bilgi
        if bilgi["gecerli"]:
            gecerliler.append({"u": merkez[0], "v": merkez[1], "alan_px": alan,
                               "kose_sayisi": bilgi["kose_sayisi"], "kutu": bilgi["kutu"],
                               "skor": bilgi["skor"]})
        else:
            reddedilenler.append({"neden": bilgi["neden"], "merkez": merkez, "alan_px": alan,
                                  "kose_sayisi": bilgi["kose_sayisi"], "kontur": kontur})
    reddedilenler = reddedilenler[:goruntu_ayar["maks_reddedilen_sayisi"]]
    if len(gecerliler) == 0:
        return True, {"bulundu": False, "reddedilenler": reddedilenler}
    en_iyi = max(gecerliler, key=lambda aday: aday["skor"])
    return True, {
        "bulundu": True, "u": en_iyi["u"], "v": en_iyi["v"], "alan_px": en_iyi["alan_px"],
        "kose_sayisi": en_iyi["kose_sayisi"], "kutu": en_iyi["kutu"],
        "reddedilenler": reddedilenler,
    }


def _alan_sinirlari_ve_hsv(kare_bgr, goruntu_ayar, irtifa_m, kamera_ayar):
    if kare_bgr is None or not hasattr(kare_bgr, "shape") or kare_bgr.size == 0:
        return False, "KARE_BOS_VEYA_GECERSIZ"
    if not sayi_mi(irtifa_m):
        return False, "GECERSIZ_GIRDI: irtifa_m"
    etkili = irtifa_m - kamera_ayar["platform_yuksekligi_m"]
    if etkili <= kamera_ayar["min_etkili_irtifa_m"]:
        return False, "ETKILI_IRTIFA_YETERSIZ(h=" + str(etkili) + " m)"

    ic = kamera_parametreleri(kamera_ayar)
    beklenen_alan = ((ic["fx"] * goruntu_ayar["hedef_kenar_m"] / etkili)
                     * (ic["fy"] * goruntu_ayar["hedef_kenar_m"] / etkili))
    dinamik_min_alan = max(goruntu_ayar["min_alan_px"], beklenen_alan * goruntu_ayar["dinamik_alan_alt_carpan"])
    dinamik_maks_alan = min(goruntu_ayar["maks_alan_px"], beklenen_alan * goruntu_ayar["dinamik_alan_ust_carpan"])
    if dinamik_min_alan > dinamik_maks_alan:
        return False, ("DINAMIK_ALAN_ARALIGI_GECERSIZ(min=" + str(dinamik_min_alan)
                       + ", maks=" + str(dinamik_maks_alan) + ")")
    try:
        hsv = cv2.cvtColor(kare_bgr, cv2.COLOR_BGR2HSV)
    except Exception as hata:
        return False, "TESPIT_ISLEME_HATASI: " + str(hata)
    return True, {
        "hsv": hsv, "beklenen_alan": beklenen_alan,
        "dinamik_min_alan": dinamik_min_alan, "dinamik_maks_alan": dinamik_maks_alan,
    }


def hedef_tespit_et(kare_bgr, goruntu_ayar, irtifa_m, kamera_ayar):
    ok, veri = _alan_sinirlari_ve_hsv(kare_bgr, goruntu_ayar, irtifa_m, kamera_ayar)
    if not ok:
        return False, veri
    try:
        hsv = veri["hsv"]
        maske_1 = cv2.inRange(hsv, np.array(goruntu_ayar["hsv_alt_1"], dtype=np.uint8),
                              np.array(goruntu_ayar["hsv_ust_1"], dtype=np.uint8))
        maske_2 = cv2.inRange(hsv, np.array(goruntu_ayar["hsv_alt_2"], dtype=np.uint8),
                              np.array(goruntu_ayar["hsv_ust_2"], dtype=np.uint8))
        maske = _maske_temizle(cv2.bitwise_or(maske_1, maske_2), goruntu_ayar)
    except Exception as hata:
        return False, "TESPIT_ISLEME_HATASI: " + str(hata)

    ok, sonuc = _maskeden_kare_bul(maske, goruntu_ayar, veri["dinamik_min_alan"], veri["dinamik_maks_alan"])
    if not ok:
        return False, sonuc
    sonuc["beklenen_alan_px"] = veri["beklenen_alan"]
    sonuc["dinamik_min_alan_px"] = veri["dinamik_min_alan"]
    sonuc["dinamik_maks_alan_px"] = veri["dinamik_maks_alan"]
    return True, sonuc


def _varsayilan_hedefler(goruntu_ayar):
    return [
        {
            "ad": "kirmizi_kare", "etiket": "KIRMIZI KARE", "kose_sayisi": _KARE_KOSE_SAYISI,
            "hsv_araliklari": [
                (goruntu_ayar["hsv_alt_1"], goruntu_ayar["hsv_ust_1"]),
                (goruntu_ayar["hsv_alt_2"], goruntu_ayar["hsv_ust_2"]),
            ],
            "cizim_renk_bgr": _DEBUG_RENK_KABUL_BGR,
        },
        {
            "ad": "mavi_kare", "etiket": "MAVI KARE", "kose_sayisi": _KARE_KOSE_SAYISI,
            "hsv_araliklari": [
                (goruntu_ayar.get("mavi_hsv_alt", [100, 120, 70]), goruntu_ayar.get("mavi_hsv_ust", [135, 255, 255])),
            ],
            "cizim_renk_bgr": (255, 255, 0),
        },
    ]


def coklu_hedef_tespit_et(kare_bgr, goruntu_ayar, irtifa_m, kamera_ayar, hedefler=None):
    """HEDEFLER listesindeki her hedefi aynı karede tespit eder; yanlış köşe sayısını (örn. üçgenleri) reddeder."""
    ok, veri = _alan_sinirlari_ve_hsv(kare_bgr, goruntu_ayar, irtifa_m, kamera_ayar)
    if not ok:
        return False, veri
    hedef_listesi = _varsayilan_hedefler(goruntu_ayar) if hedefler is None else hedefler
    hsv = veri["hsv"]
    hedef_sonuclari = {}
    tum_reddedilenler = []

    for h in hedef_listesi:
        ad = h["ad"]
        kose_sayisi = h.get("kose_sayisi", _KARE_KOSE_SAYISI)
        araliklar = h.get("hsv_araliklari", [])
        if not araliklar:
            return False, "HEDEF_HSV_BOS(" + str(ad) + ")"
        try:
            maske = None
            for alt, ust in araliklar:
                parca = cv2.inRange(hsv, np.array(alt, dtype=np.uint8), np.array(ust, dtype=np.uint8))
                maske = parca if maske is None else cv2.bitwise_or(maske, parca)
            maske = _maske_temizle(maske, goruntu_ayar)
        except Exception as hata:
            return False, "TESPIT_ISLEME_HATASI(" + str(ad) + "): " + str(hata)

        ok, bulunan = _maskeden_kare_bul(
            maske, goruntu_ayar, veri["dinamik_min_alan"], veri["dinamik_maks_alan"],
            hedef_kose_sayisi=kose_sayisi,
        )
        if not ok:
            return False, bulunan
        bulunan["etiket"] = h.get("etiket", ad.upper())
        bulunan["cizim_renk_bgr"] = tuple(h.get("cizim_renk_bgr", _DEBUG_RENK_KABUL_BGR))
        hedef_sonuclari[ad] = bulunan
        tum_reddedilenler.extend(bulunan["reddedilenler"])

    reddedilenler = tum_reddedilenler[:goruntu_ayar["maks_reddedilen_sayisi"]]
    return True, {
        "hedefler": hedef_sonuclari,
        "kirmizi": hedef_sonuclari.get("kirmizi_kare", {"bulundu": False, "reddedilenler": []}),
        "mavi": hedef_sonuclari.get("mavi_kare", {"bulundu": False, "reddedilenler": []}),
        "reddedilenler": reddedilenler,
        "beklenen_alan_px": veri["beklenen_alan"],
        "dinamik_min_alan_px": veri["dinamik_min_alan"],
        "dinamik_maks_alan_px": veri["dinamik_maks_alan"],
    }


# --------------------------------------------------------------------------
# Piksel -> NED metrik hata
# --------------------------------------------------------------------------
def pikselden_ned_hataya(u, v, irtifa_m, attitude, kamera_ayar):
    for ad, deger in (("u", u), ("v", v), ("irtifa_m", irtifa_m)):
        if not sayi_mi(deger):
            return False, "GECERSIZ_GIRDI: " + ad
    if not isinstance(attitude, dict):
        return False, "GECERSIZ_GIRDI: attitude"
    for ad in ("roll", "pitch", "yaw"):
        if not (ad in attitude and sayi_mi(attitude[ad])):
            return False, "GECERSIZ_GIRDI: attitude." + ad

    etkili = irtifa_m - kamera_ayar["platform_yuksekligi_m"]
    if etkili <= kamera_ayar["min_etkili_irtifa_m"]:
        return False, "ETKILI_IRTIFA_YETERSIZ(h=" + str(etkili) + " m)"

    ic = kamera_parametreleri(kamera_ayar)
    x_n = (u - ic["cx"]) / ic["fx"]
    y_n = (v - ic["cy"]) / ic["fy"]

    if kamera_ayar["roll_pitch_telafi_aktif"]:
        roll = attitude["roll"]
        pitch = attitude["pitch"]
    else:
        roll = 0.0
        pitch = 0.0
    yaw = attitude["yaw"] + math.radians(kamera_ayar["kamera_yaw_ofset_deg"])

    ileri = kamera_ayar["ileri_eksen_isareti"] * y_n
    sag = kamera_ayar["sag_eksen_isareti"] * x_n
    asagi = 1.0

    sag_1 = sag * math.cos(roll) - asagi * math.sin(roll)
    asagi_1 = sag * math.sin(roll) + asagi * math.cos(roll)
    ileri_2 = ileri * math.cos(pitch) + asagi_1 * math.sin(pitch)
    asagi_2 = -ileri * math.sin(pitch) + asagi_1 * math.cos(pitch)
    d_n = ileri_2 * math.cos(yaw) - sag_1 * math.sin(yaw)
    d_e = ileri_2 * math.sin(yaw) + sag_1 * math.cos(yaw)
    d_d = asagi_2
    if d_d <= 0:
        return False, "ISIN_YERE_ISABET_ETMIYOR(d_d=" + str(d_d) + ")"

    olcek = etkili / d_d
    e_n = d_n * olcek
    e_e = d_e * olcek
    return True, {"hata_n_m": e_n, "hata_e_m": e_e, "yatay_mesafe_m": math.hypot(e_n, e_e),
                  "etkili_irtifa_m": etkili}


# --------------------------------------------------------------------------
# Görselleştirme (debug PNG + canlı OpenCV penceresi)
# --------------------------------------------------------------------------
def tespit_ciz(kare_bgr, tespit, goruntu_ayar):
    if kare_bgr is None or not hasattr(kare_bgr, "copy"):
        return False, "CIZIM_KARE_GECERSIZ"
    try:
        cizim = kare_bgr.copy()
        for ret in tespit.get("reddedilenler", []):
            renk = _DEBUG_RENK_UCGEN_BGR if ret["neden"].startswith("UCGEN") else _DEBUG_RENK_DIGER_BGR
            cv2.polylines(cizim, [ret["kontur"]], True, renk, _DEBUG_CIZGI_KALINLIK_PX)
            org = (int(ret["merkez"][0]) + _DEBUG_YAZI_OFSET_PX, int(ret["merkez"][1]) - _DEBUG_YAZI_OFSET_PX)
            cv2.putText(cizim, "RED:" + ret["neden"], org, cv2.FONT_HERSHEY_SIMPLEX,
                        _DEBUG_YAZI_OLCEGI, renk, _DEBUG_YAZI_KALINLIK_PX)
        if "hedefler" in tespit and isinstance(tespit["hedefler"], dict):
            for ad, hedef in tespit["hedefler"].items():
                if isinstance(hedef, dict) and hedef.get("bulundu"):
                    renk = tuple(hedef.get("cizim_renk_bgr", _DEBUG_RENK_KABUL_BGR))
                    etiket = hedef.get("etiket", ad.upper())
                    cv2.polylines(cizim, [hedef["kutu"]], True, renk, _DEBUG_CIZGI_KALINLIK_PX)
                    cv2.drawMarker(cizim, (int(hedef["u"]), int(hedef["v"])), renk,
                                   cv2.MARKER_TILTED_CROSS, _DEBUG_CAPRAZ_BOYUT_PX, _DEBUG_CIZGI_KALINLIK_PX)
                    org = (int(hedef["u"]) + _DEBUG_YAZI_OFSET_PX, int(hedef["v"]) - _DEBUG_YAZI_OFSET_PX)
                    cv2.putText(cizim, etiket, org, cv2.FONT_HERSHEY_SIMPLEX,
                                _DEBUG_YAZI_OLCEGI, renk, _DEBUG_YAZI_KALINLIK_PX)
        elif "kirmizi" in tespit or "mavi" in tespit:
            for anahtar, etiket, renk in (
                ("kirmizi", "KIRMIZI KARE", _DEBUG_RENK_KABUL_BGR),
                ("mavi", "MAVI KARE", (255, 255, 0)),
            ):
                hedef = tespit.get(anahtar)
                if isinstance(hedef, dict) and hedef.get("bulundu"):
                    cv2.polylines(cizim, [hedef["kutu"]], True, renk, _DEBUG_CIZGI_KALINLIK_PX)
                    cv2.drawMarker(cizim, (int(hedef["u"]), int(hedef["v"])), renk,
                                   cv2.MARKER_TILTED_CROSS, _DEBUG_CAPRAZ_BOYUT_PX, _DEBUG_CIZGI_KALINLIK_PX)
                    org = (int(hedef["u"]) + _DEBUG_YAZI_OFSET_PX, int(hedef["v"]) - _DEBUG_YAZI_OFSET_PX)
                    cv2.putText(cizim, etiket, org, cv2.FONT_HERSHEY_SIMPLEX,
                                _DEBUG_YAZI_OLCEGI, renk, _DEBUG_YAZI_KALINLIK_PX)
        elif tespit.get("bulundu"):
            cv2.polylines(cizim, [tespit["kutu"]], True, _DEBUG_RENK_KABUL_BGR, _DEBUG_CIZGI_KALINLIK_PX)
            cv2.drawMarker(cizim, (int(tespit["u"]), int(tespit["v"])), _DEBUG_RENK_KABUL_BGR,
                           cv2.MARKER_TILTED_CROSS, _DEBUG_CAPRAZ_BOYUT_PX, _DEBUG_CIZGI_KALINLIK_PX)
            org = (int(tespit["u"]) + _DEBUG_YAZI_OFSET_PX, int(tespit["v"]) - _DEBUG_YAZI_OFSET_PX)
            cv2.putText(cizim, "KARE", org, cv2.FONT_HERSHEY_SIMPLEX,
                        _DEBUG_YAZI_OLCEGI, _DEBUG_RENK_KABUL_BGR, _DEBUG_YAZI_KALINLIK_PX)
    except Exception as hata:
        return False, "CIZIM_ISTISNASI: " + str(hata)
    return True, cizim


def debug_goruntu_kaydet(kare_bgr, tespit, dosya_yolu, goruntu_ayar):
    ok, cizim = tespit_ciz(kare_bgr, tespit, goruntu_ayar)
    if not ok:
        return False, cizim
    try:
        yazildi = cv2.imwrite(dosya_yolu, cizim)
    except Exception as hata:
        return False, "DEBUG_YAZMA_ISTISNASI: " + str(hata)
    if not yazildi:
        return False, "DEBUG_DOSYASI_YAZILAMADI: " + dosya_yolu
    return True, "DEBUG_KAYDEDILDI: " + dosya_yolu


def canli_pencere_baslat(goruntu_ayar):
    if not goruntu_ayar["canli_pencere_aktif"]:
        return True, "CANLI_PENCERE_PASIF"
    try:
        cv2.namedWindow(_CANLI_PENCERE_ADI, cv2.WINDOW_NORMAL)
    except Exception as hata:
        return False, "CANLI_PENCERE_ACILAMADI: " + str(hata)
    return True, "CANLI_PENCERE_ACILDI"


def canli_pencere_goster(kare_bgr, tespit, kamera_ayar, goruntu_ayar, hud_satirlari, uyari_aktif):
    if not goruntu_ayar["canli_pencere_aktif"]:
        return True, "CANLI_PENCERE_PASIF"
    ok, cizim = tespit_ciz(kare_bgr, tespit, goruntu_ayar)
    if not ok:
        return False, cizim
    try:
        ic = kamera_parametreleri(kamera_ayar)
        merkez = (int(ic["cx"]), int(ic["cy"]))
        cv2.drawMarker(cizim, merkez, _CANLI_PENCERE_MERKEZ_RENK_BGR,
                       cv2.MARKER_CROSS, _DEBUG_CAPRAZ_BOYUT_PX, _DEBUG_CIZGI_KALINLIK_PX)
        for sira, satir in enumerate(hud_satirlari):
            renk = (_CANLI_PENCERE_UYARI_RENK_BGR
                    if (uyari_aktif and satir.startswith("UYARI"))
                    else _CANLI_PENCERE_HUD_RENK_BGR)
            cv2.putText(cizim, satir,
                        (_CANLI_PENCERE_HUD_X_PX, _CANLI_PENCERE_HUD_Y_PX + sira * _CANLI_PENCERE_HUD_SATIR_ARALIK_PX),
                        cv2.FONT_HERSHEY_SIMPLEX, _CANLI_PENCERE_HUD_OLCEK, renk, _CANLI_PENCERE_HUD_KALINLIK_PX)
        cv2.imshow(_CANLI_PENCERE_ADI, cizim)
        cv2.waitKey(_CANLI_PENCERE_BEKLEME_MS)
    except Exception as hata:
        return False, "CANLI_PENCERE_GOSTERME_HATASI: " + str(hata)
    return True, "CANLI_PENCERE_GUNCELLENDI"


def canli_pencere_kapat(goruntu_ayar):
    if not goruntu_ayar["canli_pencere_aktif"]:
        return True, "CANLI_PENCERE_PASIF"
    try:
        cv2.destroyAllWindows()
    except Exception as hata:
        return False, "CANLI_PENCERE_KAPATILAMADI: " + str(hata)
    return True, "CANLI_PENCERE_KAPATILDI"
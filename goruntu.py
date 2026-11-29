# -*- coding: utf-8 -*-
"""
goruntu.py - Gazebo kamera akışı, irtifa-uyarlamalı kırmızı kare tespiti (üçgen reddi),
piksel->NED hata, debug kaydı ve canlı OpenCV izleme penceresi.
Tüm sayısal değerler ayarlar.json "kamera" ve "goruntu" bölümlerinden parametre olarak gelir.
Tüm fonksiyonlar bool veya (bool, veri) döner.
"""

import importlib
import math
import threading
import time

import cv2
import numpy as np

from baglanti import sayi_mi, tam_sayi_mi


# --------------------------------------------------------------------------
# Ayar doğrulama
# --------------------------------------------------------------------------
def liste_gecerli_mi(deger, eleman_tipi):
    if not (isinstance(deger, list) and len(deger) > 0):
        return False
    if eleman_tipi == "metin":
        return all(isinstance(e, str) and len(e) > 0 for e in deger)
    return False


def kanal_listesi_gecerli_mi(deger, kanal_adlari):
    """uint8 aralığında tam sayılardan oluşan, kanal sayısı kadar uzunlukta liste."""
    ust = int(np.iinfo(np.uint8).max)
    if not (isinstance(deger, list) and len(deger) == len(kanal_adlari)):
        return False
    return all(tam_sayi_mi(e) and 0 <= e <= ust for e in deger)


def goruntu_ayar_dogrula(kamera_ayar, goruntu_ayar):
    kanal_adlari = ("h", "s", "v")
    if not isinstance(kamera_ayar, dict) or not isinstance(goruntu_ayar, dict):
        return False, "'kamera' ve 'goruntu' bölümleri JSON nesnesi olmalı"

    # ---- kamera ----
    if not (isinstance(kamera_ayar.get("topic"), str) and len(kamera_ayar["topic"]) > 0):
        return False, "kamera.topic eksik/hatalı"
    for ad in ("transport_modul_adaylari", "msgs_modul_adaylari"):
        if not liste_gecerli_mi(kamera_ayar.get(ad), "metin"):
            return False, "kamera." + ad + " eksik/hatalı (boş olmayan metin listesi)"
    for ad in ("genislik_px", "yukseklik_px"):
        if not (tam_sayi_mi(kamera_ayar.get(ad)) and kamera_ayar[ad] > 0):
            return False, "kamera." + ad + " eksik/hatalı (pozitif tam sayı)"
    for ad in ("cx", "cy", "fx", "fy", "ilk_kare_timeout_sn", "maks_kare_yasi_sn",
               "bekleme_poll_sn", "min_etkili_irtifa_m"):
        if not (sayi_mi(kamera_ayar.get(ad)) and kamera_ayar[ad] > 0):
            return False, "kamera." + ad + " eksik/hatalı (pozitif sayı)"
    if not (kamera_ayar["cx"] < kamera_ayar["genislik_px"] and kamera_ayar["cy"] < kamera_ayar["yukseklik_px"]):
        return False, "kamera.cx/cy görüntü boyutlarının içinde olmalı"
    for ad in ("platform_yuksekligi_m", "kamera_yaw_ofset_deg"):
        if not sayi_mi(kamera_ayar.get(ad)):
            return False, "kamera." + ad + " eksik/hatalı (sayı)"
    if kamera_ayar["platform_yuksekligi_m"] < 0:
        return False, "kamera.platform_yuksekligi_m negatif olamaz"
    for ad in ("ileri_eksen_isareti", "sag_eksen_isareti"):
        if not (sayi_mi(kamera_ayar.get(ad)) and kamera_ayar[ad] != 0):
            return False, "kamera." + ad + " eksik/hatalı (sıfırdan farklı sayı)"
    if not isinstance(kamera_ayar.get("roll_pitch_telafi_aktif"), bool):
        return False, "kamera.roll_pitch_telafi_aktif eksik/hatalı (bool)"
    formatlar = kamera_ayar.get("kare_formatlari")
    if not (isinstance(formatlar, dict) and len(formatlar) > 0):
        return False, "kamera.kare_formatlari eksik/hatalı"
    for ad, bilgi in formatlar.items():
        if not (isinstance(bilgi, dict) and tam_sayi_mi(bilgi.get("kanal")) and bilgi["kanal"] > 0
                and isinstance(bilgi.get("donusum"), str)):
            return False, "kamera.kare_formatlari." + ad + " hatalı (kanal, donusum)"
        if bilgi["donusum"] != "KOPYA" and not hasattr(cv2, bilgi["donusum"]):
            return False, "kamera.kare_formatlari." + ad + ".donusum OpenCV'de yok: " + bilgi["donusum"]

    # ---- goruntu ----
    for on_ek in ("hsv_alt_", "hsv_ust_"):
        for son_ek in ("1", "2"):
            ad = on_ek + son_ek
            if not kanal_listesi_gecerli_mi(goruntu_ayar.get(ad), kanal_adlari):
                return False, "goruntu." + ad + " eksik/hatalı (kanal sayısı kadar uint8 tam sayı)"
    for son_ek in ("1", "2"):
        alt = goruntu_ayar["hsv_alt_" + son_ek]
        ust = goruntu_ayar["hsv_ust_" + son_ek]
        if not all(a <= u for a, u in zip(alt, ust)):
            return False, "goruntu.hsv_alt_" + son_ek + " her kanalda hsv_ust_" + son_ek + " değerinden büyük olamaz"
    for ad in ("morfoloji_cekirdek_px", "maks_reddedilen_sayisi", "kare_kose_sayisi", "ucgen_kose_sayisi",
               "debug_cizgi_kalinlik_px", "debug_capraz_boyut_px", "debug_yazi_kalinlik_px",
               "canli_pencere_bekleme_ms", "canli_pencere_hud_kalinlik_px", "canli_pencere_hud_satir_aralik_px"):
        if not (tam_sayi_mi(goruntu_ayar.get(ad)) and goruntu_ayar[ad] > 0):
            return False, "goruntu." + ad + " eksik/hatalı (pozitif tam sayı)"
    for ad in ("morfoloji_acma_iterasyon", "morfoloji_kapama_iterasyon", "debug_yazi_ofset_px",
               "canli_pencere_hud_x_px", "canli_pencere_hud_y_px"):
        if not (tam_sayi_mi(goruntu_ayar.get(ad)) and goruntu_ayar[ad] >= 0):
            return False, "goruntu." + ad + " eksik/hatalı (negatif olmayan tam sayı)"
    for ad in ("ret_rapor_min_alan_px", "min_alan_px", "maks_alan_px", "approx_epsilon_orani",
               "min_solidity", "min_en_boy_orani", "maks_en_boy_orani", "min_extent", "debug_yazi_olcegi",
               "hedef_kenar_m", "dinamik_alan_alt_carpan", "dinamik_alan_ust_carpan", "canli_pencere_hud_olcek"):
        if not (sayi_mi(goruntu_ayar.get(ad)) and goruntu_ayar[ad] > 0):
            return False, "goruntu." + ad + " eksik/hatalı (pozitif sayı)"
    if not isinstance(goruntu_ayar.get("canli_pencere_aktif"), bool):
        return False, "goruntu.canli_pencere_aktif eksik/hatalı (bool)"
    if not (isinstance(goruntu_ayar.get("canli_pencere_adi"), str) and len(goruntu_ayar["canli_pencere_adi"]) > 0):
        return False, "goruntu.canli_pencere_adi eksik/hatalı (metin)"
    if goruntu_ayar["maks_alan_px"] <= goruntu_ayar["min_alan_px"]:
        return False, "goruntu.maks_alan_px, min_alan_px değerinden büyük olmalı"
    if goruntu_ayar["dinamik_alan_alt_carpan"] >= goruntu_ayar["dinamik_alan_ust_carpan"]:
        return False, "goruntu.dinamik_alan_alt_carpan, dinamik_alan_ust_carpan değerinden küçük olmalı"
    if goruntu_ayar["maks_en_boy_orani"] < goruntu_ayar["min_en_boy_orani"]:
        return False, "goruntu.maks_en_boy_orani, min_en_boy_orani değerinden küçük olamaz"
    if goruntu_ayar["kare_kose_sayisi"] == goruntu_ayar["ucgen_kose_sayisi"]:
        return False, "goruntu.kare_kose_sayisi ile ucgen_kose_sayisi aynı olamaz"
    for ad in ("min_solidity", "min_extent"):
        if goruntu_ayar[ad] > 1.0:
            return False, "goruntu." + ad + " 1.0 değerini aşamaz"
    for ad in ("debug_renk_kabul_bgr", "debug_renk_ucgen_bgr", "debug_renk_diger_bgr",
               "canli_pencere_merkez_renk_bgr", "canli_pencere_hud_renk_bgr", "canli_pencere_uyari_renk_bgr"):
        if not kanal_listesi_gecerli_mi(goruntu_ayar.get(ad), kanal_adlari):
            return False, "goruntu." + ad + " eksik/hatalı (BGR, uint8 tam sayılar)"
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
    ok, baglama = gz_baglama_hazirla(kamera_ayar["transport_modul_adaylari"], kamera_ayar["msgs_modul_adaylari"])
    if not ok:
        return False, baglama
    durum = {
        "kilit": threading.Lock(), "node": baglama["node"], "topic": kamera_ayar["topic"],
        "formatlar": kamera_ayar["kare_formatlari"],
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
def aday_degerlendir(kontur, alan, goruntu_ayar, min_alan_px, maks_alan_px):
    """Tek konturu geometrik kriterlerle (dinamik alan sınırlarıyla) değerlendirir."""
    bilgi = {"gecerli": False, "neden": "", "kose_sayisi": 0, "kutu": None}
    try:
        cevre = cv2.arcLength(kontur, True)
        yaklasik = cv2.approxPolyDP(kontur, goruntu_ayar["approx_epsilon_orani"] * cevre, True)
        kose = len(yaklasik)
        bilgi["kose_sayisi"] = kose

        if kose != goruntu_ayar["kare_kose_sayisi"]:
            if kose == goruntu_ayar["ucgen_kose_sayisi"]:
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


def hedef_tespit_et(kare_bgr, goruntu_ayar, irtifa_m, kamera_ayar):
    if kare_bgr is None or not hasattr(kare_bgr, "shape") or kare_bgr.size == 0:
        return False, "KARE_BOS_VEYA_GECERSIZ"
    if not sayi_mi(irtifa_m):
        return False, "GECERSIZ_GIRDI: irtifa_m"
    etkili = irtifa_m - kamera_ayar["platform_yuksekligi_m"]
    if etkili <= kamera_ayar["min_etkili_irtifa_m"]:
        return False, "ETKILI_IRTIFA_YETERSIZ(h=" + str(etkili) + " m)"

    beklenen_alan = ((kamera_ayar["fx"] * goruntu_ayar["hedef_kenar_m"] / etkili)
                     * (kamera_ayar["fy"] * goruntu_ayar["hedef_kenar_m"] / etkili))
    dinamik_min_alan = max(goruntu_ayar["min_alan_px"], beklenen_alan * goruntu_ayar["dinamik_alan_alt_carpan"])
    dinamik_maks_alan = min(goruntu_ayar["maks_alan_px"], beklenen_alan * goruntu_ayar["dinamik_alan_ust_carpan"])
    if dinamik_min_alan > dinamik_maks_alan:
        return False, ("DINAMIK_ALAN_ARALIGI_GECERSIZ(min=" + str(dinamik_min_alan)
                       + ", maks=" + str(dinamik_maks_alan) + ")")
    try:
        hsv = cv2.cvtColor(kare_bgr, cv2.COLOR_BGR2HSV)
        maske_1 = cv2.inRange(hsv, np.array(goruntu_ayar["hsv_alt_1"], dtype=np.uint8),
                              np.array(goruntu_ayar["hsv_ust_1"], dtype=np.uint8))
        maske_2 = cv2.inRange(hsv, np.array(goruntu_ayar["hsv_alt_2"], dtype=np.uint8),
                              np.array(goruntu_ayar["hsv_ust_2"], dtype=np.uint8))
        maske = cv2.bitwise_or(maske_1, maske_2)
        k = goruntu_ayar["morfoloji_cekirdek_px"]
        cekirdek = np.ones((k, k), dtype=np.uint8)
        if goruntu_ayar["morfoloji_acma_iterasyon"] > 0:
            maske = cv2.morphologyEx(maske, cv2.MORPH_OPEN, cekirdek,
                                     iterations=goruntu_ayar["morfoloji_acma_iterasyon"])
        if goruntu_ayar["morfoloji_kapama_iterasyon"] > 0:
            maske = cv2.morphologyEx(maske, cv2.MORPH_CLOSE, cekirdek,
                                     iterations=goruntu_ayar["morfoloji_kapama_iterasyon"])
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
        ok, bilgi = aday_degerlendir(kontur, alan, goruntu_ayar, dinamik_min_alan, dinamik_maks_alan)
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
        return True, {
            "bulundu": False, "reddedilenler": reddedilenler,
            "beklenen_alan_px": beklenen_alan, "dinamik_min_alan_px": dinamik_min_alan,
            "dinamik_maks_alan_px": dinamik_maks_alan,
        }
    en_iyi = max(gecerliler, key=lambda aday: aday["skor"])
    return True, {
        "bulundu": True, "u": en_iyi["u"], "v": en_iyi["v"], "alan_px": en_iyi["alan_px"],
        "kose_sayisi": en_iyi["kose_sayisi"], "kutu": en_iyi["kutu"],
        "reddedilenler": reddedilenler,
        "beklenen_alan_px": beklenen_alan, "dinamik_min_alan_px": dinamik_min_alan,
        "dinamik_maks_alan_px": dinamik_maks_alan,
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

    x_n = (u - kamera_ayar["cx"]) / kamera_ayar["fx"]
    y_n = (v - kamera_ayar["cy"]) / kamera_ayar["fy"]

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
        kalinlik = goruntu_ayar["debug_cizgi_kalinlik_px"]
        ofset = goruntu_ayar["debug_yazi_ofset_px"]
        for ret in tespit.get("reddedilenler", []):
            if ret["neden"].startswith("UCGEN"):
                renk = tuple(goruntu_ayar["debug_renk_ucgen_bgr"])
            else:
                renk = tuple(goruntu_ayar["debug_renk_diger_bgr"])
            cv2.polylines(cizim, [ret["kontur"]], True, renk, kalinlik)
            org = (int(ret["merkez"][0]) + ofset, int(ret["merkez"][1]) - ofset)
            cv2.putText(cizim, "RED:" + ret["neden"], org, cv2.FONT_HERSHEY_SIMPLEX,
                        goruntu_ayar["debug_yazi_olcegi"], renk, goruntu_ayar["debug_yazi_kalinlik_px"])
        if tespit.get("bulundu"):
            renk = tuple(goruntu_ayar["debug_renk_kabul_bgr"])
            cv2.polylines(cizim, [tespit["kutu"]], True, renk, kalinlik)
            cv2.drawMarker(cizim, (int(tespit["u"]), int(tespit["v"])), renk, cv2.MARKER_TILTED_CROSS,
                           goruntu_ayar["debug_capraz_boyut_px"], kalinlik)
            org = (int(tespit["u"]) + ofset, int(tespit["v"]) - ofset)
            cv2.putText(cizim, "KARE", org, cv2.FONT_HERSHEY_SIMPLEX,
                        goruntu_ayar["debug_yazi_olcegi"], renk, goruntu_ayar["debug_yazi_kalinlik_px"])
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
        cv2.namedWindow(goruntu_ayar["canli_pencere_adi"], cv2.WINDOW_NORMAL)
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
        merkez = (int(kamera_ayar["cx"]), int(kamera_ayar["cy"]))
        cv2.drawMarker(cizim, merkez, tuple(goruntu_ayar["canli_pencere_merkez_renk_bgr"]),
                       cv2.MARKER_CROSS, goruntu_ayar["debug_capraz_boyut_px"],
                       goruntu_ayar["debug_cizgi_kalinlik_px"])
        x = goruntu_ayar["canli_pencere_hud_x_px"]
        y_bas = goruntu_ayar["canli_pencere_hud_y_px"]
        aralik = goruntu_ayar["canli_pencere_hud_satir_aralik_px"]
        for sira, satir in enumerate(hud_satirlari):
            renk = tuple(goruntu_ayar["canli_pencere_uyari_renk_bgr"]
                         if (uyari_aktif and satir.startswith("UYARI"))
                         else goruntu_ayar["canli_pencere_hud_renk_bgr"])
            cv2.putText(cizim, satir, (x, y_bas + sira * aralik), cv2.FONT_HERSHEY_SIMPLEX,
                        goruntu_ayar["canli_pencere_hud_olcek"], renk,
                        goruntu_ayar["canli_pencere_hud_kalinlik_px"])
        cv2.imshow(goruntu_ayar["canli_pencere_adi"], cizim)
        cv2.waitKey(goruntu_ayar["canli_pencere_bekleme_ms"])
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

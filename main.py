# -*- coding: utf-8 -*-
"""
main.py - Aşama 5: tam otonom görev + gorev_kaydi.csv kaydı + canlı kamera penceresi + disarm mesafe doğrulaması.
Akış: bağlan -> kamera -> canlı pencere -> kalkış -> gimbal
      -> durum makinesi (TAKIP / KAYIP_KURTARMA / SON_ORTALAMA / INIS)
      -> platforma kontrollü iniş (LAND) + disarm ve yatay uzaklık doğrulaması.
Kontrollü iniş doğrulanmadan görev biterse (hata / hedef kaybı / Ctrl+C) finally içinde guvenli_rtl() çağrılır.
Kullanım: python3 main.py [--ayar ayarlar.json]
"""

import argparse
import csv
import json
import math
import os
import sys
import time

import baglanti as b
import durum_makinesi as d
import goruntu as g
import takip as t


# --------------------------------------------------------------------------
# Ayar
# --------------------------------------------------------------------------
def ayar_oku(yol):
    if not os.path.isfile(yol):
        return False, "Ayar dosyası bulunamadı: " + yol
    try:
        with open(yol, "r", encoding="utf-8") as dosya:
            veri = json.load(dosya)
    except (OSError, ValueError) as hata:
        return False, "Ayar dosyası okunamadı/bozuk: " + str(hata)
    if not isinstance(veri, dict):
        return False, "Ayar dosyasının kökü JSON nesnesi olmalı"
    for bolum in ("mavlink", "ucus", "kamera", "goruntu", "takip", "inis_gorevi", "gorev_kaydi"):
        if not isinstance(veri.get(bolum), dict):
            return False, "ayarlar.json'da eksik bölüm: " + bolum
    return True, veri


# --------------------------------------------------------------------------
# Görev kaydı (gorev_kaydi.csv)
# --------------------------------------------------------------------------
def gorev_kaydi_ayar_dogrula(kayit_ayar):
    if not isinstance(kayit_ayar, dict):
        return False, "'gorev_kaydi' bölümü JSON nesnesi olmalı"
    if not (isinstance(kayit_ayar.get("csv_dosyasi"), str) and len(kayit_ayar["csv_dosyasi"]) > 0):
        return False, "gorev_kaydi.csv_dosyasi eksik/hatalı (metin)"
    if not (b.tam_sayi_mi(kayit_ayar.get("csv_flush_aralik_adim")) and kayit_ayar["csv_flush_aralik_adim"] > 0):
        return False, "gorev_kaydi.csv_flush_aralik_adim eksik/hatalı (pozitif tam sayı)"
    if not (b.tam_sayi_mi(kayit_ayar.get("ondalik_hane")) and kayit_ayar["ondalik_hane"] >= 0):
        return False, "gorev_kaydi.ondalik_hane eksik/hatalı (negatif olmayan tam sayı)"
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


# --------------------------------------------------------------------------
# Algı adımı
# --------------------------------------------------------------------------
def algi_adimi(baglanti, kamera_durumu, kamera_ayar, goruntu_ayar, mav_ayar):
    """Telemetri yoksa telem=None; kare yoksa telem dolu, hazir=False; ikisi de varsa tespit yapılır."""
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


# --------------------------------------------------------------------------
# Görev döngüsü (durum makinesi)
# --------------------------------------------------------------------------
def gorev_dongusu(baglanti, kamera_durumu, takip_ayar, inis_ayar, kamera_ayar, goruntu_ayar, ucus_ayar, mav_ayar,
                  kayit_durumu, kayit_ayar, gorev_t0):
    adim_suresi = 1.0 / ucus_ayar["hiz_komut_hz"]
    ondalik = inis_ayar["ondalik_hane"]
    esik_irtifa = takip_ayar["takip_irtifasi_m"] + takip_ayar["irtifa_bant_m"]
    son_esik_irtifa = inis_ayar["son_yaklasma_irtifasi_m"] + inis_ayar["son_irtifa_bant_m"]
    baslangic = time.monotonic()
    hedef_zaman = baslangic
    onceki = None
    araliklar = []
    adim = 0
    tespit_sayisi = 0
    ucgen_ret_sayisi = 0
    son_kare_no = None
    son_kestirim = None
    son_olcum = None
    son_hata = None
    son_tespit_px = None
    min_irtifa = None
    alcak_toplam = 0.0
    alcak_adet = 0
    alcak_maks = 0.0
    yuksek_kare_kaydedildi = False
    yuksek_tam_kaydedildi = False
    alcak_kaydedildi = False
    son_alcak_kaydedildi = False
    debug_ok = True
    telem_kayip_baslangic = None
    bant_ilk_zaman = None
    kayip_test_baslangic = None
    kayip_test_bitti = False
    inis_hazir = False

    ok, kestirici = t.kestirici_olustur()
    if not ok:
        return False, "KESTIRICI_OLUSTURULAMADI: " + str(kestirici)
    ok, dm = d.durum_olustur()
    if not ok:
        return False, "DURUM_OLUSTURULAMADI: " + str(dm)

    while time.monotonic() - baslangic < inis_ayar["gorev_timeout_sn"]:
        if adim >= inis_ayar["gorev_maks_adim"]:
            return False, "GOREV_MAKS_ADIM_ASILDI"
        simdi = time.monotonic()
        if onceki is not None:
            araliklar.append(simdi - onceki)
        onceki = simdi

        ok, algi = algi_adimi(baglanti, kamera_durumu, kamera_ayar, goruntu_ayar, mav_ayar)
        if not ok:
            return False, str(algi)

        telem = algi["telem"]
        dmr = None
        hata = None
        tespit_var = False
        kayip_test_etkin = False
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
            son_alcakta = irtifa <= son_esik_irtifa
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
                if tespit["bulundu"] and son_alcakta and not son_alcak_kaydedildi:
                    ok, mesaj = g.debug_goruntu_kaydet(
                        algi["kare"], tespit, takip_ayar["debug_alcak_dosyasi"], goruntu_ayar)
                    alcak_kaydedildi = True
                    son_alcak_kaydedildi = True
                    debug_ok = debug_ok and ok
                    print("[DEBUG-SON-ALCAK] " + str(ok) + " | " + mesaj)
                elif tespit["bulundu"] and alcakta and not alcak_kaydedildi:
                    ok, mesaj = g.debug_goruntu_kaydet(
                        algi["kare"], tespit, takip_ayar["debug_alcak_dosyasi"], goruntu_ayar)
                    alcak_kaydedildi = True
                    debug_ok = debug_ok and ok
                    print("[DEBUG-ALCAK] " + str(ok) + " | " + mesaj)
                tespit_var = tespit["bulundu"]

            if (inis_ayar["kayip_test_aktif"] and not kayip_test_bitti and bant_ilk_zaman is not None
                    and simdi - bant_ilk_zaman >= inis_ayar["kayip_test_gecikme_sn"]):
                if kayip_test_baslangic is None:
                    kayip_test_baslangic = simdi
                    print("[KAYIP-TEST] tespit zorla kapatıldı (" + str(inis_ayar["kayip_test_sure_sn"]) + " sn)")
                if simdi - kayip_test_baslangic < inis_ayar["kayip_test_sure_sn"]:
                    tespit_var = False
                    kayip_test_etkin = True
                else:
                    kayip_test_bitti = True
                    print("[KAYIP-TEST] bitti, tespit serbest")

            if tespit_var:
                ok, hata = g.pikselden_ned_hataya(tespit["u"], tespit["v"], irtifa, telem["attitude"], kamera_ayar)
                if not ok:
                    return False, "PIKSEL_NED_HATASI: " + str(hata)
                olcum = (telem["ned"]["x"] + hata["hata_n_m"], telem["ned"]["y"] + hata["hata_e_m"])
                son_olcum = olcum
                son_hata = hata
                son_tespit_px = (tespit["u"], tespit["v"])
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

            ok, dmr = d.durum_adimi_isle(dm, tespit_var, hata, olcum, son_kestirim, telem, simdi, inis_ayar, takip_ayar)
            if not ok:
                return False, "DURUM_HATASI: " + str(dmr)
            if dmr["gecis_mesaji"]:
                print("[DURUM] " + dmr["gecis_mesaji"])
            vn, ve, vd = dmr["vn"], dmr["ve"], dmr["vd"]

            if algi["hazir"]:
                gosterim_tespit = (
                    {"bulundu": False, "reddedilenler": algi["tespit"]["reddedilenler"]}
                    if kayip_test_etkin else algi["tespit"]
                )
                hata_yazi = "-" if hata is None else str(round(hata["yatay_mesafe_m"], ondalik)) + "m"
                hiz_yazi = "-" if son_kestirim is None else str(round(son_kestirim["hedef_hiz_mps"], ondalik)) + "m/s"
                hud = [
                    "DURUM: " + dmr["durum"] + " | h=" + str(round(irtifa, ondalik)) + "m | " + dmr["neden"],
                    "HATA: " + hata_yazi + " | HEDEF HIZ: " + hiz_yazi + " | UCGEN RED: " + str(ucgen_ret_sayisi),
                ]
                if kayip_test_etkin:
                    hud.append("UYARI: KAYIP TESTI AKTIF - KOR INIS ENGELLENIYOR")
                ok, pencere_mesaj = g.canli_pencere_goster(
                    algi["kare"], gosterim_tespit, kamera_ayar, goruntu_ayar, hud, kayip_test_etkin)
                if not ok:
                    return False, "CANLI_PENCERE_HATASI: " + str(pencere_mesaj)

        ok, uygulanan = b.hiz_komutu_gonder(baglanti, vn, ve, vd, ucus_ayar)
        if not ok:
            return False, "HIZ_KOMUTU_HATASI: " + str(uygulanan)

        olay = ""
        if dmr is not None and dmr["gecis_mesaji"]:
            olay = dmr["gecis_mesaji"].split(" (")[0].replace(" -> ", "->")
        ok, satir = dongu_satiri_olustur(time.time(), simdi - gorev_t0, adim, dmr, telem, hata, son_kestirim,
                                         tespit_var, uygulanan, ucgen_ret_sayisi, olay)
        if not ok:
            return False, "KAYIT_SATIRI_OLUSTURULAMADI: " + str(satir)
        ok, mesaj = kayit_satir_yaz(kayit_durumu, satir, kayit_ayar)
        if not ok:
            return False, "KAYIT_HATASI: " + mesaj

        if dmr is not None and dmr["rtl_gerekli"]:
            print("[KOR-INIS-ENGELLENDI] Hedef görsel olarak doğrulanamadığı için iniş yapılmadı -> Acil RTL ("
                  + dmr["neden"] + ")")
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
    if not (yuksek_kare_kaydedildi and alcak_kaydedildi and debug_ok):
        return False, "DEBUG_GORUNTUSU_KAYDEDILEMEDI (görev çıktısı doğrulanamadı)"
    if alcak_adet == 0:
        return False, "ALCAK_IRTIFA_METRIGI_YOK"
    if son_olcum is None or son_hata is None or son_tespit_px is None:
        return False, "SON_GORSEL_HEDEF_DOGRULANAMADI"
    cipa_ned = None if dm["cipa_n"] is None else (dm["cipa_n"], dm["cipa_e"])
    return True, {"ortalama_hz": ortalama_hz, "gecmis": dm["gecmis"], "tespit_sayisi": tespit_sayisi,
                  "ucgen_ret_gozlemi": ucgen_ret_sayisi, "min_irtifa_m": min_irtifa, "sure_sn": sure,
                  "adim": adim, "alcak_ort_hata_m": alcak_toplam / alcak_adet, "alcak_maks_hata_m": alcak_maks,
                  "son_hedef_ned": son_olcum, "cipa_ned": cipa_ned,
                  "son_kamera_hata_m": son_hata["yatay_mesafe_m"], "son_tespit_px": son_tespit_px}


# --------------------------------------------------------------------------
# Görev akışı
# --------------------------------------------------------------------------
def gorev_adimlari(baglanti, kamera_durumu, mav, ucus, kamera, goruntu, takip_ayar, inis_ayar, kayit_ayar,
                   kayit_durumu, durum):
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

    ok, gorev_sonuc = gorev_dongusu(baglanti, kamera_durumu, takip_ayar, inis_ayar, kamera, goruntu, ucus, mav,
                                    kayit_durumu, kayit_ayar, gorev_t0)
    if not ok:
        print("[GOREV] False | " + str(gorev_sonuc))
        return False
    adim_sayisi = gorev_sonuc["adim"]
    ondalik = inis_ayar["ondalik_hane"]
    print("[GOREV] True | INIS KRITERLERI ONAYLANDI (GORSEL DOGRULAMALI - KOR INIS DEGIL)")
    print("  Görsel iniş onayı          : tespit=True, kamera yatay hata="
          + str(round(gorev_sonuc["son_kamera_hata_m"], ondalik)) + " m, piksel=("
          + str(round(gorev_sonuc["son_tespit_px"][0], ondalik)) + ", "
          + str(round(gorev_sonuc["son_tespit_px"][1], ondalik)) + ")")
    print("  Ortalama komut Hz          : " + str(round(gorev_sonuc["ortalama_hz"], ondalik)))
    print("  Durum geçişleri            :")
    for gecis in gorev_sonuc["gecmis"]:
        print("    t=" + str(round(gecis["zaman"], ondalik)) + " " + gecis["kimden"] + " -> " + gecis["kime"]
              + " (" + gecis["mesaj"] + ")")
    print("  Alçakta ort/maks yatay hata: " + str(round(gorev_sonuc["alcak_ort_hata_m"], ondalik)) + " / "
          + str(round(gorev_sonuc["alcak_maks_hata_m"], ondalik)) + " m")
    print("  Tespit adımı / üçgen ret   : " + str(gorev_sonuc["tespit_sayisi"]) + " / "
          + str(gorev_sonuc["ucgen_ret_gozlemi"]))
    print("  Minimum irtifa             : " + str(round(gorev_sonuc["min_irtifa_m"], ondalik)) + " m")
    print("  Süre (sn) / adım           : " + str(round(gorev_sonuc["sure_sn"], ondalik)) + " / "
          + str(gorev_sonuc["adim"]))

    ok, inis_sonuc = d.platforma_in_ve_dogrula(baglanti, inis_ayar, ucus, mav)
    if not ok:
        print("[INIS] False | " + str(inis_sonuc))
        return False
    dn_hedef = inis_sonuc["son_ned"]["x"] - gorev_sonuc["son_hedef_ned"][0]
    de_hedef = inis_sonuc["son_ned"]["y"] - gorev_sonuc["son_hedef_ned"][1]
    yatay_uzaklik_hedef = math.hypot(dn_hedef, de_hedef)

    print("[INIS] True | DISARM + IRTIFA DOGRULANDI")
    print("  Son iniş NED (x, y)        : (" + str(round(inis_sonuc["son_ned"]["x"], ondalik)) + ", "
          + str(round(inis_sonuc["son_ned"]["y"], ondalik)) + ") m")
    print("  Son irtifa                 : " + str(round(inis_sonuc["son_irtifa_m"], ondalik)) + " m")
    print("  İniş süresi                : " + str(round(inis_sonuc["inis_sure_sn"], ondalik)) + " sn")
    print("[DISARM-MESAFE] Yatay uzaklık (son görsel hedefe göre): "
          + str(round(yatay_uzaklik_hedef, ondalik)) + " m (dN=" + str(round(dn_hedef, ondalik))
          + ", dE=" + str(round(de_hedef, ondalik)) + ", hedef NED=("
          + str(round(gorev_sonuc["son_hedef_ned"][0], ondalik)) + ", "
          + str(round(gorev_sonuc["son_hedef_ned"][1], ondalik)) + "))")
    if gorev_sonuc["cipa_ned"] is not None:
        dn_cipa = inis_sonuc["son_ned"]["x"] - gorev_sonuc["cipa_ned"][0]
        de_cipa = inis_sonuc["son_ned"]["y"] - gorev_sonuc["cipa_ned"][1]
        yatay_uzaklik_cipa = math.hypot(dn_cipa, de_cipa)
        print("[DISARM-MESAFE] Yatay uzaklık (durma çıpasına göre)   : "
              + str(round(yatay_uzaklik_cipa, ondalik)) + " m (dN=" + str(round(dn_cipa, ondalik))
              + ", dE=" + str(round(de_cipa, ondalik)) + ", çıpa NED=("
              + str(round(gorev_sonuc["cipa_ned"][0], ondalik)) + ", "
              + str(round(gorev_sonuc["cipa_ned"][1], ondalik)) + "))")

    durum["gorev_yere_indi"] = True
    ok, mesaj = inis_satiri_yaz(kayit_durumu, kayit_ayar, inis_sonuc, adim_sayisi, gorev_t0)
    print("[KAYIT-INIS] " + str(ok) + " | " + mesaj)
    if not ok:
        return False
    return True


def gorev_calistir(mav, ucus, kamera, goruntu, takip_ayar, inis_ayar, kayit_ayar):
    ok, baglanti = b.mavlink_baglan(mav)
    if not ok:
        print("[HATA] MAVLink bağlantısı kurulamadı: " + str(baglanti))
        return False
    print("[BAGLANTI] True | iki istemci heartbeat ve taze telemetri ile doğrulandı")

    ok, kamera_durumu = g.kamera_baslat(kamera)
    if not ok:
        print("[HATA] Kamera başlatılamadı: " + str(kamera_durumu))
        kapat_ok, kapat_mesaj = b.baglanti_kapat(baglanti)
        print("[KAPAT] " + str(kapat_ok) + " | " + kapat_mesaj)
        return False
    print("[KAMERA] True | ilk geçerli kare alındı (" + kamera_durumu["ayrinti"] + ")")

    ok, kayit_durumu = kayit_baslat(kayit_ayar)
    if not ok:
        print("[HATA] Görev kaydı başlatılamadı: " + str(kayit_durumu))
        kamera_ok, kamera_mesaj = g.kamera_kapat(kamera_durumu)
        print("[KAMERA KAPAT] " + str(kamera_ok) + " | " + kamera_mesaj)
        kapat_ok, kapat_mesaj = b.baglanti_kapat(baglanti)
        print("[KAPAT] " + str(kapat_ok) + " | " + kapat_mesaj)
        return False
    print("[KAYIT] True | " + kayit_ayar["csv_dosyasi"] + " açıldı")

    ok, pencere_mesaj = g.canli_pencere_baslat(goruntu)
    print("[PENCERE] " + str(ok) + " | " + pencere_mesaj)
    if not ok:
        kayit_ok, kayit_mesaj = kayit_kapat(kayit_durumu)
        print("[KAYIT KAPAT] " + str(kayit_ok) + " | " + kayit_mesaj)
        kamera_ok, kamera_mesaj = g.kamera_kapat(kamera_durumu)
        print("[KAMERA KAPAT] " + str(kamera_ok) + " | " + kamera_mesaj)
        kapat_ok, kapat_mesaj = b.baglanti_kapat(baglanti)
        print("[KAPAT] " + str(kapat_ok) + " | " + kapat_mesaj)
        return False

    durum = {"ucus_basladi": False, "gorev_yere_indi": False}
    sonuc = False
    try:
        sonuc = gorev_adimlari(baglanti, kamera_durumu, mav, ucus, kamera, goruntu, takip_ayar, inis_ayar,
                               kayit_ayar, kayit_durumu, durum)
    except KeyboardInterrupt:
        print("[UYARI] Ctrl+C: güvenli RTL'ye geçiliyor")
        sonuc = False
    except Exception as hata:
        print("[HATA] Beklenmeyen istisna: " + str(hata))
        sonuc = False
    finally:
        if durum["ucus_basladi"] and not durum["gorev_yere_indi"]:
            rtl_ok, rtl_mesaj = b.guvenli_rtl(baglanti, ucus, mav)
            print("[ACIL RTL] " + str(rtl_ok) + " | " + str(rtl_mesaj))
            if not rtl_ok:
                print("[KRITIK] Acil RTL doğrulanamadı! Manuel müdahale gerekebilir.")
            sonuc = False
        pencere_ok, pencere_mesaj = g.canli_pencere_kapat(goruntu)
        print("[PENCERE KAPAT] " + str(pencere_ok) + " | " + pencere_mesaj)
        kayit_ok, kayit_mesaj = kayit_kapat(kayit_durumu)
        print("[KAYIT KAPAT] " + str(kayit_ok) + " | " + kayit_mesaj)
        kamera_ok, kamera_mesaj = g.kamera_kapat(kamera_durumu)
        print("[KAMERA KAPAT] " + str(kamera_ok) + " | " + kamera_mesaj)
        kapat_ok, kapat_mesaj = b.baglanti_kapat(baglanti)
        print("[KAPAT] " + str(kapat_ok) + " | " + kapat_mesaj)
        if not (pencere_ok and kayit_ok and kamera_ok and kapat_ok):
            sonuc = False
    return sonuc


def main():
    ayristirici = argparse.ArgumentParser(
        description="Aşama 5: tam otonom takip, durum makinesi, platforma iniş, canlı kamera ve CSV kaydı")
    ayristirici.add_argument(
        "--ayar", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "ayarlar.json"))
    argumanlar = ayristirici.parse_args()

    ok, veri = ayar_oku(argumanlar.ayar)
    if not ok:
        print("[HATA] " + str(veri))
        return False
    mav, ucus, kamera, goruntu, takip_ayar, inis_ayar, kayit_ayar = (
        veri["mavlink"], veri["ucus"], veri["kamera"], veri["goruntu"], veri["takip"], veri["inis_gorevi"],
        veri["gorev_kaydi"])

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

    sonuc = gorev_calistir(mav, ucus, kamera, goruntu, takip_ayar, inis_ayar, kayit_ayar)
    print("GÖREV SONUCU: " + ("BAŞARILI" if sonuc else "BAŞARISIZ"))
    return sonuc


if __name__ == "__main__":
    sys.exit(int(not main()))

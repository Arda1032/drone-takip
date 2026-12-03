# -*- coding: utf-8 -*-
"""
main.py - TARAMA + tam otonom görev + gorev_kaydi.csv kaydı + canlı kamera penceresi + otomatik platform süreci/tetik.
Kullanım: python3 main.py [--ayar ayarlar.json] [--senaryo normal|kayip] [--harici-hedef]
"""

import argparse
import csv
import json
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
    for bolum in ("mavlink", "ucus", "kamera", "goruntu", "takip", "inis_gorevi", "gorev_kaydi", "tarama", "senkron", "kayit"):
        if not isinstance(veri.get(bolum), dict):
            return False, "ayarlar.json'da eksik bölüm: " + bolum
    return True, veri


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


def senkron_ayar_dogrula(senkron_ayar):
    if not isinstance(senkron_ayar, dict):
        return False, "'senkron' bölümü JSON nesnesi olmalı"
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


def alt_surec_baslat(senkron_ayar, ayar_yolu, senaryo, hedef_csv_yolu):
    for yol in (senkron_ayar["tetik_dosyasi"], hedef_csv_yolu):
        ok, mesaj = dosya_sil(yol)
        if not ok:
            return False, mesaj
    betik = os.path.join(os.path.dirname(os.path.abspath(__file__)), senkron_ayar["hedef_script_dosyasi"])
    if not os.path.isfile(betik):
        return False, "HEDEF_BETIGI_BULUNAMADI: " + betik
    komut = [sys.executable, betik, "--ayar", ayar_yolu, "--senaryo", senaryo,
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


def gorev_dongusu(baglanti, kamera_durumu, takip_ayar, inis_ayar, kamera_ayar, goruntu_ayar, ucus_ayar, mav_ayar,
                  kayit_durumu, kayit_ayar, gorev_t0, tarama_ayar, tetik_yolu, pencere):
    adim_suresi = 1.0 / ucus_ayar["hiz_komut_hz"]
    ondalik = inis_ayar["ondalik_hane"]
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

            ok, dmr = d.durum_adimi_isle(dm, tespit_var, hata, olcum, son_kestirim, telem, simdi, inis_ayar,
                                         takip_ayar, tarama_ayar)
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
    if not (yuksek_kare_kaydedildi and alcak_kaydedildi and debug_ok):
        return False, "DEBUG_GORUNTUSU_KAYDEDILEMEDI (görev çıktısı doğrulanamadı)"
    if alcak_adet == 0:
        return False, "ALCAK_IRTIFA_METRIGI_YOK"
    return True, {"ortalama_hz": ortalama_hz, "gecmis": dm["gecmis"], "tespit_sayisi": tespit_sayisi,
                  "ucgen_ret_gozlemi": ucgen_ret_sayisi, "min_irtifa_m": min_irtifa, "sure_sn": sure,
                  "adim": adim, "alcak_ort_hata_m": alcak_toplam / alcak_adet, "alcak_maks_hata_m": alcak_maks,
                  "son_olcum_ned": son_olcum, "cipa": (dm["cipa_n"], dm["cipa_e"])}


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
    ondalik = inis_ayar["ondalik_hane"]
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
            ok, veri = alt_surec_baslat(senkron_ayar, hedef_ayar["ayar_yolu"], hedef_ayar["senaryo"], hedef_ayar["csv_yolu"])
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
    ayristirici.add_argument(
        "--ayar", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "ayarlar.json"))
    ayristirici.add_argument("--senaryo", choices=("normal", "kayip"), default="normal",
                             help="hedef_hareket.py senaryosu (kayip: 3.0 m/s fiziksel hedef kaybı)")
    ayristirici.add_argument("--harici-hedef", action="store_true",
                             help="hedef_hareket.py alt sürecini başlatma (ayrı terminalden elle çalıştırıldı)")
    argumanlar = ayristirici.parse_args()

    ayar_yolu = os.path.abspath(argumanlar.ayar)
    ok, veri = ayar_oku(ayar_yolu)
    if not ok:
        print("[HATA] " + str(veri))
        return False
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
    if argumanlar.senaryo == "kayip" and not isinstance(veri.get("kayip_senaryosu"), dict):
        print("[HATA] --senaryo kayip için ayarlar.json'da 'kayip_senaryosu' bölümü gerekli")
        return False
    if not (isinstance(veri["kayit"].get("csv_dosyasi"), str) and len(veri["kayit"]["csv_dosyasi"]) > 0):
        print("[HATA] kayit.csv_dosyasi (hedef_gercek.csv) eksik/hatalı")
        return False
    hedef_ayar = {"ayar_yolu": ayar_yolu, "senaryo": argumanlar.senaryo, "harici": argumanlar.harici_hedef,
                  "csv_yolu": veri["kayit"]["csv_dosyasi"]}

    sonuc = gorev_calistir(mav, ucus, kamera, goruntu, takip_ayar, inis_ayar, kayit_ayar, tarama_ayar,
                           senkron_ayar, hedef_ayar)
    print("GÖREV SONUCU: " + ("BAŞARILI" if sonuc else "BAŞARISIZ"))
    return sonuc


if __name__ == "__main__":
    sys.exit(int(not main()))

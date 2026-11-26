# -*- coding: utf-8 -*-
"""
main.py - Aşama 2B: sabit hedefte (hiz_mps=0.0) kırmızı kareye hız komutuyla P-kontrol ortalama.
Akış: bağlan -> kamera -> kalkış -> gimbal -> ortalama -> kısa durma -> güvenli RTL.
Herhangi bir adım False / istisna / Ctrl+C olursa finally içinde havadaysa guvenli_rtl() çağrılır.
Kullanım: python3 main.py [--ayar ayarlar.json]
"""

import argparse
import json
import os
import sys
import time

import baglanti as b
import goruntu as g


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
    for bolum in ("mavlink", "ucus", "kamera", "goruntu", "kontrol"):
        if not isinstance(veri.get(bolum), dict):
            return False, "ayarlar.json'da eksik bölüm: " + bolum
    return True, veri


def kontrol_ayar_dogrula(kontrol_ayar, ucus_ayar):
    pozitif = ["ortalama_irtifasi_m", "ortalama_timeout_sn", "kp_yatay", "kp_dikey", "ortalama_tolerans_m",
               "ortalama_dogrulama_suresi_sn", "maks_kayip_suresi_sn", "kisa_durma_sure_sn"]
    negatif_olmayan = ["gimbal_yerlesme_suresi_sn", "olu_bant_m"]
    pozitif_tam = ["ortalama_maks_adim", "ilerleme_log_aralik_adim"]
    for ad in pozitif:
        if not (ad in kontrol_ayar and b.sayi_mi(kontrol_ayar[ad]) and kontrol_ayar[ad] > 0):
            return False, "kontrol." + ad + " eksik/hatalı (pozitif sayı)"
    for ad in negatif_olmayan:
        if not (ad in kontrol_ayar and b.sayi_mi(kontrol_ayar[ad]) and kontrol_ayar[ad] >= 0):
            return False, "kontrol." + ad + " eksik/hatalı (negatif olmayan sayı)"
    for ad in pozitif_tam:
        if not (ad in kontrol_ayar and b.tam_sayi_mi(kontrol_ayar[ad]) and kontrol_ayar[ad] > 0):
            return False, "kontrol." + ad + " eksik/hatalı (pozitif tam sayı)"
    if not (b.tam_sayi_mi(kontrol_ayar.get("ondalik_hane")) and kontrol_ayar["ondalik_hane"] >= 0):
        return False, "kontrol.ondalik_hane eksik/hatalı (negatif olmayan tam sayı)"
    if not b.sayi_mi(kontrol_ayar.get("gimbal_pitch_deg")):
        return False, "kontrol.gimbal_pitch_deg eksik/hatalı (sayı)"
    if not (isinstance(kontrol_ayar.get("debug_goruntu_dosyasi"), str) and len(kontrol_ayar["debug_goruntu_dosyasi"]) > 0):
        return False, "kontrol.debug_goruntu_dosyasi eksik/hatalı (metin)"
    if kontrol_ayar["olu_bant_m"] > kontrol_ayar["ortalama_tolerans_m"]:
        return False, "kontrol.olu_bant_m, ortalama_tolerans_m değerini aşamaz (ortalama hiç tamamlanamaz)"
    if kontrol_ayar["ortalama_timeout_sn"] <= kontrol_ayar["ortalama_dogrulama_suresi_sn"]:
        return False, "kontrol.ortalama_timeout_sn, ortalama_dogrulama_suresi_sn değerinden büyük olmalı"
    gereken_adim = kontrol_ayar["ortalama_dogrulama_suresi_sn"] * ucus_ayar["hiz_komut_hz"]
    if kontrol_ayar["ortalama_maks_adim"] < gereken_adim:
        return False, ("kontrol.ortalama_maks_adim (" + str(kontrol_ayar["ortalama_maks_adim"])
                       + ") doğrulama süresi için gereken adımdan az (" + str(gereken_adim) + ")")
    return True, "KONTROL_AYARLARI_GECERLI"


# --------------------------------------------------------------------------
# Algı ve kontrol adımları
# --------------------------------------------------------------------------
def algi_adimi(baglanti, kamera_durumu, kamera_ayar, goruntu_ayar, mav_ayar):
    """Taze telemetri + taze kare + tespit. Veri eksikse (True, {"hazir": False, "neden": ...})."""
    ok, telem = b.telemetri_guncelle(baglanti, mav_ayar)
    if not ok:
        return True, {"hazir": False, "neden": "TELEMETRI: " + str(telem)}
    ok, kare = g.en_guncel_kare_al(kamera_durumu, kamera_ayar)
    if not ok:
        return True, {"hazir": False, "neden": "KAMERA: " + str(kare)}
    ok, tespit = g.hedef_tespit_et(kare["kare"], goruntu_ayar)
    if not ok:
        return False, "TESPIT_HATASI: " + str(tespit)
    return True, {"hazir": True, "neden": "", "telem": telem, "kare": kare["kare"], "kare_no": kare["kare_no"],
                  "tespit": tespit}


def hiz_hesapla(tespit, telem, kontrol_ayar, kamera_ayar):
    ok, hata = g.pikselden_ned_hataya(tespit["u"], tespit["v"], telem["irtifa_m"], telem["attitude"], kamera_ayar)
    if not ok:
        return False, "PIKSEL_NED_HATASI: " + str(hata)
    if hata["yatay_mesafe_m"] <= kontrol_ayar["olu_bant_m"]:
        vn = 0.0
        ve = 0.0
    else:
        vn = kontrol_ayar["kp_yatay"] * hata["hata_n_m"]
        ve = kontrol_ayar["kp_yatay"] * hata["hata_e_m"]
    # NED'de +z aşağı: irtifa hedefin üstündeyse vd > 0 (alçal)
    vd = kontrol_ayar["kp_dikey"] * (telem["irtifa_m"] - kontrol_ayar["ortalama_irtifasi_m"])
    return True, {"vn": vn, "ve": ve, "vd": vd, "yatay_hata_m": hata["yatay_mesafe_m"]}


def ortalama_dongusu(baglanti, kamera_durumu, kontrol_ayar, kamera_ayar, goruntu_ayar, ucus_ayar, mav_ayar):
    adim_suresi = 1.0 / ucus_ayar["hiz_komut_hz"]
    ondalik = kontrol_ayar["ondalik_hane"]
    baslangic = time.monotonic()
    hedef_zaman = baslangic
    onceki = None
    araliklar = []
    adim = 0
    tespit_sayisi = 0
    ret_sayisi = 0
    ucgen_ret_sayisi = 0
    kayip_baslangic = None
    tolerans_baslangic = None
    son_yatay = None
    debug_seviye = 0  # 0: yok, 1: sadece ret veya sadece kare, 2: kare + ucgen birlikte
    debug_ok = True
    basarili = False

    while time.monotonic() - baslangic < kontrol_ayar["ortalama_timeout_sn"]:
        if adim >= kontrol_ayar["ortalama_maks_adim"]:
            return False, "ORTALAMA_MAKS_ADIM_ASILDI"
        simdi = time.monotonic()
        if onceki is not None:
            araliklar.append(simdi - onceki)
        onceki = simdi

        ok, algi = algi_adimi(baglanti, kamera_durumu, kamera_ayar, goruntu_ayar, mav_ayar)
        if not ok:
            return False, str(algi)

        hiz = None
        neden = algi["neden"]
        if algi["hazir"]:
            tespit = algi["tespit"]
            ret_sayisi += len(tespit["reddedilenler"])
            kare_ucgen_sayisi = sum(1 for r in tespit["reddedilenler"] if r["neden"].startswith("UCGEN"))
            ucgen_ret_sayisi += kare_ucgen_sayisi

            yeni_seviye = 0
            if tespit["bulundu"] and kare_ucgen_sayisi > 0:
                yeni_seviye = 2
            elif tespit["bulundu"] or len(tespit["reddedilenler"]) > 0:
                yeni_seviye = 1
            if yeni_seviye > debug_seviye:
                ok, mesaj = g.debug_goruntu_kaydet(
                    algi["kare"], tespit, kontrol_ayar["debug_goruntu_dosyasi"], goruntu_ayar)
                debug_seviye = yeni_seviye
                debug_ok = ok
                print("[DEBUG] " + str(ok) + " | " + mesaj)

            if tespit["bulundu"]:
                ok, hiz = hiz_hesapla(tespit, algi["telem"], kontrol_ayar, kamera_ayar)
                if not ok:
                    return False, str(hiz)
            else:
                neden = "KARE_BULUNAMADI(reddedilen=" + str(len(tespit["reddedilenler"])) + ")"

        if hiz is not None:
            kayip_baslangic = None
            tespit_sayisi += 1
            son_yatay = hiz["yatay_hata_m"]
            vn, ve, vd = hiz["vn"], hiz["ve"], hiz["vd"]
            if son_yatay <= kontrol_ayar["ortalama_tolerans_m"]:
                if tolerans_baslangic is None:
                    tolerans_baslangic = simdi
                if simdi - tolerans_baslangic >= kontrol_ayar["ortalama_dogrulama_suresi_sn"]:
                    basarili = True
            else:
                tolerans_baslangic = None
        else:
            tolerans_baslangic = None
            if kayip_baslangic is None:
                kayip_baslangic = simdi
            if simdi - kayip_baslangic > kontrol_ayar["maks_kayip_suresi_sn"]:
                return False, "HEDEF_KAYBOLDU(" + neden + ")"
            vn, ve, vd = 0.0, 0.0, 0.0

        ok, uygulanan = b.hiz_komutu_gonder(baglanti, vn, ve, vd, ucus_ayar)
        if not ok:
            return False, "HIZ_KOMUTU_HATASI: " + str(uygulanan)

        if adim % kontrol_ayar["ilerleme_log_aralik_adim"] == 0:
            durum_metni = "HEDEF" if hiz is not None else "KAYIP(" + neden + ")"
            yatay_metni = "-" if son_yatay is None else str(round(son_yatay, ondalik))
            vn_u, ve_u, vd_u = uygulanan
            print("[ADIM " + str(adim) + "] " + durum_metni + " yatay_hata=" + yatay_metni
                  + " m vn=" + str(round(vn_u, ondalik)) + " ve=" + str(round(ve_u, ondalik))
                  + " vd=" + str(round(vd_u, ondalik)))
        adim += 1

        if basarili:
            break
        hedef_zaman += adim_suresi
        kalan = hedef_zaman - time.monotonic()
        if kalan > 0:
            time.sleep(kalan)
        else:
            hedef_zaman = time.monotonic()

    sure = time.monotonic() - baslangic
    if not basarili:
        return False, ("ORTALAMA_TIMEOUT(son_yatay_hata=" + str(son_yatay) + ", tespit=" + str(tespit_sayisi) + ")")
    if len(araliklar) == 0 or sum(araliklar) <= 0:
        return False, "HZ_OLCULEMEDI"
    ortalama_hz = len(araliklar) / sum(araliklar)
    if ortalama_hz < ucus_ayar["min_hiz_komut_hz"]:
        return False, ("HIZ_KOMUT_HZ_YETERSIZ: ortalama=" + str(ortalama_hz) + " Hz < min="
                       + str(ucus_ayar["min_hiz_komut_hz"]) + " Hz")
    if debug_seviye == 0 or not debug_ok:
        return False, "DEBUG_GORUNTUSU_KAYDEDILEMEDI (görev çıktısı doğrulanamadı)"
    return True, {"ortalama_hz": ortalama_hz, "son_yatay_hata_m": son_yatay, "tespit_sayisi": tespit_sayisi,
                  "reddedilen_aday_gozlemi": ret_sayisi, "ucgen_ret_gozlemi": ucgen_ret_sayisi,
                  "sure_sn": sure, "adim": adim}


# --------------------------------------------------------------------------
# Görev akışı
# --------------------------------------------------------------------------
def gorev_adimlari(baglanti, kamera_durumu, mav, ucus, kamera, goruntu, kontrol, durum):
    durum["ucus_basladi"] = True

    ok, mesaj = b.kalkis_yap(baglanti, kontrol["ortalama_irtifasi_m"], ucus, mav)
    print("[KALKIS] " + str(ok) + " | " + str(mesaj))
    if not ok:
        return False

    ok, mesaj = b.gimbal_egim_ayarla(baglanti, kontrol["gimbal_pitch_deg"], mav)
    print("[GIMBAL] " + str(ok) + " | " + str(mesaj))
    if not ok:
        return False
    time.sleep(kontrol["gimbal_yerlesme_suresi_sn"])

    ok, sonuc = ortalama_dongusu(baglanti, kamera_durumu, kontrol, kamera, goruntu, ucus, mav)
    if not ok:
        print("[ORTALAMA] False | " + str(sonuc))
        return False
    ondalik = kontrol["ondalik_hane"]
    print("[ORTALAMA] True | ORTALAMA TAMAMLANDI")
    print("  Ortalama komut Hz        : " + str(round(sonuc["ortalama_hz"], ondalik)))
    print("  Son yatay hata (m)       : " + str(round(sonuc["son_yatay_hata_m"], ondalik)))
    print("  Tespit sayısı (adım)     : " + str(sonuc["tespit_sayisi"]))
    print("  Reddedilen aday gözlemi  : " + str(sonuc["reddedilen_aday_gozlemi"])
          + " (üçgen: " + str(sonuc["ucgen_ret_gozlemi"]) + ")")
    print("  Süre (sn) / adım         : " + str(round(sonuc["sure_sn"], ondalik)) + " / " + str(sonuc["adim"]))

    ok, sonuc = b.hiz_komutu_sureli_uygula(baglanti, 0.0, 0.0, 0.0, kontrol["kisa_durma_sure_sn"], ucus, mav)
    print("[DURMA] " + str(ok) + " | " + str(sonuc))
    if not ok:
        return False

    ok, mesaj = b.guvenli_rtl(baglanti, ucus, mav)
    print("[RTL] " + str(ok) + " | " + str(mesaj))
    if not ok:
        return False
    durum["rtl_tamam"] = True
    return True


def gorev_calistir(mav, ucus, kamera, goruntu, kontrol):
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

    durum = {"ucus_basladi": False, "rtl_tamam": False}
    sonuc = False
    try:
        sonuc = gorev_adimlari(baglanti, kamera_durumu, mav, ucus, kamera, goruntu, kontrol, durum)
    except KeyboardInterrupt:
        print("[UYARI] Ctrl+C: güvenli RTL'ye geçiliyor")
        sonuc = False
    except Exception as hata:
        print("[HATA] Beklenmeyen istisna: " + str(hata))
        sonuc = False
    finally:
        if durum["ucus_basladi"] and not durum["rtl_tamam"]:
            rtl_ok, rtl_mesaj = b.guvenli_rtl(baglanti, ucus, mav)
            print("[ACIL RTL] " + str(rtl_ok) + " | " + str(rtl_mesaj))
            if not rtl_ok:
                print("[KRITIK] Acil RTL doğrulanamadı! Manuel müdahale gerekebilir.")
            sonuc = False
        kamera_ok, kamera_mesaj = g.kamera_kapat(kamera_durumu)
        print("[KAMERA KAPAT] " + str(kamera_ok) + " | " + kamera_mesaj)
        kapat_ok, kapat_mesaj = b.baglanti_kapat(baglanti)
        print("[KAPAT] " + str(kapat_ok) + " | " + kapat_mesaj)
        if not (kamera_ok and kapat_ok):
            sonuc = False
    return sonuc


def main():
    ayristirici = argparse.ArgumentParser(description="Aşama 2B: kırmızı kareye hız komutuyla ortalama")
    ayristirici.add_argument(
        "--ayar", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "ayarlar.json"))
    argumanlar = ayristirici.parse_args()

    ok, veri = ayar_oku(argumanlar.ayar)
    if not ok:
        print("[HATA] " + str(veri))
        return False
    mav, ucus, kamera, goruntu, kontrol = (veri["mavlink"], veri["ucus"], veri["kamera"],
                                           veri["goruntu"], veri["kontrol"])

    ok, mesaj = b.ayar_dogrula(mav, ucus)
    if not ok:
        print("[HATA] " + mesaj)
        return False
    ok, mesaj = g.goruntu_ayar_dogrula(kamera, goruntu)
    if not ok:
        print("[HATA] " + mesaj)
        return False
    ok, mesaj = kontrol_ayar_dogrula(kontrol, ucus)
    if not ok:
        print("[HATA] " + mesaj)
        return False

    sonuc = gorev_calistir(mav, ucus, kamera, goruntu, kontrol)
    print("GÖREV SONUCU: " + ("BAŞARILI" if sonuc else "BAŞARISIZ"))
    return sonuc


if __name__ == "__main__":
    sys.exit(int(not main()))

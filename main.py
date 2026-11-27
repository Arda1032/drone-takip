# -*- coding: utf-8 -*-
"""
main.py - Aşama 4: tam otonom görev.
Akış: bağlan -> kamera -> kalkış -> gimbal -> durum makinesi (TAKIP / KAYIP_KURTARMA / SON_ORTALAMA / INIS)
      -> platforma kontrollü iniş (LAND) + disarm doğrulaması.
Kontrollü iniş doğrulanmadan görev biterse (hata / istisna / Ctrl+C) finally içinde guvenli_rtl() çağrılır.
Kullanım: python3 main.py [--ayar ayarlar.json]
"""

import argparse
import json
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
    for bolum in ("mavlink", "ucus", "kamera", "goruntu", "takip", "inis_gorevi"):
        if not isinstance(veri.get(bolum), dict):
            return False, "ayarlar.json'da eksik bölüm: " + bolum
    return True, veri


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
def gorev_dongusu(baglanti, kamera_durumu, takip_ayar, inis_ayar, kamera_ayar, goruntu_ayar, ucus_ayar, mav_ayar):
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
                else:
                    kayip_test_bitti = True
                    print("[KAYIP-TEST] bitti, tespit serbest")

            if tespit_var:
                ok, hata = g.pikselden_ned_hataya(tespit["u"], tespit["v"], irtifa, telem["attitude"], kamera_ayar)
                if not ok:
                    return False, "PIKSEL_NED_HATASI: " + str(hata)
                olcum = (telem["ned"]["x"] + hata["hata_n_m"], telem["ned"]["y"] + hata["hata_e_m"])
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

        ok, uygulanan = b.hiz_komutu_gonder(baglanti, vn, ve, vd, ucus_ayar)
        if not ok:
            return False, "HIZ_KOMUTU_HATASI: " + str(uygulanan)

        if dmr is not None and dmr["rtl_gerekli"]:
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
    return True, {"ortalama_hz": ortalama_hz, "gecmis": dm["gecmis"], "tespit_sayisi": tespit_sayisi,
                  "ucgen_ret_gozlemi": ucgen_ret_sayisi, "min_irtifa_m": min_irtifa, "sure_sn": sure,
                  "adim": adim, "alcak_ort_hata_m": alcak_toplam / alcak_adet, "alcak_maks_hata_m": alcak_maks}


# --------------------------------------------------------------------------
# Görev akışı
# --------------------------------------------------------------------------
def gorev_adimlari(baglanti, kamera_durumu, mav, ucus, kamera, goruntu, takip_ayar, inis_ayar, durum):
    durum["ucus_basladi"] = True

    ok, mesaj = b.kalkis_yap(baglanti, takip_ayar["baslangic_irtifasi_m"], ucus, mav)
    print("[KALKIS] " + str(ok) + " | " + str(mesaj))
    if not ok:
        return False

    ok, mesaj = b.gimbal_egim_ayarla(baglanti, takip_ayar["gimbal_pitch_deg"], mav)
    print("[GIMBAL] " + str(ok) + " | " + str(mesaj))
    if not ok:
        return False
    time.sleep(takip_ayar["gimbal_yerlesme_suresi_sn"])

    ok, sonuc = gorev_dongusu(baglanti, kamera_durumu, takip_ayar, inis_ayar, kamera, goruntu, ucus, mav)
    if not ok:
        print("[GOREV] False | " + str(sonuc))
        return False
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
    print("  Son iniş NED (x, y)        : (" + str(round(sonuc["son_ned"]["x"], ondalik)) + ", "
          + str(round(sonuc["son_ned"]["y"], ondalik)) + ") m")
    print("  Son irtifa                 : " + str(round(sonuc["son_irtifa_m"], ondalik)) + " m")
    print("  İniş süresi                : " + str(round(sonuc["inis_sure_sn"], ondalik)) + " sn")
    durum["gorev_yere_indi"] = True
    return True


def gorev_calistir(mav, ucus, kamera, goruntu, takip_ayar, inis_ayar):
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

    durum = {"ucus_basladi": False, "gorev_yere_indi": False}
    sonuc = False
    try:
        sonuc = gorev_adimlari(baglanti, kamera_durumu, mav, ucus, kamera, goruntu, takip_ayar, inis_ayar, durum)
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
        kamera_ok, kamera_mesaj = g.kamera_kapat(kamera_durumu)
        print("[KAMERA KAPAT] " + str(kamera_ok) + " | " + kamera_mesaj)
        kapat_ok, kapat_mesaj = b.baglanti_kapat(baglanti)
        print("[KAPAT] " + str(kapat_ok) + " | " + kapat_mesaj)
        if not (kamera_ok and kapat_ok):
            sonuc = False
    return sonuc


def main():
    ayristirici = argparse.ArgumentParser(description="Aşama 4: tam otonom takip, durum makinesi ve platforma iniş")
    ayristirici.add_argument(
        "--ayar", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "ayarlar.json"))
    argumanlar = ayristirici.parse_args()

    ok, veri = ayar_oku(argumanlar.ayar)
    if not ok:
        print("[HATA] " + str(veri))
        return False
    mav, ucus, kamera, goruntu, takip_ayar, inis_ayar = (
        veri["mavlink"], veri["ucus"], veri["kamera"], veri["goruntu"], veri["takip"], veri["inis_gorevi"])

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

    sonuc = gorev_calistir(mav, ucus, kamera, goruntu, takip_ayar, inis_ayar)
    print("GÖREV SONUCU: " + ("BAŞARILI" if sonuc else "BAŞARISIZ"))
    return sonuc


if __name__ == "__main__":
    sys.exit(int(not main()))

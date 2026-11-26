# -*- coding: utf-8 -*-
"""
main.py - Aşama 3: hareketli kırmızı kareyi 15 m'den yakala, feedforward + huni kontrolle 3 m'ye alçal ve takip et.
Akış: bağlan -> kamera -> kalkış -> gimbal -> takip döngüsü -> kısa durma -> güvenli RTL.
Herhangi bir adım False / istisna / Ctrl+C olursa finally içinde havadaysa guvenli_rtl() çağrılır.
(Yere iniş ve hedef-kaybı tarama modu Aşama 4'tedir.)
Kullanım: python3 main.py [--ayar ayarlar.json]
"""

import argparse
import json
import os
import sys
import time

import baglanti as b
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
    for bolum in ("mavlink", "ucus", "kamera", "goruntu", "takip"):
        if not isinstance(veri.get(bolum), dict):
            return False, "ayarlar.json'da eksik bölüm: " + bolum
    return True, veri


# --------------------------------------------------------------------------
# Algı adımı
# --------------------------------------------------------------------------
def algi_adimi(baglanti, kamera_durumu, kamera_ayar, goruntu_ayar, mav_ayar):
    """Taze telemetri + taze kare + irtifa-uyarlamalı tespit. Veri eksikse (True, {"hazir": False, ...})."""
    ok, telem = b.telemetri_guncelle(baglanti, mav_ayar)
    if not ok:
        return True, {"hazir": False, "neden": "TELEMETRI: " + str(telem)}
    ok, kare = g.en_guncel_kare_al(kamera_durumu, kamera_ayar)
    if not ok:
        return True, {"hazir": False, "neden": "KAMERA: " + str(kare)}
    ok, tespit = g.hedef_tespit_et(kare["kare"], goruntu_ayar, telem["irtifa_m"], kamera_ayar)
    if not ok:
        return False, "TESPIT_HATASI: " + str(tespit)
    return True, {"hazir": True, "neden": "", "telem": telem, "kare": kare["kare"], "kare_no": kare["kare_no"],
                  "kare_zaman": kare["zaman"], "tespit": tespit}


# --------------------------------------------------------------------------
# Takip döngüsü
# --------------------------------------------------------------------------
def takip_dongusu(baglanti, kamera_durumu, takip_ayar, kamera_ayar, goruntu_ayar, ucus_ayar, mav_ayar):
    adim_suresi = 1.0 / ucus_ayar["hiz_komut_hz"]
    ondalik = takip_ayar["ondalik_hane"]
    esik_irtifa = takip_ayar["takip_irtifasi_m"] + takip_ayar["irtifa_bant_m"]
    baslangic = time.monotonic()
    hedef_zaman = baslangic
    onceki = None
    araliklar = []
    adim = 0
    tespit_sayisi = 0
    ucgen_ret_sayisi = 0
    kayip_baslangic = None
    dogrulama_baslangic = None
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
    basarili = False

    ok, kestirici = t.kestirici_olustur()
    if not ok:
        return False, "KESTIRICI_OLUSTURULAMADI: " + str(kestirici)

    while time.monotonic() - baslangic < takip_ayar["takip_timeout_sn"]:
        if adim >= takip_ayar["takip_maks_adim"]:
            return False, "TAKIP_MAKS_ADIM_ASILDI"
        simdi = time.monotonic()
        if onceki is not None:
            araliklar.append(simdi - onceki)
        onceki = simdi

        ok, algi = algi_adimi(baglanti, kamera_durumu, kamera_ayar, goruntu_ayar, mav_ayar)
        if not ok:
            return False, str(algi)

        komut = None
        alcakta = False
        irtifa = None
        neden = algi["neden"]
        if algi["hazir"]:
            tespit = algi["tespit"]
            telem = algi["telem"]
            irtifa = telem["irtifa_m"]
            alcakta = irtifa <= esik_irtifa
            if min_irtifa is None or irtifa < min_irtifa:
                min_irtifa = irtifa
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

            if tespit["bulundu"]:
                ok, hata = g.pikselden_ned_hataya(tespit["u"], tespit["v"], irtifa, telem["attitude"], kamera_ayar)
                if not ok:
                    return False, "PIKSEL_NED_HATASI: " + str(hata)
                if algi["kare_no"] != son_kare_no:
                    olcum_n = telem["ned"]["x"] + hata["hata_n_m"]
                    olcum_e = telem["ned"]["y"] + hata["hata_e_m"]
                    ok, kestirim = t.kestirici_guncelle(kestirici, olcum_n, olcum_e, algi["kare_zaman"], takip_ayar)
                    if not ok:
                        return False, "KESTIRICI_HATASI: " + str(kestirim)
                    son_kestirim = kestirim
                    son_kare_no = algi["kare_no"]
                ok, komut = t.takip_hizi_hesapla(hata, son_kestirim, telem, takip_ayar)
                if not ok:
                    return False, "TAKIP_HIZI_HATASI: " + str(komut)
            else:
                neden = "KARE_BULUNAMADI(reddedilen=" + str(len(tespit["reddedilenler"])) + ")"

        if komut is not None:
            kayip_baslangic = None
            tespit_sayisi += 1
            vn, ve, vd = komut["vn"], komut["ve"], komut["vd"]
            if alcakta:
                alcak_toplam += komut["yatay_hata_m"]
                alcak_adet += 1
                alcak_maks = max(alcak_maks, komut["yatay_hata_m"])
            if alcakta and komut["yatay_hata_m"] <= takip_ayar["takip_yatay_tolerans_m"]:
                if dogrulama_baslangic is None:
                    dogrulama_baslangic = simdi
                if simdi - dogrulama_baslangic >= takip_ayar["takip_dogrulama_suresi_sn"]:
                    basarili = True
            else:
                dogrulama_baslangic = None
        else:
            dogrulama_baslangic = None
            if kayip_baslangic is None:
                kayip_baslangic = simdi
            if simdi - kayip_baslangic > takip_ayar["maks_kayip_suresi_sn"]:
                return False, "HEDEF_KAYBOLDU(" + neden + ")"
            vn, ve, vd = 0.0, 0.0, 0.0

        ok, uygulanan = b.hiz_komutu_gonder(baglanti, vn, ve, vd, ucus_ayar)
        if not ok:
            return False, "HIZ_KOMUTU_HATASI: " + str(uygulanan)

        if adim % takip_ayar["ilerleme_log_aralik_adim"] == 0:
            vn_u, ve_u, vd_u = uygulanan
            if komut is not None:
                durum_metni = ("HEDEF h=" + str(round(irtifa, ondalik))
                               + " yatay_hata=" + str(round(komut["yatay_hata_m"], ondalik))
                               + (" ALCALIYOR" if komut["alcaliyor"] else " ALCALMA_YOK")
                               + " hedef_hiz=" + str(round(son_kestirim["hedef_hiz_mps"], ondalik))
                               + (" FF" if son_kestirim["ff_hazir"] else " FF_YOK"))
            else:
                durum_metni = "KAYIP(" + neden + ")"
            print("[ADIM " + str(adim) + "] " + durum_metni + " vn=" + str(round(vn_u, ondalik))
                  + " ve=" + str(round(ve_u, ondalik)) + " vd=" + str(round(vd_u, ondalik)))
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
        return False, ("TAKIP_TIMEOUT(min_irtifa=" + str(min_irtifa) + ", tespit=" + str(tespit_sayisi) + ")")
    if len(araliklar) == 0 or sum(araliklar) <= 0:
        return False, "HZ_OLCULEMEDI"
    ortalama_hz = len(araliklar) / sum(araliklar)
    if ortalama_hz < ucus_ayar["min_hiz_komut_hz"]:
        return False, ("HIZ_KOMUT_HZ_YETERSIZ: ortalama=" + str(ortalama_hz) + " Hz < min="
                       + str(ucus_ayar["min_hiz_komut_hz"]) + " Hz")
    if not (yuksek_kare_kaydedildi and alcak_kaydedildi and debug_ok):
        return False, "DEBUG_GORUNTUSU_KAYDEDILEMEDI (görev çıktısı doğrulanamadı)"
    if alcak_adet == 0 or son_kestirim is None:
        return False, "ALCAK_IRTIFA_METRIGI_YOK"
    return True, {"ortalama_hz": ortalama_hz, "alcak_ort_hata_m": alcak_toplam / alcak_adet,
                  "alcak_maks_hata_m": alcak_maks, "son_hedef_hizi_mps": son_kestirim["hedef_hiz_mps"],
                  "tespit_sayisi": tespit_sayisi, "ucgen_ret_gozlemi": ucgen_ret_sayisi,
                  "min_irtifa_m": min_irtifa, "sure_sn": sure, "adim": adim}


# --------------------------------------------------------------------------
# Görev akışı
# --------------------------------------------------------------------------
def gorev_adimlari(baglanti, kamera_durumu, mav, ucus, kamera, goruntu, takip_ayar, durum):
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

    ok, sonuc = takip_dongusu(baglanti, kamera_durumu, takip_ayar, kamera, goruntu, ucus, mav)
    if not ok:
        print("[TAKIP] False | " + str(sonuc))
        return False
    ondalik = takip_ayar["ondalik_hane"]
    print("[TAKIP] True | TAKIP DOGRULANDI")
    print("  Ortalama komut Hz          : " + str(round(sonuc["ortalama_hz"], ondalik)))
    print("  Alçakta ort/maks yatay hata: " + str(round(sonuc["alcak_ort_hata_m"], ondalik)) + " / "
          + str(round(sonuc["alcak_maks_hata_m"], ondalik)) + " m")
    print("  Son kestirilen hedef hızı  : " + str(round(sonuc["son_hedef_hizi_mps"], ondalik)) + " m/s")
    print("  Tespit adımı               : " + str(sonuc["tespit_sayisi"]))
    print("  Reddedilen üçgen gözlemi   : " + str(sonuc["ucgen_ret_gozlemi"]))
    print("  Minimum irtifa             : " + str(round(sonuc["min_irtifa_m"], ondalik)) + " m")
    print("  Süre (sn) / adım           : " + str(round(sonuc["sure_sn"], ondalik)) + " / " + str(sonuc["adim"]))

    ok, sonuc = b.hiz_komutu_sureli_uygula(baglanti, 0.0, 0.0, 0.0, takip_ayar["kisa_durma_sure_sn"], ucus, mav)
    print("[DURMA] " + str(ok) + " | " + str(sonuc))
    if not ok:
        return False

    ok, mesaj = b.guvenli_rtl(baglanti, ucus, mav)
    print("[RTL] " + str(ok) + " | " + str(mesaj))
    if not ok:
        return False
    durum["rtl_tamam"] = True
    return True


def gorev_calistir(mav, ucus, kamera, goruntu, takip_ayar):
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
        sonuc = gorev_adimlari(baglanti, kamera_durumu, mav, ucus, kamera, goruntu, takip_ayar, durum)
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
    ayristirici = argparse.ArgumentParser(description="Aşama 3: hareketli hedef takibi ve kademeli alçalma")
    ayristirici.add_argument(
        "--ayar", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "ayarlar.json"))
    argumanlar = ayristirici.parse_args()

    ok, veri = ayar_oku(argumanlar.ayar)
    if not ok:
        print("[HATA] " + str(veri))
        return False
    mav, ucus, kamera, goruntu, takip_ayar = (veri["mavlink"], veri["ucus"], veri["kamera"],
                                              veri["goruntu"], veri["takip"])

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

    sonuc = gorev_calistir(mav, ucus, kamera, goruntu, takip_ayar)
    print("GÖREV SONUCU: " + ("BAŞARILI" if sonuc else "BAŞARISIZ"))
    return sonuc


if __name__ == "__main__":
    sys.exit(int(not main()))

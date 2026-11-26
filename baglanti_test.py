# -*- coding: utf-8 -*-
"""
baglanti_test.py - baglanti.py için bağımsız doğrulama.
Akış: bağlan -> kalkış -> gimbal -> kısa yatay hız + durma -> güvenli RTL.
Herhangi bir adım False dönerse / istisna / Ctrl+C olursa finally içinde guvenli_rtl() çağrılır.
Kullanım: python3 baglanti_test.py [--ayar ayarlar.json]
"""

import argparse
import json
import os
import sys

import baglanti as b


def ayar_oku(yol):
    if not os.path.isfile(yol):
        return False, "Ayar dosyası bulunamadı: " + yol
    try:
        with open(yol, "r", encoding="utf-8") as dosya:
            veri = json.load(dosya)
    except (OSError, ValueError) as hata:
        return False, "Ayar dosyası okunamadı/bozuk: " + str(hata)
    for bolum in ("mavlink", "ucus"):
        if not isinstance(veri.get(bolum), dict):
            return False, "ayarlar.json'da eksik bölüm: " + bolum
    return True, veri


def test_ayar_dogrula(ucus):
    pozitif = ["test_hiz_sure_sn", "test_durma_sure_sn"]
    serbest = ["test_gimbal_pitch_deg", "test_vn_mps", "test_ve_mps", "test_vd_mps"]
    for ad in pozitif:
        if not (ad in ucus and b.sayi_mi(ucus[ad]) and ucus[ad] > 0):
            return False, "ucus." + ad + " eksik/hatalı (pozitif sayı bekleniyor)"
    for ad in serbest:
        if not (ad in ucus and b.sayi_mi(ucus[ad])):
            return False, "ucus." + ad + " eksik/hatalı (sayı bekleniyor)"
    return True, "TEST_AYARLARI_GECERLI"


def adimlari_calistir(baglanti, mav, ucus, durum):
    durum["ucus_basladi"] = True

    ok, mesaj = b.kalkis_yap(baglanti, ucus["kalkis_irtifasi_m"], ucus, mav)
    print("[KALKIS] " + str(ok) + " | " + str(mesaj))
    if not ok:
        return False

    ok, mesaj = b.gimbal_egim_ayarla(baglanti, ucus["test_gimbal_pitch_deg"], mav)
    print("[GIMBAL] " + str(ok) + " | " + str(mesaj))
    if not ok:
        return False

    ok, sonuc = b.hiz_komutu_sureli_uygula(
        baglanti, ucus["test_vn_mps"], ucus["test_ve_mps"], ucus["test_vd_mps"],
        ucus["test_hiz_sure_sn"], ucus, mav)
    print("[HIZ] " + str(ok) + " | " + str(sonuc))
    if not ok:
        return False

    ok, sonuc = b.hiz_komutu_sureli_uygula(
        baglanti, 0.0, 0.0, 0.0, ucus["test_durma_sure_sn"], ucus, mav)
    print("[DURMA] " + str(ok) + " | " + str(sonuc))
    if not ok:
        return False

    ok, mesaj = b.guvenli_rtl(baglanti, ucus, mav)
    print("[RTL] " + str(ok) + " | " + str(mesaj))
    if not ok:
        return False
    durum["rtl_tamam"] = True
    return True


def test_calistir(mav, ucus):
    ok, baglanti = b.mavlink_baglan(mav)
    if not ok:
        print("[HATA] Bağlantı kurulamadı: " + str(baglanti))
        return False
    print("[BAGLANTI] True | iki istemci heartbeat ve taze telemetri ile doğrulandı")

    durum = {"ucus_basladi": False, "rtl_tamam": False}
    sonuc = False
    try:
        sonuc = adimlari_calistir(baglanti, mav, ucus, durum)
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
        kapat_ok, kapat_mesaj = b.baglanti_kapat(baglanti)
        print("[KAPAT] " + str(kapat_ok) + " | " + str(kapat_mesaj))
        if not kapat_ok:
            sonuc = False
    return sonuc


def main():
    ayristirici = argparse.ArgumentParser(description="Aşama 2A bağlantı testi")
    ayristirici.add_argument(
        "--ayar", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "ayarlar.json"))
    argumanlar = ayristirici.parse_args()

    ok, veri = ayar_oku(argumanlar.ayar)
    if not ok:
        print("[HATA] " + str(veri))
        return False
    mav, ucus = veri["mavlink"], veri["ucus"]

    ok, mesaj = b.ayar_dogrula(mav, ucus)
    if not ok:
        print("[HATA] " + mesaj)
        return False
    ok, mesaj = test_ayar_dogrula(ucus)
    if not ok:
        print("[HATA] " + mesaj)
        return False

    sonuc = test_calistir(mav, ucus)
    print("TEST SONUCU: " + ("BAŞARILI" if sonuc else "BAŞARISIZ"))
    return sonuc


if __name__ == "__main__":
    sys.exit(int(not main()))

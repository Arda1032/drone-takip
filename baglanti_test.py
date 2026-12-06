# -*- coding: utf-8 -*-
"""
baglanti_test.py - baglanti.py için bağımsız doğrulama.
Akış: bağlan -> kalkış -> gimbal -> kısa yatay hız + durma -> güvenli RTL.
Kullanım: python3 baglanti_test.py
"""

import sys

import baglanti as b
from main import ayarlari_getir

# Test senaryosuna özel sabitler
TEST_KALKIS_IRTIFASI_M = 5.0
TEST_GIMBAL_PITCH_DEG = -90.0
TEST_VN_MPS = 1.0
TEST_VE_MPS = 0.0
TEST_VD_MPS = 0.0
TEST_HIZ_SURE_SN = 2.0
TEST_DURMA_SURE_SN = 2.0


def adimlari_calistir(baglanti, mav, ucus, durum):
    durum["ucus_basladi"] = True

    ok, mesaj = b.kalkis_yap(baglanti, TEST_KALKIS_IRTIFASI_M, ucus, mav)
    print("[KALKIS] " + str(ok) + " | " + str(mesaj))
    if not ok:
        return False

    ok, mesaj = b.gimbal_egim_ayarla(baglanti, TEST_GIMBAL_PITCH_DEG, mav)
    print("[GIMBAL] " + str(ok) + " | " + str(mesaj))
    if not ok:
        return False

    ok, sonuc = b.hiz_komutu_sureli_uygula(
        baglanti, TEST_VN_MPS, TEST_VE_MPS, TEST_VD_MPS, TEST_HIZ_SURE_SN, ucus, mav)
    print("[HIZ] " + str(ok) + " | " + str(sonuc))
    if not ok:
        return False

    ok, sonuc = b.hiz_komutu_sureli_uygula(
        baglanti, 0.0, 0.0, 0.0, TEST_DURMA_SURE_SN, ucus, mav)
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
    veri = ayarlari_getir()
    mav, ucus = veri["mavlink"], veri["ucus"]
    ok, mesaj = b.ayar_dogrula(mav, ucus)
    if not ok:
        print("[HATA] " + mesaj)
        return False
    sonuc = test_calistir(mav, ucus)
    print("TEST SONUCU: " + ("BAŞARILI" if sonuc else "BAŞARISIZ"))
    return sonuc


if __name__ == "__main__":
    sys.exit(int(not main()))
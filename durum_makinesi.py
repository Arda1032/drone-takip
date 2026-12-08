# -*- coding: utf-8 -*-
"""
durum_makinesi.py - TARAMA / TAKIP / KAYIP_KURTARMA / SON_ORTALAMA / INIS durum yönetimi,
çift kriterli platform durma tespiti, MERKEZ_SABIT_KARE sayacı ve LAND + disarm doğrulaması.
Tüm yatay komutlar MAV_FRAME_BODY_NED (ileri, sag) ekseninde üretilir.
"""

import math
import time

import baglanti as b
import takip as t

_ONDALIK = 3


def _bos_pid_ozet():
    return {
        "x_p": 0.0, "x_i": 0.0, "x_d": 0.0, "x_cikis": 0.0,
        "y_p": 0.0, "y_i": 0.0, "y_d": 0.0, "y_cikis": 0.0,
        "ff_ileri": 0.0, "ff_sag": 0.0,
    }


def inis_ayar_dogrula(inis_ayar, takip_ayar, ucus_ayar):
    kontroller = [
        (inis_ayar["takip_kacirma_tolerans_sn"] > 0, "takip_kacirma_tolerans_sn > 0 olmalı"),
        (b.tam_sayi_mi(inis_ayar.get("yeniden_yakalama_adim")) and inis_ayar["yeniden_yakalama_adim"] > 0,
         "yeniden_yakalama_adim pozitif tam sayı olmalı"),
        (inis_ayar["son_yaklasma_irtifasi_m"] + takip_ayar["irtifa_ust_bant_m"] < takip_ayar["takip_irtifasi_m"],
         "son_yaklasma_irtifasi_m + takip.irtifa_ust_bant_m < takip.takip_irtifasi_m olmalı"),
        (inis_ayar["arama_maks_irtifa_m"] >= takip_ayar["takip_irtifasi_m"],
         "arama_maks_irtifa_m >= takip.takip_irtifasi_m olmalı"),
        (0.0 < inis_ayar["tahmini_takip_suresi_sn"] < inis_ayar["arama_timeout_sn"],
         "0 < tahmini_takip_suresi_sn < arama_timeout_sn olmalı"),
        (0.0 < inis_ayar["arama_yukselme_hizi_mps"] <= ucus_ayar["maks_yukselme_hizi_mps"],
         "arama_yukselme_hizi_mps, maks_yukselme_hizi_mps değerini aşamaz"),
        (0.0 < inis_ayar["durma_hiz_esigi_mps"] < inis_ayar["durma_bozulma_hiz_mps"],
         "durma_hiz_esigi_mps < durma_bozulma_hiz_mps olmalı (histerezis)"),
        (0.0 < inis_ayar["durma_konum_yaricap_m"] < inis_ayar["durma_bozulma_mesafesi_m"],
         "durma_konum_yaricap_m < durma_bozulma_mesafesi_m olmalı (histerezis)"),
    ]
    for kosul, mesaj in kontroller:
        if not kosul:
            return False, "inis_gorevi tutarsız: " + mesaj
    return True, "INIS_AYARLARI_GECERLI"


def tarama_noktalari_uret(tarama_ayar, kamera_ayar):
    """Yatay FOV, çözünürlük oranı, tarama irtifası ve örtüşmeden zikzak (lawnmower) noktaları üretir."""
    ortusme = tarama_ayar["ortusme_orani"]
    if not (0.0 <= ortusme < 1.0):
        return False, "tarama.ortusme_orani [0, 1) aralığında olmalı"
    if not (0.0 < kamera_ayar["fov_yatay_deg"] < 180.0):
        return False, "kamera.fov_yatay_deg (0, 180) aralığında olmalı"
    genislik = kamera_ayar["genislik_px"]
    yukseklik = kamera_ayar["yukseklik_px"]
    if genislik <= 0 or yukseklik <= 0:
        return False, "kamera çözünürlüğü pozitif olmalı"

    irtifa = tarama_ayar["irtifa_m"]
    yer_yatay_m = 2.0 * irtifa * math.tan(math.radians(kamera_ayar["fov_yatay_deg"]) / 2.0)
    yer_dikey_m = yer_yatay_m * (yukseklik / genislik)
    yer_genisligi_m = min(yer_yatay_m, yer_dikey_m)
    serit_araligi_m = yer_genisligi_m * (1.0 - ortusme)

    alan_kuzey = tarama_ayar["alan_kuzey_m"]
    alan_dogu = tarama_ayar["alan_dogu_m"]
    merkez_n, merkez_e = tarama_ayar["merkez_ned"]
    if alan_kuzey <= yer_genisligi_m:
        serit_sayisi = 1
    else:
        serit_sayisi = 1 + math.ceil((alan_kuzey - yer_genisligi_m) / serit_araligi_m)

    e_min = merkez_e - alan_dogu / 2.0
    e_max = merkez_e + alan_dogu / 2.0
    ilk_n = merkez_n + ((serit_sayisi - 1) * serit_araligi_m) / 2.0

    noktalar = []
    for i in range(serit_sayisi):
        n = round(ilk_n - i * serit_araligi_m, _ONDALIK)
        if i % 2 == 0:
            noktalar.append([n, round(e_min, _ONDALIK)])
            noktalar.append([n, round(e_max, _ONDALIK)])
        else:
            noktalar.append([n, round(e_max, _ONDALIK)])
            noktalar.append([n, round(e_min, _ONDALIK)])

    return True, {
        "yer_yatay_m": yer_yatay_m,
        "yer_dikey_m": yer_dikey_m,
        "yer_genisligi_m": yer_genisligi_m,
        "serit_araligi_m": serit_araligi_m,
        "serit_sayisi": serit_sayisi,
        "noktalar_ned": noktalar,
    }


def tarama_ayar_dogrula(tarama_ayar, takip_ayar, ucus_ayar):
    kontroller = [
        (0.0 <= tarama_ayar["ortusme_orani"] < 1.0, "ortusme_orani [0, 1) aralığında olmalı"),
        (tarama_ayar["alan_kuzey_m"] > 0 and tarama_ayar["alan_dogu_m"] > 0, "tarama alanı pozitif olmalı"),
        (0.0 < tarama_ayar["hiz_mps"] <= ucus_ayar["maks_yatay_hiz_mps"],
         "tarama.hiz_mps, maks_yatay_hiz_mps değerini aşamaz"),
        (tarama_ayar["irtifa_m"] > takip_ayar["takip_irtifasi_m"] + takip_ayar["irtifa_ust_bant_m"],
         "tarama.irtifa_m > takip_irtifasi_m + irtifa_ust_bant_m olmalı"),
        (b.tam_sayi_mi(tarama_ayar.get("tespit_onay_adim")) and tarama_ayar["tespit_onay_adim"] > 0,
         "tespit_onay_adim pozitif tam sayı olmalı"),
        (b.tam_sayi_mi(tarama_ayar.get("tetik_wp_indeksi")) and tarama_ayar["tetik_wp_indeksi"] >= 0,
         "tetik_wp_indeksi negatif olmayan tam sayı olmalı"),
    ]
    for kosul, mesaj in kontroller:
        if not kosul:
            return False, "tarama tutarsız: " + mesaj
    return True, "TARAMA_AYARLARI_GECERLI"


def _hiz_sinirla(vx, vy, ucus_ayar):
    if ucus_ayar is not None and b.sayi_mi(ucus_ayar.get("maks_yatay_hiz_mps")):
        maks_hiz = ucus_ayar["maks_yatay_hiz_mps"]
        hiz = math.hypot(vx, vy)
        if hiz > maks_hiz and hiz > 0.0:
            oran = maks_hiz / hiz
            return vx * oran, vy * oran
    return vx, vy


def durum_olustur(tarama_ayar, takip_ayar):
    ok, pid_cifti = t.pid_cifti_olustur(takip_ayar)
    if not ok:
        return False, pid_cifti
    return True, {
        "durum": "TARAMA" if tarama_ayar["aktif"] else "TAKIP", "gecmis": [],
        "wp_indeks": 0, "tarama_tespit_sayaci": 0, "tetik_gonderildi": False,
        "cipa_n": None, "cipa_e": None, "cipa_t": None,
        "kayip_baslangic": None, "kayip_hedef_irtifa_m": None,
        "kayip_vn": 0.0, "kayip_ve": 0.0,
        "kayip_n": None, "kayip_e": None, "kayip_ref_t": None,
        "son_tespit_t": None, "son_hedef_n": None, "son_hedef_e": None,
        "yeniden_yakalama_sayaci": 0, "merkez_sayaci": 0,
        "pid": pid_cifti,
    }


def cipa_sifirla(dm):
    dm["cipa_n"] = None
    dm["cipa_e"] = None
    dm["cipa_t"] = None
    return True, "CIPA_SIFIRLANDI"


def gecis_yap(dm, yeni, simdi, mesaj):
    """Her durum geçişinde iki eksenli PID ve merkez kare sayacı otomatik sıfırlanır."""
    eski = dm["durum"]
    dm["durum"] = yeni
    t.pid_cifti_sifirla(dm["pid"])
    dm["merkez_sayaci"] = 0
    dm["gecmis"].append({"zaman": simdi, "kimden": eski, "kime": yeni, "mesaj": mesaj})
    return True, eski + " -> " + yeni + " (" + mesaj + ")"


def merkez_sayaci_guncelle(dm, tespit_var, hata_px, yeni_kare, takip_ayar):
    """Hedef kameradan çıkarsa veya tolerans dışına çıkarsa sayacı sıfırlar; yeni karede artırır."""
    if not tespit_var:
        dm["merkez_sayaci"] = 0
        return 0
    if yeni_kare:
        piksel_hatasi = math.hypot(hata_px["hata_x_px"], hata_px["hata_y_px"])
        if piksel_hatasi <= takip_ayar["merkez_tolerans_px"]:
            dm["merkez_sayaci"] += 1
        else:
            dm["merkez_sayaci"] = 0
    return dm["merkez_sayaci"]


def kayip_yatay_komut(dm, ctx, inis_ayar, ucus_ayar, kayip_sure):
    """Kayıpta ölü hesap dünya hızını hesaplar ve drone yaw açısıyla gövde (ileri, sag) hızına çevirir."""
    ilk_faz = kayip_sure <= inis_ayar["tahmini_takip_suresi_sn"]
    if dm["kayip_n"] is None or dm["kayip_e"] is None:
        vn, ve = (dm["kayip_vn"], dm["kayip_ve"]) if ilk_faz else (0.0, 0.0)
    else:
        ref_t = ctx["simdi"] if dm["kayip_ref_t"] is None else dm["kayip_ref_t"]
        gecen = min(max(ctx["simdi"] - ref_t, 0.0), inis_ayar["tahmini_takip_suresi_sn"])
        tahmin_n = dm["kayip_n"] + dm["kayip_vn"] * gecen
        tahmin_e = dm["kayip_e"] + dm["kayip_ve"] * gecen
        ned = ctx["telem"]["ned"]
        vn = inis_ayar["kayip_kp_yatay"] * (tahmin_n - ned["x"])
        ve = inis_ayar["kayip_kp_yatay"] * (tahmin_e - ned["y"])
        if ilk_faz:
            vn += dm["kayip_vn"]
            ve += dm["kayip_ve"]
    vn, ve = _hiz_sinirla(vn, ve, ucus_ayar)
    return t.ned_den_govdeye(vn, ve, ctx["telem"]["yaw_rad"])


def kayba_gec(dm, ctx, inis_ayar, ucus_ayar, neden, sonuc):
    simdi = ctx["simdi"]
    ok, mesaj = gecis_yap(dm, "KAYIP_KURTARMA", simdi, neden)
    if not ok:
        return False, mesaj
    kayip_baslangic = simdi if dm["son_tespit_t"] is None else dm["son_tespit_t"]
    dm["kayip_baslangic"] = kayip_baslangic
    dm["kayip_hedef_irtifa_m"] = min(
        ctx["telem"]["irtifa_m"] + inis_ayar["arama_yukselme_m"],
        inis_ayar["arama_maks_irtifa_m"],
    )
    kest = ctx["kestirim"]
    if (isinstance(kest, dict) and kest.get("ff_hazir") is True
            and b.sayi_mi(kest.get("hedef_vn")) and b.sayi_mi(kest.get("hedef_ve"))):
        dm["kayip_vn"] = kest["hedef_vn"]
        dm["kayip_ve"] = kest["hedef_ve"]
    else:
        dm["kayip_vn"] = 0.0
        dm["kayip_ve"] = 0.0
    if isinstance(kest, dict) and b.sayi_mi(kest.get("hedef_n")) and b.sayi_mi(kest.get("hedef_e")):
        dm["kayip_n"] = kest["hedef_n"]
        dm["kayip_e"] = kest["hedef_e"]
    else:
        dm["kayip_n"] = dm["son_hedef_n"]
        dm["kayip_e"] = dm["son_hedef_e"]
    dm["kayip_ref_t"] = kayip_baslangic
    dm["yeniden_yakalama_sayaci"] = 0
    kayip_sure = max(0.0, simdi - kayip_baslangic)
    sonuc["ileri"], sonuc["sag"] = kayip_yatay_komut(dm, ctx, inis_ayar, ucus_ayar, kayip_sure)
    sonuc["vd"] = 0.0
    sonuc["gecis_mesaji"] = mesaj
    sonuc["neden"] = neden
    return True, mesaj


def takibe_don(dm, simdi, neden, sonuc):
    ok, mesaj = gecis_yap(dm, "TAKIP", simdi, neden)
    if not ok:
        return False, mesaj
    dm["kayip_baslangic"] = None
    dm["kayip_hedef_irtifa_m"] = None
    dm["kayip_vn"] = 0.0
    dm["kayip_ve"] = 0.0
    dm["kayip_n"] = None
    dm["kayip_e"] = None
    dm["kayip_ref_t"] = None
    dm["son_tespit_t"] = simdi
    dm["yeniden_yakalama_sayaci"] = 0
    ok, cipa_mesaj = cipa_sifirla(dm)
    if not ok:
        return False, cipa_mesaj
    sonuc["gecis_mesaji"] = mesaj
    sonuc["neden"] = neden
    return True, mesaj


def takip_komutu(dm, ctx, takip_ayar, ucus_ayar, sonuc, hedef_irtifa_m=None, ff_aktif=True, alcalma_hizi_mps=None):
    kest = ctx["kestirim"] if ff_aktif else {"hedef_vn": 0.0, "hedef_ve": 0.0, "ff_hazir": False}
    ok, komut = t.takip_hizi_hesapla(
        ctx["hata_px"]["hata_x_px"], ctx["hata_px"]["hata_y_px"],
        kest, ctx["telem"], takip_ayar, dm["pid"], ctx["olcum_zaman"],
        hedef_irtifa_m=hedef_irtifa_m,
        yeni_kare=ctx["yeni_kare"],
        alcalma_hizi_mps=alcalma_hizi_mps,
    )
    if not ok:
        return False, "TAKIP_HIZI_HATASI: " + str(komut)
    ileri, sag = _hiz_sinirla(komut["ileri"], komut["sag"], ucus_ayar)
    sonuc["ileri"] = ileri
    sonuc["sag"] = sag
    sonuc["vd"] = komut["vd"]
    sonuc["pid"] = komut["pid"]
    etiket = "ALCALIYOR" if komut.get("alcaliyor") else "TAKIP"
    hiz_str = str(round(ctx["kestirim"]["hedef_hiz_mps"], _ONDALIK))
    sonuc["neden"] = etiket + " hedef_hiz=" + hiz_str
    return True, komut


def durma_kontrol_et(dm, olcum_n, olcum_e, kestirim, simdi, inis_ayar):
    for ad, deger in (("olcum_n", olcum_n), ("olcum_e", olcum_e), ("simdi", simdi)):
        if not b.sayi_mi(deger):
            return False, "DURMA_GECERSIZ_GIRDI: " + ad
    if not (isinstance(kestirim, dict) and isinstance(kestirim.get("ff_hazir"), bool)
            and b.sayi_mi(kestirim.get("hedef_hiz_mps"))):
        return False, "DURMA_GECERSIZ_GIRDI: kestirim"

    yok = {"durdu": False, "sure_sn": 0.0, "cipa_n": dm["cipa_n"], "cipa_e": dm["cipa_e"]}
    if not kestirim["ff_hazir"] or kestirim["hedef_hiz_mps"] > inis_ayar["durma_hiz_esigi_mps"]:
        ok, cipa_mesaj = cipa_sifirla(dm)
        if not ok:
            return False, cipa_mesaj
        yok["cipa_n"] = None
        yok["cipa_e"] = None
        return True, yok

    if dm["cipa_n"] is None:
        dm["cipa_n"] = olcum_n
        dm["cipa_e"] = olcum_e
        dm["cipa_t"] = simdi
    elif math.hypot(olcum_n - dm["cipa_n"], olcum_e - dm["cipa_e"]) > inis_ayar["durma_konum_yaricap_m"]:
        dm["cipa_n"] = olcum_n
        dm["cipa_e"] = olcum_e
        dm["cipa_t"] = simdi

    sure = simdi - dm["cipa_t"]
    return True, {"durdu": sure >= inis_ayar["durma_onay_suresi_sn"], "sure_sn": sure,
                  "cipa_n": dm["cipa_n"], "cipa_e": dm["cipa_e"]}


def adim_tarama(dm, ctx, tarama_ayar, takip_ayar, ucus_ayar, sonuc):
    simdi = ctx["simdi"]
    if ctx["tespit_var"]:
        if ctx["yeni_kare"]:
            dm["tarama_tespit_sayaci"] += 1
    else:
        dm["tarama_tespit_sayaci"] = 0

    if ctx["tespit_var"] and dm["tarama_tespit_sayaci"] >= tarama_ayar["tespit_onay_adim"]:
        ok, mesaj = takibe_don(dm, simdi, "HEDEF_TARAMADA_BULUNDU(" + str(dm["tarama_tespit_sayaci"]) + " kare)", sonuc)
        if not ok:
            return False, mesaj
        if not dm["tetik_gonderildi"]:
            dm["tetik_gonderildi"] = True
            sonuc["tetik_gonder"] = True
        ok, komut = takip_komutu(dm, ctx, takip_ayar, ucus_ayar, sonuc)
        if not ok:
            return False, komut
        return True, "TARAMA_TAKIBE_GECTI"

    if dm["wp_indeks"] >= len(tarama_ayar["noktalar_ned"]):
        sonuc["rtl_gerekli"] = True
        sonuc["neden"] = "TARAMA_TAMAMLANDI_HEDEF_BULUNAMADI"
        return True, "TARAMA_BITTI"

    telem = ctx["telem"]
    hedef_n, hedef_e = tarama_ayar["noktalar_ned"][dm["wp_indeks"]]
    hata_n = hedef_n - telem["ned"]["x"]
    hata_e = hedef_e - telem["ned"]["y"]
    mesafe = math.hypot(hata_n, hata_e)
    sonuc["vd"] = tarama_ayar["kp_dikey"] * (telem["irtifa_m"] - tarama_ayar["irtifa_m"])
    if mesafe <= tarama_ayar["varis_tolerans_m"]:
        sonuc["tarama_olayi"] = "TARAMA_WP_TAMAM(" + str(dm["wp_indeks"]) + ")"
        dm["wp_indeks"] += 1
        sonuc["neden"] = sonuc["tarama_olayi"]
    else:
        vn = tarama_ayar["kp_yatay"] * hata_n
        ve = tarama_ayar["kp_yatay"] * hata_e
        hiz = math.hypot(vn, ve)
        if hiz > tarama_ayar["hiz_mps"]:
            oran = tarama_ayar["hiz_mps"] / hiz
            vn = vn * oran
            ve = ve * oran
        sonuc["ileri"], sonuc["sag"] = t.ned_den_govdeye(vn, ve, telem["yaw_rad"])
        sonuc["neden"] = "TARAMA_WP(" + str(dm["wp_indeks"]) + ") mesafe=" + str(round(mesafe, _ONDALIK)) + "m"
    if dm["wp_indeks"] >= tarama_ayar["tetik_wp_indeksi"] and not dm["tetik_gonderildi"]:
        dm["tetik_gonderildi"] = True
        sonuc["tetik_gonder"] = True
    return True, "TARAMA_ADIMI_TAMAM"


def adim_takip(dm, ctx, inis_ayar, takip_ayar, ucus_ayar, sonuc):
    simdi = ctx["simdi"]
    if not ctx["tespit_var"]:
        if dm["son_tespit_t"] is None:
            dm["son_tespit_t"] = simdi
        kacirma_sn = simdi - dm["son_tespit_t"]
        if kacirma_sn <= inis_ayar["takip_kacirma_tolerans_sn"]:
            hedef_n, hedef_e = dm["son_hedef_n"], dm["son_hedef_e"]
            ff_n, ff_e = 0.0, 0.0
            kest = ctx["kestirim"]
            if isinstance(kest, dict):
                if b.sayi_mi(kest.get("hedef_n")) and b.sayi_mi(kest.get("hedef_e")):
                    hedef_n = kest["hedef_n"]
                    hedef_e = kest["hedef_e"]
                if (kest.get("ff_hazir") is True
                        and b.sayi_mi(kest.get("hedef_vn")) and b.sayi_mi(kest.get("hedef_ve"))):
                    ff_n = kest["hedef_vn"]
                    ff_e = kest["hedef_ve"]
            if hedef_n is not None and hedef_e is not None:
                ned = ctx["telem"]["ned"]
                vn = inis_ayar["kayip_kp_yatay"] * (hedef_n + ff_n * kacirma_sn - ned["x"]) + ff_n
                ve = inis_ayar["kayip_kp_yatay"] * (hedef_e + ff_e * kacirma_sn - ned["y"]) + ff_e
                vn, ve = _hiz_sinirla(vn, ve, ucus_ayar)
            else:
                vn, ve = _hiz_sinirla(ff_n, ff_e, ucus_ayar)
            sonuc["ileri"], sonuc["sag"] = t.ned_den_govdeye(vn, ve, ctx["telem"]["yaw_rad"])
            sonuc["vd"] = 0.0
            sonuc["neden"] = "TAKIP_KACIRMA_TOLERANSI(" + str(round(kacirma_sn, _ONDALIK)) + " sn)"
            return True, "TAKIP_KACIRMA_TOLERANSI"
        return kayba_gec(dm, ctx, inis_ayar, ucus_ayar, "HEDEF_YOK", sonuc)

    dm["son_tespit_t"] = simdi
    ok, komut = takip_komutu(dm, ctx, takip_ayar, ucus_ayar, sonuc)
    if not ok:
        return False, komut

    alcakta = ctx["telem"]["irtifa_m"] <= takip_ayar["takip_irtifasi_m"] + takip_ayar["irtifa_ust_bant_m"]
    merkezde = dm["merkez_sayaci"] >= takip_ayar["merkez_sabit_kare"]
    if alcakta and merkezde:
        olcum_n, olcum_e = ctx["olcum"]
        ok, durma = durma_kontrol_et(dm, olcum_n, olcum_e, ctx["kestirim"], simdi, inis_ayar)
        if not ok:
            return False, durma
        if durma["sure_sn"] > 0:
            sonuc["neden"] = "DURMA_BIRIKIYOR(" + str(round(durma["sure_sn"], _ONDALIK)) + " sn)"
        if durma["durdu"]:
            ok, mesaj = gecis_yap(
                dm, "SON_ORTALAMA", simdi,
                "PLATFORM_DURDU(cipa=" + str(round(durma["cipa_n"], _ONDALIK)) + ","
                + str(round(durma["cipa_e"], _ONDALIK)) + ")")
            if not ok:
                return False, mesaj
            sonuc["gecis_mesaji"] = mesaj
            sonuc["neden"] = "PLATFORM_DURDU"
    else:
        ok, cipa_mesaj = cipa_sifirla(dm)
        if not ok:
            return False, cipa_mesaj
    return True, "TAKIP_ADIMI_TAMAM"


def adim_kayip(dm, ctx, inis_ayar, takip_ayar, ucus_ayar, sonuc):
    simdi = ctx["simdi"]
    if ctx["tespit_var"]:
        if ctx["yeni_kare"]:
            dm["yeniden_yakalama_sayaci"] += 1
        if dm["yeniden_yakalama_sayaci"] >= inis_ayar["yeniden_yakalama_adim"]:
            ok, mesaj = takibe_don(dm, simdi, "HEDEF_YENIDEN_YAKALANDI", sonuc)
            if not ok:
                return False, mesaj
            ok, komut = takip_komutu(dm, ctx, takip_ayar, ucus_ayar, sonuc)
            if not ok:
                return False, komut
        else:
            baslangic = simdi if dm["kayip_baslangic"] is None else dm["kayip_baslangic"]
            kayip_sure = max(0.0, simdi - baslangic)
            sonuc["ileri"], sonuc["sag"] = kayip_yatay_komut(dm, ctx, inis_ayar, ucus_ayar, kayip_sure)
            sonuc["vd"] = 0.0
            sonuc["neden"] = ("YENIDEN_YAKALAMA(" + str(dm["yeniden_yakalama_sayaci"]) + "/"
                              + str(inis_ayar["yeniden_yakalama_adim"]) + ")")
        return True, "KAYIP_ADIMI_TAMAM"

    dm["yeniden_yakalama_sayaci"] = 0
    if dm["kayip_baslangic"] is None:
        dm["kayip_baslangic"] = simdi
    if dm["kayip_hedef_irtifa_m"] is None:
        dm["kayip_hedef_irtifa_m"] = min(
            ctx["telem"]["irtifa_m"] + inis_ayar["arama_yukselme_m"],
            inis_ayar["arama_maks_irtifa_m"],
        )
    kayip_sure = simdi - dm["kayip_baslangic"]
    kayip_ileri, kayip_sag = kayip_yatay_komut(dm, ctx, inis_ayar, ucus_ayar, kayip_sure)
    if kayip_sure <= inis_ayar["tahmini_takip_suresi_sn"]:
        sonuc["ileri"] = kayip_ileri
        sonuc["sag"] = kayip_sag
        sonuc["vd"] = 0.0
        sonuc["neden"] = "TAHMINI_TAKIP(" + str(round(kayip_sure, _ONDALIK)) + " sn)"
    elif kayip_sure <= inis_ayar["arama_timeout_sn"]:
        sonuc["ileri"] = kayip_ileri
        sonuc["sag"] = kayip_sag
        if ctx["telem"]["irtifa_m"] < dm["kayip_hedef_irtifa_m"]:
            sonuc["vd"] = -inis_ayar["arama_yukselme_hizi_mps"]
            sonuc["neden"] = ("ARAMA_YUKSELIYOR(" + str(round(kayip_sure, _ONDALIK))
                              + " sn, hedef_h=" + str(round(dm["kayip_hedef_irtifa_m"], _ONDALIK)) + " m)")
        else:
            sonuc["neden"] = ("ARAMA_IRTIFADA_BEKLE(" + str(round(kayip_sure, _ONDALIK))
                              + " sn, h=" + str(round(dm["kayip_hedef_irtifa_m"], _ONDALIK)) + " m)")
    else:
        sonuc["rtl_gerekli"] = True
        sonuc["neden"] = "ARAMA_TIMEOUT_HEDEF_BULUNAMADI"
    return True, "KAYIP_ADIMI_TAMAM"


def adim_son_ortalama(dm, ctx, inis_ayar, takip_ayar, ucus_ayar, sonuc):
    """
    ~1 m irtifaya kadar görsel kontrollü iner.
    Ortalanmamışsa dur-ortala-devam et (vd = 0); ~1 m'de merkezde sabitlenmişse
    fazladan beklemeden doğrudan LAND (INIS) durumuna geçer.
    """
    simdi = ctx["simdi"]
    if not ctx["tespit_var"]:
        if dm["son_tespit_t"] is None:
            dm["son_tespit_t"] = simdi
        kacirma_sn = simdi - dm["son_tespit_t"]
        if kacirma_sn <= inis_ayar["takip_kacirma_tolerans_sn"]:
            if dm["cipa_n"] is not None and dm["cipa_e"] is not None:
                ned = ctx["telem"]["ned"]
                vn = inis_ayar["kayip_kp_yatay"] * (dm["cipa_n"] - ned["x"])
                ve = inis_ayar["kayip_kp_yatay"] * (dm["cipa_e"] - ned["y"])
                vn, ve = _hiz_sinirla(vn, ve, ucus_ayar)
                sonuc["ileri"], sonuc["sag"] = t.ned_den_govdeye(vn, ve, ctx["telem"]["yaw_rad"])
            sonuc["vd"] = 0.0
            sonuc["neden"] = "SON_ORTALAMA_KACIRMA_TOLERANSI(" + str(round(kacirma_sn, _ONDALIK)) + " sn)"
            return True, "SON_ORTALAMA_KACIRMA_TOLERANSI"
        return kayba_gec(dm, ctx, inis_ayar, ucus_ayar, "SON_ORTALAMADA_HEDEF_YOK", sonuc)
    if dm["cipa_n"] is None:
        return False, "SON_ORTALAMA_CIPA_YOK"
    dm["son_tespit_t"] = simdi

    olcum_n, olcum_e = ctx["olcum"]
    kestirim = ctx["kestirim"]
    mesafe = math.hypot(olcum_n - dm["cipa_n"], olcum_e - dm["cipa_e"])
    hiz_bozuldu = kestirim["ff_hazir"] and kestirim["hedef_hiz_mps"] > inis_ayar["durma_bozulma_hiz_mps"]
    if mesafe > inis_ayar["durma_bozulma_mesafesi_m"] or hiz_bozuldu:
        ok, mesaj = takibe_don(dm, simdi, "PLATFORM_TEKRAR_HAREKET(mesafe=" + str(round(mesafe, _ONDALIK)) + ")", sonuc)
        if not ok:
            return False, mesaj
        ok, komut = takip_komutu(dm, ctx, takip_ayar, ucus_ayar, sonuc)
        if not ok:
            return False, komut
        return True, "SON_ORTALAMA_TAKIBE_DONDU"

    hedef_irtifa = inis_ayar["son_yaklasma_irtifasi_m"]
    ok, komut = takip_komutu(
        dm, ctx, takip_ayar, ucus_ayar, sonuc,
        hedef_irtifa_m=hedef_irtifa, ff_aktif=False,
        alcalma_hizi_mps=inis_ayar["son_yaklasma_alcalma_hizi_mps"],
    )
    if not ok:
        return False, komut

    irtifa = ctx["telem"]["irtifa_m"]
    drone_hizi = math.hypot(ctx["telem"]["ned"]["vx"], ctx["telem"]["ned"]["vy"])
    irtifada = irtifa <= hedef_irtifa + takip_ayar["irtifa_ust_bant_m"]
    merkezde = dm["merkez_sayaci"] >= takip_ayar["merkez_sabit_kare"]
    yavas = drone_hizi <= inis_ayar["inis_maks_drone_hizi_mps"]

    if irtifada and merkezde and yavas:
        ok, mesaj = gecis_yap(dm, "INIS", simdi, "INIS_KRITERLERI_ONAYLANDI")
        if not ok:
            return False, mesaj
        sonuc["gecis_mesaji"] = mesaj
        sonuc["neden"] = "INIS_KRITERLERI_ONAYLANDI"
        sonuc["ileri"] = 0.0
        sonuc["sag"] = 0.0
        sonuc["vd"] = 0.0
        sonuc["inis_hazir"] = True
        return True, "SON_ORTALAMA_ADIMI_TAMAM"

    dur_ortala = (not irtifada) and (not komut["alcaliyor"])
    etiket = "SON_ORTALAMA_DUR_ORTALA" if dur_ortala else "SON_ORTALAMA"
    sonuc["neden"] = (
        etiket + "(h=" + str(round(irtifa, _ONDALIK))
        + ", kare=" + str(dm["merkez_sayaci"]) + "/" + str(takip_ayar["merkez_sabit_kare"])
        + ", v=" + str(round(drone_hizi, _ONDALIK)) + ")"
    )
    return True, "SON_ORTALAMA_ADIMI_TAMAM"


def durum_adimi_isle(dm, tespit_var, hata_px, olcum_ned, kestirim, telem, simdi,
                     inis_ayar, takip_ayar, tarama_ayar, ucus_ayar=None, olcum_zaman=None, yeni_kare=True):
    if not isinstance(tespit_var, bool):
        return False, "DURUM_GECERSIZ_GIRDI: tespit_var"
    if not b.sayi_mi(simdi):
        return False, "DURUM_GECERSIZ_GIRDI: simdi"
    if not (isinstance(telem, dict) and b.sayi_mi(telem.get("irtifa_m"))
            and b.sayi_mi(telem.get("yaw_rad")) and isinstance(telem.get("ned"), dict)):
        return False, "DURUM_GECERSIZ_GIRDI: telem"
    if tespit_var:
        if not (isinstance(hata_px, dict)
                and b.sayi_mi(hata_px.get("hata_x_px")) and b.sayi_mi(hata_px.get("hata_y_px"))):
            return False, "DURUM_GECERSIZ_GIRDI: hata_px"
        if not (isinstance(olcum_ned, tuple) and all(b.sayi_mi(e) for e in olcum_ned)):
            return False, "DURUM_GECERSIZ_GIRDI: olcum_ned"
        if not isinstance(kestirim, dict):
            return False, "DURUM_GECERSIZ_GIRDI: kestirim"
        dm["son_hedef_n"] = olcum_ned[0]
        dm["son_hedef_e"] = olcum_ned[1]

    merkez_sayaci_guncelle(dm, tespit_var, hata_px, bool(yeni_kare), takip_ayar)

    ctx = {
        "tespit_var": tespit_var, "hata_px": hata_px, "olcum": olcum_ned, "kestirim": kestirim,
        "telem": telem, "simdi": simdi, "olcum_zaman": simdi if olcum_zaman is None else olcum_zaman,
        "yeni_kare": bool(yeni_kare),
    }
    sonuc = {
        "durum": dm["durum"], "ileri": 0.0, "sag": 0.0, "vd": 0.0,
        "inis_hazir": False, "rtl_gerekli": False,
        "neden": "", "gecis_mesaji": "", "tetik_gonder": False, "tarama_olayi": "",
        "merkez_sayaci": dm["merkez_sayaci"], "pid": _bos_pid_ozet(),
    }
    durum = dm["durum"]
    if durum == "TARAMA":
        ok, mesaj = adim_tarama(dm, ctx, tarama_ayar, takip_ayar, ucus_ayar, sonuc)
    elif durum == "TAKIP":
        ok, mesaj = adim_takip(dm, ctx, inis_ayar, takip_ayar, ucus_ayar, sonuc)
    elif durum == "KAYIP_KURTARMA":
        ok, mesaj = adim_kayip(dm, ctx, inis_ayar, takip_ayar, ucus_ayar, sonuc)
    elif durum == "SON_ORTALAMA":
        ok, mesaj = adim_son_ortalama(dm, ctx, inis_ayar, takip_ayar, ucus_ayar, sonuc)
    elif durum == "INIS":
        sonuc["inis_hazir"] = True
        sonuc["neden"] = "INIS_DURUMU"
        ok, mesaj = True, "INIS_DURUMU"
    else:
        return False, "BILINMEYEN_DURUM: " + str(durum)
    if not ok:
        return False, mesaj
    sonuc["durum"] = dm["durum"]
    sonuc["merkez_sayaci"] = dm["merkez_sayaci"]
    return True, sonuc


def platforma_in_ve_dogrula(baglanti, inis_ayar, ucus_ayar, mav_ayar):
    """~1 m'de ortalanmış durumdan ekstra bekleme yapmadan doğrudan LAND moduna geçer ve disarm doğrular."""
    baslangic = time.monotonic()
    ok, mesaj = b.mod_degistir(baglanti, inis_ayar["inis_modu"], mav_ayar)
    if not ok:
        return False, "INIS_MODU_HATASI: " + str(mesaj)

    son_mesaj = "telemetri yok"
    while time.monotonic() - baslangic < inis_ayar["inis_timeout_sn"]:
        ok, telem = b.telemetri_guncelle(baglanti, mav_ayar)
        if ok:
            if telem["armed"] is False and telem["irtifa_m"] <= inis_ayar["inis_maks_son_irtifa_m"]:
                return True, {"son_ned": telem["ned"], "son_irtifa_m": telem["irtifa_m"],
                              "inis_sure_sn": time.monotonic() - baslangic}
            son_mesaj = "armed=" + str(telem["armed"]) + ", irtifa=" + str(telem["irtifa_m"])
        else:
            son_mesaj = str(telem)
        time.sleep(mav_ayar["bekleme_poll_sn"])
    return False, "INIS_DOGRULANAMADI_TIMEOUT(son: " + son_mesaj + ")"

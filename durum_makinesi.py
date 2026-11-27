# -*- coding: utf-8 -*-
"""
durum_makinesi.py - Aşama 4: TAKIP / KAYIP_KURTARMA / SON_ORTALAMA / INIS durum yönetimi,
çift kriterli platform durma tespiti ve LAND + disarm doğrulaması.
Tüm sayısal değerler ayarlar.json "inis_gorevi" (ve "takip") bölümünden parametre olarak gelir.
Tüm fonksiyonlar bool veya (bool, veri) döner.
"""

import math
import time

import baglanti as b
import takip as t


# --------------------------------------------------------------------------
# Ayar doğrulama
# --------------------------------------------------------------------------
def inis_ayar_dogrula(inis_ayar, takip_ayar, ucus_ayar):
    pozitif = [
        "durma_hiz_esigi_mps", "durma_konum_yaricap_m", "durma_onay_suresi_sn",
        "durma_bozulma_mesafesi_m", "durma_bozulma_hiz_mps", "kisa_kayip_suresi_sn", "arama_timeout_sn",
        "arama_maks_irtifa_m", "arama_yukselme_hizi_mps", "son_yaklasma_irtifasi_m", "son_irtifa_bant_m",
        "son_kp_yatay", "son_kp_dikey", "son_alcalma_hata_m", "son_alcalma_hizi_mps",
        "inis_yatay_tolerans_m", "inis_maks_drone_hizi_mps", "inis_onay_suresi_sn", "inis_oncesi_fren_sn",
        "inis_timeout_sn", "inis_maks_son_irtifa_m", "gorev_timeout_sn", "telemetri_kayip_timeout_sn",
        "kayip_test_sure_sn",
    ]
    negatif_olmayan = ["son_olu_bant_m", "kayip_test_gecikme_sn"]
    pozitif_tam = ["yeniden_yakalama_adim", "gorev_maks_adim", "ilerleme_log_aralik_adim"]

    if not (isinstance(inis_ayar, dict) and isinstance(takip_ayar, dict) and isinstance(ucus_ayar, dict)):
        return False, "'inis_gorevi', 'takip' ve 'ucus' bölümleri JSON nesnesi olmalı"
    for ad in pozitif:
        if not (ad in inis_ayar and b.sayi_mi(inis_ayar[ad]) and inis_ayar[ad] > 0):
            return False, "inis_gorevi." + ad + " eksik/hatalı (pozitif sayı)"
    for ad in negatif_olmayan:
        if not (ad in inis_ayar and b.sayi_mi(inis_ayar[ad]) and inis_ayar[ad] >= 0):
            return False, "inis_gorevi." + ad + " eksik/hatalı (negatif olmayan sayı)"
    for ad in pozitif_tam:
        if not (ad in inis_ayar and b.tam_sayi_mi(inis_ayar[ad]) and inis_ayar[ad] > 0):
            return False, "inis_gorevi." + ad + " eksik/hatalı (pozitif tam sayı)"
    if not (b.tam_sayi_mi(inis_ayar.get("ondalik_hane")) and inis_ayar["ondalik_hane"] >= 0):
        return False, "inis_gorevi.ondalik_hane eksik/hatalı (negatif olmayan tam sayı)"
    if not (isinstance(inis_ayar.get("inis_modu"), str) and len(inis_ayar["inis_modu"]) > 0):
        return False, "inis_gorevi.inis_modu eksik/hatalı (metin)"
    if not isinstance(inis_ayar.get("kayip_test_aktif"), bool):
        return False, "inis_gorevi.kayip_test_aktif eksik/hatalı (bool)"
    for ad in ("takip_irtifasi_m", "takip_yatay_tolerans_m", "irtifa_bant_m"):
        if not (ad in takip_ayar and b.sayi_mi(takip_ayar[ad]) and takip_ayar[ad] > 0):
            return False, "takip." + ad + " eksik/hatalı"
    for ad in ("maks_yukselme_hizi_mps", "maks_alcalma_hizi_mps"):
        if not (ad in ucus_ayar and b.sayi_mi(ucus_ayar[ad]) and ucus_ayar[ad] > 0):
            return False, "ucus." + ad + " eksik/hatalı"

    kontroller = [
        (inis_ayar["son_yaklasma_irtifasi_m"] < takip_ayar["takip_irtifasi_m"],
         "son_yaklasma_irtifasi_m, takip.takip_irtifasi_m değerinden küçük olmalı"),
        (inis_ayar["son_yaklasma_irtifasi_m"] + inis_ayar["son_irtifa_bant_m"] < takip_ayar["takip_irtifasi_m"],
         "son_yaklasma_irtifasi_m + son_irtifa_bant_m, takip.takip_irtifasi_m değerinden küçük olmalı"),
        (inis_ayar["son_olu_bant_m"] <= inis_ayar["inis_yatay_tolerans_m"],
         "son_olu_bant_m, inis_yatay_tolerans_m değerini aşamaz"),
        (inis_ayar["arama_maks_irtifa_m"] >= takip_ayar["takip_irtifasi_m"],
         "arama_maks_irtifa_m, takip.takip_irtifasi_m değerinden küçük olamaz"),
        (inis_ayar["kisa_kayip_suresi_sn"] < inis_ayar["arama_timeout_sn"],
         "kisa_kayip_suresi_sn, arama_timeout_sn değerinden küçük olmalı"),
        (inis_ayar["arama_yukselme_hizi_mps"] <= ucus_ayar["maks_yukselme_hizi_mps"],
         "arama_yukselme_hizi_mps, ucus.maks_yukselme_hizi_mps değerini aşamaz"),
        (inis_ayar["son_alcalma_hizi_mps"] <= ucus_ayar["maks_alcalma_hizi_mps"],
         "son_alcalma_hizi_mps, ucus.maks_alcalma_hizi_mps değerini aşamaz"),
        (inis_ayar["durma_hiz_esigi_mps"] < inis_ayar["durma_bozulma_hiz_mps"],
         "durma_hiz_esigi_mps, durma_bozulma_hiz_mps değerinden küçük olmalı (histerezis)"),
        (inis_ayar["durma_konum_yaricap_m"] < inis_ayar["durma_bozulma_mesafesi_m"],
         "durma_konum_yaricap_m, durma_bozulma_mesafesi_m değerinden küçük olmalı (histerezis)"),
    ]
    for kosul, mesaj in kontroller:
        if not kosul:
            return False, "inis_gorevi tutarsız: " + mesaj
    return True, "INIS_AYARLARI_GECERLI"


# --------------------------------------------------------------------------
# Durum yönetimi
# --------------------------------------------------------------------------
def durum_olustur():
    return True, {
        "durum": "TAKIP", "gecmis": [],
        "cipa_n": None, "cipa_e": None, "cipa_t": None,
        "kayip_baslangic": None, "yeniden_yakalama_sayaci": 0, "inis_onay_baslangic": None,
    }


def cipa_sifirla(dm):
    dm["cipa_n"] = None
    dm["cipa_e"] = None
    dm["cipa_t"] = None
    return True, "CIPA_SIFIRLANDI"


def gecis_yap(dm, yeni, simdi, mesaj):
    eski = dm["durum"]
    dm["durum"] = yeni
    dm["gecmis"].append({"zaman": simdi, "kimden": eski, "kime": yeni, "mesaj": mesaj})
    return True, eski + " -> " + yeni + " (" + mesaj + ")"


def kayba_gec(dm, simdi, neden, sonuc):
    ok, mesaj = gecis_yap(dm, "KAYIP_KURTARMA", simdi, neden)
    if not ok:
        return False, mesaj
    dm["kayip_baslangic"] = simdi
    dm["yeniden_yakalama_sayaci"] = 0
    dm["inis_onay_baslangic"] = None
    sonuc["gecis_mesaji"] = mesaj
    sonuc["neden"] = neden
    return True, mesaj


def takibe_don(dm, simdi, neden, sonuc):
    ok, mesaj = gecis_yap(dm, "TAKIP", simdi, neden)
    if not ok:
        return False, mesaj
    dm["kayip_baslangic"] = None
    dm["yeniden_yakalama_sayaci"] = 0
    dm["inis_onay_baslangic"] = None
    ok, cipa_mesaj = cipa_sifirla(dm)
    if not ok:
        return False, cipa_mesaj
    sonuc["gecis_mesaji"] = mesaj
    sonuc["neden"] = neden
    return True, mesaj


def takip_komutu(ctx, takip_ayar, sonuc):
    ok, komut = t.takip_hizi_hesapla(ctx["hata"], ctx["kestirim"], ctx["telem"], takip_ayar)
    if not ok:
        return False, "TAKIP_HIZI_HATASI: " + str(komut)
    sonuc["vn"] = komut["vn"]
    sonuc["ve"] = komut["ve"]
    sonuc["vd"] = komut["vd"]
    return True, komut


# --------------------------------------------------------------------------
# Çift kriterli platform durma tespiti
# --------------------------------------------------------------------------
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


# --------------------------------------------------------------------------
# Durum adımları
# --------------------------------------------------------------------------
def adim_takip(dm, ctx, inis_ayar, takip_ayar, sonuc):
    simdi = ctx["simdi"]
    ondalik = inis_ayar["ondalik_hane"]
    if not ctx["tespit_var"]:
        ok, mesaj = kayba_gec(dm, simdi, "HEDEF_YOK", sonuc)
        return ok, mesaj
    ok, komut = takip_komutu(ctx, takip_ayar, sonuc)
    if not ok:
        return False, komut
    hiz_metni = str(round(ctx["kestirim"]["hedef_hiz_mps"], ondalik))
    sonuc["neden"] = ("ALCALIYOR" if komut["alcaliyor"] else "TAKIP") + " hedef_hiz=" + hiz_metni
    alcakta = ctx["telem"]["irtifa_m"] <= takip_ayar["takip_irtifasi_m"] + takip_ayar["irtifa_bant_m"]
    if alcakta and ctx["hata"]["yatay_mesafe_m"] <= takip_ayar["takip_yatay_tolerans_m"]:
        olcum_n, olcum_e = ctx["olcum"]
        ok, durma = durma_kontrol_et(dm, olcum_n, olcum_e, ctx["kestirim"], simdi, inis_ayar)
        if not ok:
            return False, durma
        if durma["sure_sn"] > 0:
            sonuc["neden"] = "DURMA_BIRIKIYOR(" + str(round(durma["sure_sn"], ondalik)) + " sn)"
        if durma["durdu"]:
            cipa_metni = (str(round(durma["cipa_n"], ondalik)) + ","
                          + str(round(durma["cipa_e"], ondalik)))
            ok, mesaj = gecis_yap(dm, "SON_ORTALAMA", simdi, "PLATFORM_DURDU(cipa=" + cipa_metni + ")")
            if not ok:
                return False, mesaj
            dm["inis_onay_baslangic"] = None
            sonuc["gecis_mesaji"] = mesaj
            sonuc["neden"] = "PLATFORM_DURDU"
    else:
        ok, cipa_mesaj = cipa_sifirla(dm)
        if not ok:
            return False, cipa_mesaj
    return True, "TAKIP_ADIMI_TAMAM"


def adim_kayip(dm, ctx, inis_ayar, takip_ayar, sonuc):
    simdi = ctx["simdi"]
    ondalik = inis_ayar["ondalik_hane"]
    if ctx["tespit_var"]:
        dm["yeniden_yakalama_sayaci"] += 1
        if dm["yeniden_yakalama_sayaci"] >= inis_ayar["yeniden_yakalama_adim"]:
            ok, mesaj = takibe_don(dm, simdi, "HEDEF_YENIDEN_YAKALANDI", sonuc)
            if not ok:
                return False, mesaj
            ok, komut = takip_komutu(ctx, takip_ayar, sonuc)
            if not ok:
                return False, komut
        else:
            sonuc["neden"] = ("YENIDEN_YAKALAMA_DOGRULANIYOR(" + str(dm["yeniden_yakalama_sayaci"]) + "/"
                              + str(inis_ayar["yeniden_yakalama_adim"]) + ")")
        return True, "KAYIP_ADIMI_TAMAM"

    dm["yeniden_yakalama_sayaci"] = 0
    if dm["kayip_baslangic"] is None:
        dm["kayip_baslangic"] = simdi
    kayip_sure = simdi - dm["kayip_baslangic"]
    sure_metni = str(round(kayip_sure, ondalik))
    if kayip_sure <= inis_ayar["kisa_kayip_suresi_sn"]:
        sonuc["neden"] = "KISA_KAYIP_FREN(" + sure_metni + " sn)"
    elif kayip_sure <= inis_ayar["arama_timeout_sn"]:
        if ctx["telem"]["irtifa_m"] < inis_ayar["arama_maks_irtifa_m"]:
            sonuc["vd"] = -inis_ayar["arama_yukselme_hizi_mps"]
            sonuc["neden"] = "ARAMA_YUKSELIYOR(" + sure_metni + " sn)"
        else:
            sonuc["neden"] = "ARAMA_TAVANDA_BEKLE(" + sure_metni + " sn)"
    else:
        sonuc["rtl_gerekli"] = True
        sonuc["neden"] = "ARAMA_TIMEOUT_HEDEF_BULUNAMADI"
    return True, "KAYIP_ADIMI_TAMAM"


def adim_son_ortalama(dm, ctx, inis_ayar, takip_ayar, sonuc):
    simdi = ctx["simdi"]
    ondalik = inis_ayar["ondalik_hane"]
    if not ctx["tespit_var"]:
        return kayba_gec(dm, simdi, "SON_ORTALAMADA_HEDEF_YOK", sonuc)
    if dm["cipa_n"] is None:
        return False, "SON_ORTALAMA_CIPA_YOK"

    olcum_n, olcum_e = ctx["olcum"]
    kestirim = ctx["kestirim"]
    mesafe = math.hypot(olcum_n - dm["cipa_n"], olcum_e - dm["cipa_e"])
    hiz_bozuldu = kestirim["ff_hazir"] and kestirim["hedef_hiz_mps"] > inis_ayar["durma_bozulma_hiz_mps"]
    if mesafe > inis_ayar["durma_bozulma_mesafesi_m"] or hiz_bozuldu:
        ok, mesaj = takibe_don(
            dm, simdi, "PLATFORM_TEKRAR_HAREKET(mesafe=" + str(round(mesafe, ondalik)) + ")", sonuc)
        if not ok:
            return False, mesaj
        ok, komut = takip_komutu(ctx, takip_ayar, sonuc)
        if not ok:
            return False, komut
        return True, "SON_ORTALAMA_TAKIBE_DONDU"

    hata = ctx["hata"]
    yatay = hata["yatay_mesafe_m"]
    irtifa = ctx["telem"]["irtifa_m"]
    hedef_irtifa = inis_ayar["son_yaklasma_irtifasi_m"]

    if yatay <= inis_ayar["son_olu_bant_m"]:
        sonuc["vn"] = 0.0
        sonuc["ve"] = 0.0
    else:
        sonuc["vn"] = inis_ayar["son_kp_yatay"] * hata["hata_n_m"]
        sonuc["ve"] = inis_ayar["son_kp_yatay"] * hata["hata_e_m"]

    if irtifa > hedef_irtifa + inis_ayar["son_irtifa_bant_m"]:
        if yatay <= inis_ayar["son_alcalma_hata_m"]:
            sonuc["vd"] = min(inis_ayar["son_alcalma_hizi_mps"],
                              inis_ayar["son_kp_dikey"] * (irtifa - hedef_irtifa))
        else:
            sonuc["vd"] = 0.0
    else:
        sonuc["vd"] = inis_ayar["son_kp_dikey"] * (irtifa - hedef_irtifa)

    drone_hizi = math.hypot(ctx["telem"]["ned"]["vx"], ctx["telem"]["ned"]["vy"])
    kosul = (irtifa <= hedef_irtifa + inis_ayar["son_irtifa_bant_m"]
             and yatay <= inis_ayar["inis_yatay_tolerans_m"]
             and drone_hizi <= inis_ayar["inis_maks_drone_hizi_mps"])
    if not kosul:
        dm["inis_onay_baslangic"] = None
        sonuc["neden"] = ("SON_ORTALAMA(h=" + str(round(irtifa, ondalik)) + ", v="
                          + str(round(drone_hizi, ondalik)) + ")")
        return True, "SON_ORTALAMA_ADIMI_TAMAM"
    if dm["inis_onay_baslangic"] is None:
        dm["inis_onay_baslangic"] = simdi
    onay_sure = simdi - dm["inis_onay_baslangic"]
    sonuc["neden"] = "INIS_ONAY_BIRIKIYOR(" + str(round(onay_sure, ondalik)) + " sn)"
    if onay_sure >= inis_ayar["inis_onay_suresi_sn"]:
        ok, mesaj = gecis_yap(dm, "INIS", simdi, "INIS_KRITERLERI_ONAYLANDI")
        if not ok:
            return False, mesaj
        sonuc["gecis_mesaji"] = mesaj
        sonuc["neden"] = "INIS_KRITERLERI_ONAYLANDI"
        sonuc["vn"] = 0.0
        sonuc["ve"] = 0.0
        sonuc["vd"] = 0.0
        sonuc["inis_hazir"] = True
    return True, "SON_ORTALAMA_ADIMI_TAMAM"


def durum_adimi_isle(dm, tespit_var, hata_ned, olcum_ned, kestirim, telem, simdi, inis_ayar, takip_ayar):
    eksenler = ("n", "e")
    if not isinstance(tespit_var, bool):
        return False, "DURUM_GECERSIZ_GIRDI: tespit_var"
    if not b.sayi_mi(simdi):
        return False, "DURUM_GECERSIZ_GIRDI: simdi"
    if not (isinstance(telem, dict) and b.sayi_mi(telem.get("irtifa_m")) and isinstance(telem.get("ned"), dict)):
        return False, "DURUM_GECERSIZ_GIRDI: telem"
    if tespit_var:
        if not (isinstance(hata_ned, dict) and b.sayi_mi(hata_ned.get("yatay_mesafe_m"))):
            return False, "DURUM_GECERSIZ_GIRDI: hata_ned"
        if not (isinstance(olcum_ned, tuple) and len(olcum_ned) == len(eksenler)
                and all(b.sayi_mi(e) for e in olcum_ned)):
            return False, "DURUM_GECERSIZ_GIRDI: olcum_ned"
        if not isinstance(kestirim, dict):
            return False, "DURUM_GECERSIZ_GIRDI: kestirim"

    ctx = {"tespit_var": tespit_var, "hata": hata_ned, "olcum": olcum_ned, "kestirim": kestirim,
           "telem": telem, "simdi": simdi}
    sonuc = {"durum": dm["durum"], "vn": 0.0, "ve": 0.0, "vd": 0.0, "inis_hazir": False,
             "rtl_gerekli": False, "neden": "", "gecis_mesaji": ""}
    durum = dm["durum"]
    if durum == "TAKIP":
        ok, mesaj = adim_takip(dm, ctx, inis_ayar, takip_ayar, sonuc)
    elif durum == "KAYIP_KURTARMA":
        ok, mesaj = adim_kayip(dm, ctx, inis_ayar, takip_ayar, sonuc)
    elif durum == "SON_ORTALAMA":
        ok, mesaj = adim_son_ortalama(dm, ctx, inis_ayar, takip_ayar, sonuc)
    elif durum == "INIS":
        sonuc["inis_hazir"] = True
        sonuc["neden"] = "INIS_DURUMU"
        ok, mesaj = True, "INIS_DURUMU"
    else:
        return False, "BILINMEYEN_DURUM: " + str(durum)
    if not ok:
        return False, mesaj
    sonuc["durum"] = dm["durum"]
    return True, sonuc


# --------------------------------------------------------------------------
# Kontrollü iniş + disarm doğrulaması
# --------------------------------------------------------------------------
def platforma_in_ve_dogrula(baglanti, inis_ayar, ucus_ayar, mav_ayar):
    ok, sonuc = b.hiz_komutu_sureli_uygula(
        baglanti, 0.0, 0.0, 0.0, inis_ayar["inis_oncesi_fren_sn"], ucus_ayar, mav_ayar)
    if not ok:
        return False, "INIS_ONCESI_FREN_HATASI: " + str(sonuc)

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

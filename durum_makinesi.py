# -*- coding: utf-8 -*-
"""
durum_makinesi.py - TARAMA / TAKIP / KAYIP_KURTARMA / SON_ORTALAMA / INIS durum yönetimi,
çift kriterli platform durma tespiti ve LAND + disarm doğrulaması.
Ayarlar main.py sabitlerinden sözlük olarak gelir. Tüm fonksiyonlar bool veya (bool, veri) döner.
"""

import math
import time

import baglanti as b
import takip as t

_ONDALIK = 3


def inis_ayar_dogrula(inis_ayar, takip_ayar, ucus_ayar):
    pozitif = [
        "durma_hiz_esigi_mps", "durma_konum_yaricap_m", "durma_onay_suresi_sn",
        "durma_bozulma_mesafesi_m", "durma_bozulma_hiz_mps", "tahmini_takip_suresi_sn",
        "arama_timeout_sn", "arama_yukselme_m", "arama_maks_irtifa_m", "arama_yukselme_hizi_mps",
        "son_yaklasma_irtifasi_m", "son_irtifa_bant_m",
        "son_kp_yatay", "son_kp_dikey", "son_alcalma_hata_m", "son_alcalma_hizi_mps",
        "inis_yatay_tolerans_m", "inis_maks_drone_hizi_mps", "inis_onay_suresi_sn", "inis_oncesi_fren_sn",
        "inis_timeout_sn", "inis_maks_son_irtifa_m", "gorev_timeout_sn", "telemetri_kayip_timeout_sn",
        "kayip_test_sure_sn", "takip_kacirma_tolerans_sn",
    ]
    negatif_olmayan = ["son_olu_bant_m", "kayip_test_gecikme_sn", "son_ki_yatay", "son_kd_yatay", "son_i_maks_mps"]
    pozitif_tam = ["yeniden_yakalama_adim", "gorev_maks_adim", "ilerleme_log_aralik_adim"]

    if not (isinstance(inis_ayar, dict) and isinstance(takip_ayar, dict) and isinstance(ucus_ayar, dict)):
        return False, "'inis_gorevi', 'takip' ve 'ucus' bölümleri sözlük olmalı"
    for ad in pozitif:
        if not (ad in inis_ayar and b.sayi_mi(inis_ayar[ad]) and inis_ayar[ad] > 0):
            return False, "inis_gorevi." + ad + " eksik/hatalı (pozitif sayı)"
    for ad in negatif_olmayan:
        if not (ad in inis_ayar and b.sayi_mi(inis_ayar[ad]) and inis_ayar[ad] >= 0):
            return False, "inis_gorevi." + ad + " eksik/hatalı (negatif olmayan sayı)"
    for ad in pozitif_tam:
        if not (ad in inis_ayar and b.tam_sayi_mi(inis_ayar[ad]) and inis_ayar[ad] > 0):
            return False, "inis_gorevi." + ad + " eksik/hatalı (pozitif tam sayı)"
    if not (isinstance(inis_ayar.get("inis_modu"), str) and len(inis_ayar["inis_modu"]) > 0):
        return False, "inis_gorevi.inis_modu eksik/hatalı (metin)"
    if not isinstance(inis_ayar.get("kayip_test_aktif"), bool):
        return False, "inis_gorevi.kayip_test_aktif eksik/hatalı (bool)"
    for ad in ("takip_irtifasi_m", "takip_yatay_tolerans_m", "irtifa_bant_m"):
        if not (ad in takip_ayar and b.sayi_mi(takip_ayar[ad]) and takip_ayar[ad] > 0):
            return False, "takip." + ad + " eksik/hatalı"
    for ad in ("maks_yatay_hiz_mps", "maks_yukselme_hizi_mps", "maks_alcalma_hizi_mps"):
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
        (inis_ayar["tahmini_takip_suresi_sn"] < inis_ayar["arama_timeout_sn"],
         "tahmini_takip_suresi_sn, arama_timeout_sn değerinden küçük olmalı"),
        (inis_ayar["arama_yukselme_hizi_mps"] <= ucus_ayar["maks_yukselme_hizi_mps"],
         "arama_yukselme_hizi_mps, ucus.maks_yukselme_hizi_mps değerini aşamaz"),
        (inis_ayar["son_alcalma_hizi_mps"] <= ucus_ayar["maks_alcalma_hizi_mps"],
         "son_alcalma_hizi_mps, ucus.maks_alcalma_hizi_mps değerini aşamaz"),
        (inis_ayar["durma_hiz_esigi_mps"] < inis_ayar["durma_bozulma_hiz_mps"],
         "durma_hiz_esigi_mps, durma_bozulma_hiz_mps değerinden küçük olmalı (histerezis)"),
        (inis_ayar["durma_konum_yaricap_m"] < inis_ayar["durma_bozulma_mesafesi_m"],
         "durma_konum_yaricap_m, durma_bozulma_mesafesi_m değerinden küçük olmalı (histerezis)"),
        (inis_ayar["son_i_maks_mps"] <= ucus_ayar["maks_yatay_hiz_mps"],
         "son_i_maks_mps, ucus.maks_yatay_hiz_mps değerini aşamaz"),
    ]
    for kosul, mesaj in kontroller:
        if not kosul:
            return False, "inis_gorevi tutarsız: " + mesaj
    return True, "INIS_AYARLARI_GECERLI"


def tarama_noktalari_uret(tarama_ayar, kamera_ayar):
    """Kamera FOV, tarama irtifası ve örtüşme oranından 40x40 m zikzak (lawnmower) noktaları üretir."""
    if not (isinstance(tarama_ayar, dict) and isinstance(kamera_ayar, dict)):
        return False, "'tarama' ve 'kamera' bölümleri sözlük olmalı"
    for ad in ("irtifa_m", "alan_kuzey_m", "alan_dogu_m"):
        if not (b.sayi_mi(tarama_ayar.get(ad)) and tarama_ayar[ad] > 0):
            return False, "tarama." + ad + " eksik/hatalı (pozitif sayı)"
    ortusme = tarama_ayar.get("ortusme_orani")
    if not (b.sayi_mi(ortusme) and 0.0 <= ortusme < 1.0):
        return False, "tarama.ortusme_orani 0 ile 1 arasında olmalı"
    merkez = tarama_ayar.get("merkez_ned")
    if not (isinstance(merkez, list) and len(merkez) == 2 and all(b.sayi_mi(e) for e in merkez)):
        return False, "tarama.merkez_ned [n, e] biçiminde iki sayı olmalı"
    for ad in ("fov_yatay_deg", "fy"):
        if not (b.sayi_mi(kamera_ayar.get(ad)) and kamera_ayar[ad] > 0):
            return False, "kamera." + ad + " eksik/hatalı (pozitif sayı)"
    if kamera_ayar["fov_yatay_deg"] >= 180.0:
        return False, "kamera.fov_yatay_deg 180 dereceden küçük olmalı"
    if not (b.tam_sayi_mi(kamera_ayar.get("yukseklik_px")) and kamera_ayar["yukseklik_px"] > 0):
        return False, "kamera.yukseklik_px eksik/hatalı (pozitif tam sayı)"

    irtifa = tarama_ayar["irtifa_m"]
    yer_yatay_m = 2.0 * irtifa * math.tan(math.radians(kamera_ayar["fov_yatay_deg"]) / 2.0)
    yer_dikey_m = irtifa * kamera_ayar["yukseklik_px"] / kamera_ayar["fy"]
    yer_genisligi_m = min(yer_yatay_m, yer_dikey_m)
    serit_araligi_m = yer_genisligi_m * (1.0 - ortusme)

    alan_kuzey = tarama_ayar["alan_kuzey_m"]
    alan_dogu = tarama_ayar["alan_dogu_m"]
    merkez_n, merkez_e = merkez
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
    if not (isinstance(tarama_ayar, dict) and isinstance(takip_ayar, dict) and isinstance(ucus_ayar, dict)):
        return False, "'tarama', 'takip' ve 'ucus' bölümleri sözlük olmalı"
    if not isinstance(tarama_ayar.get("aktif"), bool):
        return False, "tarama.aktif eksik/hatalı (bool)"
    for ad in ("irtifa_m", "hiz_mps", "kp_yatay", "kp_dikey", "varis_tolerans_m",
               "alan_kuzey_m", "alan_dogu_m"):
        if not (b.sayi_mi(tarama_ayar.get(ad)) and tarama_ayar[ad] > 0):
            return False, "tarama." + ad + " eksik/hatalı (pozitif sayı)"
    if not (b.sayi_mi(tarama_ayar.get("ortusme_orani")) and 0.0 <= tarama_ayar["ortusme_orani"] < 1.0):
        return False, "tarama.ortusme_orani eksik/hatalı (0 ile 1 arasında sayı)"
    merkez = tarama_ayar.get("merkez_ned")
    if not (isinstance(merkez, list) and len(merkez) == 2 and all(b.sayi_mi(e) for e in merkez)):
        return False, "tarama.merkez_ned [n, e] biçiminde iki sayı olmalı"
    if not (b.tam_sayi_mi(tarama_ayar.get("tespit_onay_adim")) and tarama_ayar["tespit_onay_adim"] > 0):
        return False, "tarama.tespit_onay_adim eksik/hatalı (pozitif tam sayı)"
    noktalar = tarama_ayar.get("noktalar_ned")
    if not (isinstance(noktalar, list) and len(noktalar) > 0):
        return False, "tarama.noktalar_ned eksik/hatalı (boş olmayan liste)"
    for sira, nokta in enumerate(noktalar):
        if not (isinstance(nokta, list) and len(nokta) == 2 and all(b.sayi_mi(e) for e in nokta)):
            return False, "tarama.noktalar_ned[" + str(sira) + "] [n, e] biçiminde iki sayı olmalı"
    if not (b.tam_sayi_mi(tarama_ayar.get("tetik_wp_indeksi")) and 0 <= tarama_ayar["tetik_wp_indeksi"] <= len(noktalar)):
        return False, "tarama.tetik_wp_indeksi 0 ile nokta sayısı arasında tam sayı olmalı"
    for ad in ("takip_irtifasi_m", "irtifa_bant_m"):
        if not (ad in takip_ayar and b.sayi_mi(takip_ayar[ad]) and takip_ayar[ad] > 0):
            return False, "takip." + ad + " eksik/hatalı"
    if not (b.sayi_mi(ucus_ayar.get("maks_yatay_hiz_mps")) and ucus_ayar["maks_yatay_hiz_mps"] > 0):
        return False, "ucus.maks_yatay_hiz_mps eksik/hatalı"
    if tarama_ayar["hiz_mps"] > ucus_ayar["maks_yatay_hiz_mps"]:
        return False, "tarama.hiz_mps, ucus.maks_yatay_hiz_mps değerini aşamaz"
    if tarama_ayar["irtifa_m"] <= takip_ayar["takip_irtifasi_m"] + takip_ayar["irtifa_bant_m"]:
        return False, "tarama.irtifa_m, takip.takip_irtifasi_m + irtifa_bant_m değerinden büyük olmalı"
    return True, "TARAMA_AYARLARI_GECERLI"


def _hiz_sinirla(vn, ve, ucus_ayar):
    if ucus_ayar is not None and b.sayi_mi(ucus_ayar.get("maks_yatay_hiz_mps")):
        maks_hiz = ucus_ayar["maks_yatay_hiz_mps"]
        hiz = math.hypot(vn, ve)
        if hiz > maks_hiz and hiz > 0.0:
            oran = maks_hiz / hiz
            return vn * oran, ve * oran
    return vn, ve


def durum_olustur(tarama_ayar):
    ok, pid = t.pid_olustur()
    if not ok:
        return False, pid
    return True, {
        "durum": "TARAMA" if tarama_ayar["aktif"] else "TAKIP", "gecmis": [],
        "wp_indeks": 0, "tarama_tespit_sayaci": 0, "tetik_gonderildi": False,
        "cipa_n": None, "cipa_e": None, "cipa_t": None,
        "kayip_baslangic": None, "kayip_hedef_irtifa_m": None,
        "kayip_vn": 0.0, "kayip_ve": 0.0,
        "kayip_n": None, "kayip_e": None, "kayip_ref_t": None,
        "son_tespit_t": None, "son_hedef_n": None, "son_hedef_e": None,
        "yeniden_yakalama_sayaci": 0, "inis_onay_baslangic": None,
        "pid": pid,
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


def kayip_yatay_komut(dm, ctx, inis_ayar, takip_ayar, ucus_ayar, kayip_sure):
    """Kayıpta yatay komut: hedefin son/tahmini konumuna (ölü hesap) git; ilk fazda hedef hızını da ekle."""
    ilk_faz = kayip_sure <= inis_ayar["tahmini_takip_suresi_sn"]
    if dm["kayip_n"] is None or dm["kayip_e"] is None:
        if ilk_faz:
            return _hiz_sinirla(dm["kayip_vn"], dm["kayip_ve"], ucus_ayar)
        return 0.0, 0.0
    ref_t = ctx["simdi"] if dm["kayip_ref_t"] is None else dm["kayip_ref_t"]
    gecen = min(max(ctx["simdi"] - ref_t, 0.0), inis_ayar["tahmini_takip_suresi_sn"])
    tahmin_n = dm["kayip_n"] + dm["kayip_vn"] * gecen
    tahmin_e = dm["kayip_e"] + dm["kayip_ve"] * gecen
    ned = ctx["telem"]["ned"]
    vn = takip_ayar["kp_yatay"] * (tahmin_n - ned["x"])
    ve = takip_ayar["kp_yatay"] * (tahmin_e - ned["y"])
    if ilk_faz:
        vn += dm["kayip_vn"]
        ve += dm["kayip_ve"]
    return _hiz_sinirla(vn, ve, ucus_ayar)


def kayba_gec(dm, ctx, inis_ayar, takip_ayar, ucus_ayar, neden, sonuc):
    simdi = ctx["simdi"]
    ok, mesaj = gecis_yap(dm, "KAYIP_KURTARMA", simdi, neden)
    if not ok:
        return False, mesaj
    dm["kayip_baslangic"] = simdi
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
    dm["kayip_ref_t"] = simdi if dm["son_tespit_t"] is None else dm["son_tespit_t"]
    dm["yeniden_yakalama_sayaci"] = 0
    dm["inis_onay_baslangic"] = None
    t.pid_sifirla(dm["pid"])
    sonuc["vn"], sonuc["ve"] = kayip_yatay_komut(dm, ctx, inis_ayar, takip_ayar, ucus_ayar, 0.0)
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
    dm["inis_onay_baslangic"] = None
    t.pid_sifirla(dm["pid"])
    ok, cipa_mesaj = cipa_sifirla(dm)
    if not ok:
        return False, cipa_mesaj
    sonuc["gecis_mesaji"] = mesaj
    sonuc["neden"] = neden
    return True, mesaj


def takip_komutu(dm, ctx, takip_ayar, ucus_ayar, sonuc):
    maks_hiz = None if ucus_ayar is None else ucus_ayar["maks_yatay_hiz_mps"]
    ok, komut = t.takip_hizi_hesapla(
        ctx["hata"], ctx["kestirim"], ctx["telem"], takip_ayar,
        dm["pid"], ctx["olcum_zaman"], maks_hiz,
    )
    if not ok:
        return False, "TAKIP_HIZI_HATASI: " + str(komut)
    sonuc["vn"] = komut["vn"]
    sonuc["ve"] = komut["ve"]
    sonuc["vd"] = komut["vd"]
    etiket = "ALCALIYOR" if komut.get("alcaliyor") else "TAKIP"
    sonuc["neden"] = etiket + " hedef_hiz=" + str(round(ctx["kestirim"]["hedef_hiz_mps"], _ONDALIK))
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
        sonuc["vn"] = vn
        sonuc["ve"] = ve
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
                vn = takip_ayar["kp_yatay"] * (hedef_n + ff_n * kacirma_sn - ned["x"]) + ff_n
                ve = takip_ayar["kp_yatay"] * (hedef_e + ff_e * kacirma_sn - ned["y"]) + ff_e
                sonuc["vn"], sonuc["ve"] = _hiz_sinirla(vn, ve, ucus_ayar)
            else:
                sonuc["vn"], sonuc["ve"] = _hiz_sinirla(ff_n, ff_e, ucus_ayar)
            sonuc["vd"] = 0.0
            sonuc["neden"] = "TAKIP_KACIRMA_TOLERANSI(" + str(round(kacirma_sn, _ONDALIK)) + " sn)"
            return True, "TAKIP_KACIRMA_TOLERANSI"
        ok, mesaj = kayba_gec(dm, ctx, inis_ayar, takip_ayar, ucus_ayar, "HEDEF_YOK", sonuc)
        return ok, mesaj

    dm["son_tespit_t"] = simdi
    ok, komut = takip_komutu(dm, ctx, takip_ayar, ucus_ayar, sonuc)
    if not ok:
        return False, komut
    alcakta = ctx["telem"]["irtifa_m"] <= takip_ayar["takip_irtifasi_m"] + takip_ayar["irtifa_bant_m"]
    if alcakta and ctx["hata"]["yatay_mesafe_m"] <= takip_ayar["takip_yatay_tolerans_m"]:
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
            dm["inis_onay_baslangic"] = None
            t.pid_sifirla(dm["pid"])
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
    kayip_vn, kayip_ve = kayip_yatay_komut(dm, ctx, inis_ayar, takip_ayar, ucus_ayar, kayip_sure)
    if kayip_sure <= inis_ayar["tahmini_takip_suresi_sn"]:
        sonuc["vn"] = kayip_vn
        sonuc["ve"] = kayip_ve
        sonuc["vd"] = 0.0
        sonuc["neden"] = "TAHMINI_TAKIP(" + str(round(kayip_sure, _ONDALIK)) + " sn)"
    elif kayip_sure <= inis_ayar["arama_timeout_sn"]:
        sonuc["vn"] = kayip_vn
        sonuc["ve"] = kayip_ve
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
    simdi = ctx["simdi"]
    if not ctx["tespit_var"]:
        return kayba_gec(dm, ctx, inis_ayar, takip_ayar, ucus_ayar, "SON_ORTALAMADA_HEDEF_YOK", sonuc)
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

    hata = ctx["hata"]
    yatay = hata["yatay_mesafe_m"]
    irtifa = ctx["telem"]["irtifa_m"]
    hedef_irtifa = inis_ayar["son_yaklasma_irtifasi_m"]

    maks_hiz = None if ucus_ayar is None else ucus_ayar["maks_yatay_hiz_mps"]
    ok, pid_sonuc = t.pid_hesapla(
        dm["pid"], hata["hata_n_m"], hata["hata_e_m"], ctx["olcum_zaman"],
        kp=inis_ayar["son_kp_yatay"], ki=inis_ayar["son_ki_yatay"], kd=inis_ayar["son_kd_yatay"],
        i_maks=inis_ayar["son_i_maks_mps"], d_alpha=takip_ayar["d_filtre_alpha"],
        olu_bant=inis_ayar["son_olu_bant_m"],
        min_dt=takip_ayar["kestirici_min_dt_sn"], sifirla_dt=takip_ayar["kestirici_sifirlama_dt_sn"],
        ff_n=0.0, ff_e=0.0, maks_hiz=maks_hiz,
    )

    if not ok:
        return False, "SON_ORTALAMA_PID_HATASI: " + str(pid_sonuc)
    sonuc["vn"] = pid_sonuc["vn"]
    sonuc["ve"] = pid_sonuc["ve"]

    dur_ortala = False
    if irtifa > hedef_irtifa and yatay > inis_ayar["son_alcalma_hata_m"]:
        sonuc["vd"] = 0.0
        dur_ortala = True
    elif irtifa > hedef_irtifa + inis_ayar["son_irtifa_bant_m"]:
        sonuc["vd"] = min(inis_ayar["son_alcalma_hizi_mps"],
                          inis_ayar["son_kp_dikey"] * (irtifa - hedef_irtifa))
    else:
        sonuc["vd"] = inis_ayar["son_kp_dikey"] * (irtifa - hedef_irtifa)

    drone_hizi = math.hypot(ctx["telem"]["ned"]["vx"], ctx["telem"]["ned"]["vy"])
    kosul = (irtifa <= hedef_irtifa + inis_ayar["son_irtifa_bant_m"]
             and yatay <= inis_ayar["inis_yatay_tolerans_m"]
             and drone_hizi <= inis_ayar["inis_maks_drone_hizi_mps"])
    if not kosul:
        dm["inis_onay_baslangic"] = None
        etiket = "SON_ORTALAMA_DUR_ORTALA" if dur_ortala else "SON_ORTALAMA"
        sonuc["neden"] = etiket + "(h=" + str(round(irtifa, _ONDALIK)) + ", v=" + str(round(drone_hizi, _ONDALIK)) + ")"
        return True, "SON_ORTALAMA_ADIMI_TAMAM"
    if dm["inis_onay_baslangic"] is None:
        dm["inis_onay_baslangic"] = simdi
    sonuc["neden"] = "INIS_ONAY_BIRIKIYOR(" + str(round(simdi - dm["inis_onay_baslangic"], _ONDALIK)) + " sn)"
    if simdi - dm["inis_onay_baslangic"] >= inis_ayar["inis_onay_suresi_sn"]:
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


def durum_adimi_isle(dm, tespit_var, hata_ned, olcum_ned, kestirim, telem, simdi,
                     inis_ayar, takip_ayar, tarama_ayar, ucus_ayar=None, olcum_zaman=None, yeni_kare=True):
    if not isinstance(tespit_var, bool):
        return False, "DURUM_GECERSIZ_GIRDI: tespit_var"
    if not b.sayi_mi(simdi):
        return False, "DURUM_GECERSIZ_GIRDI: simdi"
    if not (isinstance(telem, dict) and b.sayi_mi(telem.get("irtifa_m")) and isinstance(telem.get("ned"), dict)):
        return False, "DURUM_GECERSIZ_GIRDI: telem"
    if tespit_var:
        if not (isinstance(hata_ned, dict) and b.sayi_mi(hata_ned.get("yatay_mesafe_m"))):
            return False, "DURUM_GECERSIZ_GIRDI: hata_ned"
        if not (isinstance(olcum_ned, tuple) and all(b.sayi_mi(e) for e in olcum_ned)):
            return False, "DURUM_GECERSIZ_GIRDI: olcum_ned"
        if not isinstance(kestirim, dict):
            return False, "DURUM_GECERSIZ_GIRDI: kestirim"
        dm["son_hedef_n"] = olcum_ned[0]
        dm["son_hedef_e"] = olcum_ned[1]

    ctx = {"tespit_var": tespit_var, "hata": hata_ned, "olcum": olcum_ned, "kestirim": kestirim,
           "telem": telem, "simdi": simdi, "olcum_zaman": simdi if olcum_zaman is None else olcum_zaman,
           "yeni_kare": bool(yeni_kare)}
    sonuc = {"durum": dm["durum"], "vn": 0.0, "ve": 0.0, "vd": 0.0, "inis_hazir": False,
             "rtl_gerekli": False, "neden": "", "gecis_mesaji": "", "tetik_gonder": False, "tarama_olayi": ""}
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
    return True, sonuc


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
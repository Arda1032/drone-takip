# -*- coding: utf-8 -*-
"""
durum_makinesi.py - TARAMA / TAKIP / KAYIP_KURTARMA / SON_ORTALAMA / INIS durum yönetimi,
çift kriterli platform durma tespiti, MERKEZ_SABIT_KARE sayacı ve LAND + disarm doğrulaması.
Tüm yatay komutlar MAV_FRAME_BODY_NED (ileri, sag) ekseninde üretilir.
"""

import math
import os
import time
import xml.etree.ElementTree as ET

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


_DUNYA_YARICAP_M = 6378137.0


def rota_lat_lon_ned_cevir(rota_lat_lon, home_lat, home_lon):
    """Elle girilen [[lat, lon], ...] listesini Home (lat, lon) referansına göre NED [[N, E], ...] metreye çevirir."""
    if not (b.sayi_mi(home_lat) and b.sayi_mi(home_lon)):
        return False, "tarama.home_lat ve home_lon sonlu sayı olmalı"
    if not isinstance(rota_lat_lon, (list, tuple)) or len(rota_lat_lon) == 0:
        return False, "tarama.rota en az bir [lat, lon] noktası içermeli"

    cos_lat = math.cos(math.radians(home_lat))
    noktalar = []
    for indeks, nokta in enumerate(rota_lat_lon):
        if not (isinstance(nokta, (list, tuple)) and len(nokta) == 2
                and b.sayi_mi(nokta[0]) and b.sayi_mi(nokta[1])):
            return False, "tarama.rota[" + str(indeks) + "] geçerli [lat, lon] olmalı"
        n_m = math.radians(nokta[0] - home_lat) * _DUNYA_YARICAP_M
        e_m = math.radians(nokta[1] - home_lon) * _DUNYA_YARICAP_M * cos_lat
        noktalar.append([round(n_m, _ONDALIK), round(e_m, _ONDALIK)])
    return True, noktalar


def rota_mesafeleri_hesapla(noktalar_ned):
    """Ardışık waypointler arası mesafeleri, 2. tur dönüş mesafesini ve 1 tur toplamını hesaplar."""
    segmentler = []
    toplam = 0.0
    for i in range(len(noktalar_ned) - 1):
        n1, e1 = noktalar_ned[i]
        n2, e2 = noktalar_ned[i + 1]
        mesafe = math.hypot(n2 - n1, e2 - e1)
        segmentler.append({"kimden": i + 1, "kime": i + 2, "mesafe_m": round(mesafe, _ONDALIK)})
        toplam += mesafe
    donus_m = 0.0
    if len(noktalar_ned) >= 2:
        n_son, e_son = noktalar_ned[-1]
        n_ilk, e_ilk = noktalar_ned[0]
        donus_m = round(math.hypot(n_ilk - n_son, e_ilk - e_son), _ONDALIK)
    return {
        "segmentler": segmentler,
        "tur_toplam_m": round(toplam, _ONDALIK),
        "donus_mesafe_m": donus_m,
    }


def sdf_model_merkezleri_oku(sdf_yolu):
    """SDF dosyasındaki tüm <model> etiketlerinin <pose> değerlerini okuyup Gazebo ENU -> ArduPilot NED'e çevirir."""
    if not isinstance(sdf_yolu, str) or not os.path.isfile(sdf_yolu):
        return False, "SDF_BULUNAMADI: " + str(sdf_yolu)
    try:
        agac = ET.parse(sdf_yolu)
        kok = agac.getroot()
    except (ET.ParseError, OSError) as hata:
        return False, "SDF_OKUNAMADI: " + str(hata)

    modeller = {}
    for model in kok.findall(".//model"):
        ad = model.attrib.get("name")
        pose_el = model.find("pose")
        if not ad or pose_el is None or not pose_el.text:
            continue
        parcalar = pose_el.text.strip().split()
        if len(parcalar) < 3:
            continue
        try:
            enu_x = float(parcalar[0])
            enu_y = float(parcalar[1])
            enu_z = float(parcalar[2])
        except ValueError:
            continue
        # Gazebo ENU (x=Doğu, y=Kuzey) -> ArduPilot NED (n=Kuzey, e=Doğu)
        modeller[ad] = {"n": enu_y, "e": enu_x, "enu_x": enu_x, "enu_y": enu_y, "z": enu_z}
    return True, modeller


def hedefleri_dogrula(hedefler):
    """Çoklu hedef modunda kullanılacak HEDEFLER listesini doğrular."""
    if not isinstance(hedefler, (list, tuple)) or len(hedefler) == 0:
        return False, "tarama.hedefler en az bir hedef sözlüğü içermeli"
    gorulen_adlar = set()
    for indeks, hedef in enumerate(hedefler):
        if not isinstance(hedef, dict):
            return False, "tarama.hedefler[" + str(indeks) + "] sözlük olmalı"
        ad = hedef.get("ad")
        if not isinstance(ad, str) or not ad.strip():
            return False, "tarama.hedefler[" + str(indeks) + "].ad boş olmayan metin olmalı"
        if ad in gorulen_adlar:
            return False, "tarama.hedefler içinde tekrarlanan hedef adı: " + ad
        gorulen_adlar.add(ad)
        kose = hedef.get("kose_sayisi", 4)
        if not (b.tam_sayi_mi(kose) and kose >= 3):
            return False, "tarama.hedefler[" + ad + "].kose_sayisi >= 3 tam sayı olmalı"
        araliklar = hedef.get("hsv_araliklari")
        if not isinstance(araliklar, (list, tuple)) or len(araliklar) == 0:
            return False, "tarama.hedefler[" + ad + "].hsv_araliklari en az bir [alt, ust] çifti içermeli"
        for cift in araliklar:
            if not (isinstance(cift, (list, tuple)) and len(cift) == 2):
                return False, "tarama.hedefler[" + ad + "].hsv_araliklari çiftleri [alt, ust] olmalı"
            alt, ust = cift
            if not (isinstance(alt, (list, tuple)) and len(alt) == 3
                    and isinstance(ust, (list, tuple)) and len(ust) == 3
                    and all(b.sayi_mi(v) for v in alt) and all(b.sayi_mi(v) for v in ust)):
                return False, "tarama.hedefler[" + ad + "].hsv_araliklari 3 elemanlı sayısal HSV olmalı"
    return True, "HEDEFLER_GECERLI"


def tarama_ayar_dogrula(tarama_ayar, takip_ayar, ucus_ayar):
    kontroller = [
        (0.0 < tarama_ayar["hiz_mps"] <= ucus_ayar["maks_yatay_hiz_mps"],
         "tarama.hiz_mps, maks_yatay_hiz_mps değerini aşamaz"),
        (tarama_ayar["irtifa_m"] > takip_ayar["takip_irtifasi_m"] + takip_ayar["irtifa_ust_bant_m"],
         "tarama.irtifa_m > takip_irtifasi_m + irtifa_ust_bant_m olmalı"),
        (b.tam_sayi_mi(tarama_ayar.get("tespit_onay_adim")) and tarama_ayar["tespit_onay_adim"] > 0,
         "tespit_onay_adim pozitif tam sayı olmalı"),
        (b.tam_sayi_mi(tarama_ayar.get("tetik_wp_indeksi")) and tarama_ayar["tetik_wp_indeksi"] >= 0,
         "tetik_wp_indeksi negatif olmayan tam sayı olmalı"),
        (b.tam_sayi_mi(tarama_ayar.get("maks_tur", 2)) and tarama_ayar.get("maks_tur", 2) > 0,
         "maks_tur pozitif tam sayı olmalı"),
        (b.sayi_mi(tarama_ayar.get("wp_bekleme_sn", 0.0)) and tarama_ayar.get("wp_bekleme_sn", 0.0) >= 0.0,
         "wp_bekleme_sn negatif olmayan sayı olmalı"),
        (0.0 < tarama_ayar.get("guided_inis_irtifa_m", 0.32) < 1.0,
         "guided_inis_irtifa_m (0, 1) aralığında olmalı"),
        (0.0 < tarama_ayar.get("guided_inis_hizi_mps", 0.4) <= ucus_ayar["maks_alcalma_hizi_mps"],
         "guided_inis_hizi_mps, maks_alcalma_hizi_mps değerini aşamaz"),
        (b.sayi_mi(tarama_ayar.get("guided_yerde_bekleme_sn", 1.5)) and tarama_ayar.get("guided_yerde_bekleme_sn", 1.5) >= 0.0,
         "guided_yerde_bekleme_sn negatif olmayan sayı olmalı"),
        (0.0 < tarama_ayar.get("guided_kalkis_hizi_mps", 1.5) <= ucus_ayar["maks_yukselme_hizi_mps"],
         "guided_kalkis_hizi_mps, maks_yukselme_hizi_mps değerini aşamaz"),
    ]
    for kosul, mesaj in kontroller:
        if not kosul:
            return False, "tarama tutarsız: " + mesaj
    if tarama_ayar.get("aktif"):
        ok, mesaj = rota_lat_lon_ned_cevir(
            tarama_ayar.get("rota"), tarama_ayar.get("home_lat"), tarama_ayar.get("home_lon")
        )
        if not ok:
            return False, "tarama tutarsız: " + str(mesaj)
    if tarama_ayar.get("coklu_hedef_modu") and "hedefler" in tarama_ayar:
        ok, mesaj = hedefleri_dogrula(tarama_ayar.get("hedefler"))
        if not ok:
            return False, "tarama tutarsız: " + str(mesaj)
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
        "wp_indeks": 0, "tur": 1, "wp_bekleme_baslangic": None,
        "kirmizi_sayac": 0, "mavi_sayac": 0,
        "kirmizi_bulundu": False, "mavi_bulundu": False,
        "kirmizi_konum_ned": None, "mavi_konum_ned": None,
        "gorev_sonucu": None,
        "tarama_tespit_sayaci": 0, "tetik_gonderildi": False,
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


def adim_coklu_tarama(dm, telem, coklu_tespit, simdi, yeni_kare, tarama_ayar, konumlar_ned=None):
    """
    2 turluk kırmızı+mavi kare taraması + her waypointte 3 sn hover bekleme.
    - İki kare de onaylanırsa -> bitti=True, gorev_sonucu="BAŞARILI" (RTL)
    - 2 tur bitip biri veya hiçbiri bulunamazsa -> bitti=True, gorev_sonucu="KISMİ" (RTL)
    """
    noktalar = tarama_ayar["noktalar_ned"]
    toplam_wp = len(noktalar)
    if toplam_wp == 0:
        return False, "COKLU_TARAMA_ROTA_BOS"
    maks_tur = tarama_ayar.get("maks_tur", 2)
    bekleme_sn = tarama_ayar.get("wp_bekleme_sn", 3.0)
    onay_adim = tarama_ayar["tespit_onay_adim"]

    olaylar = []
    if isinstance(coklu_tespit, dict):
        for renk in ("kirmizi", "mavi"):
            if dm[renk + "_bulundu"]:
                continue
            hedef = coklu_tespit.get(renk)
            if isinstance(hedef, dict) and hedef.get("bulundu"):
                if yeni_kare:
                    dm[renk + "_sayac"] += 1
                if dm[renk + "_sayac"] >= onay_adim:
                    dm[renk + "_bulundu"] = True
                    if isinstance(konumlar_ned, dict) and konumlar_ned.get(renk) is not None:
                        dm[renk + "_konum_ned"] = konumlar_ned[renk]
                    olaylar.append("HEDEF_BULUNDU(" + renk.upper() + "_KARE)")
            else:
                dm[renk + "_sayac"] = 0

    sonuc = {
        "durum": "TARAMA",
        "tur": dm["tur"], "maks_tur": maks_tur,
        "wp_no": dm["wp_indeks"] + 1, "toplam_wp": toplam_wp,
        "ileri": 0.0, "sag": 0.0,
        "vd": tarama_ayar["kp_dikey"] * (telem["irtifa_m"] - tarama_ayar["irtifa_m"]),
        "bitti": False, "rtl_gerekli": False, "gorev_sonucu": None,
        "kirmizi_bulundu": dm["kirmizi_bulundu"], "mavi_bulundu": dm["mavi_bulundu"],
        "neden": "", "olaylar": olaylar,
    }

    if dm["kirmizi_bulundu"] and dm["mavi_bulundu"]:
        dm["gorev_sonucu"] = "BAŞARILI"
        olaylar.append("IKI_HEDEF_BULUNDU_RTL")
        sonuc["bitti"] = True
        sonuc["rtl_gerekli"] = True
        sonuc["gorev_sonucu"] = "BAŞARILI"
        sonuc["vd"] = 0.0
        sonuc["neden"] = (
            "TUR " + str(dm["tur"]) + "/" + str(maks_tur)
            + " | WP " + str(dm["wp_indeks"] + 1) + "/" + str(toplam_wp)
            + " IKI_HEDEF_TAMAM -> RTL"
        )
        return True, sonuc

    hedef_n, hedef_e = noktalar[dm["wp_indeks"]]
    hata_n = hedef_n - telem["ned"]["x"]
    hata_e = hedef_e - telem["ned"]["y"]
    mesafe = math.hypot(hata_n, hata_e)
    etiket = "TUR " + str(dm["tur"]) + "/" + str(maks_tur) + " | WP " + str(dm["wp_indeks"] + 1) + "/" + str(toplam_wp)

    if dm["wp_bekleme_baslangic"] is not None or mesafe <= tarama_ayar["varis_tolerans_m"]:
        if dm["wp_bekleme_baslangic"] is None:
            dm["wp_bekleme_baslangic"] = simdi
            olaylar.append(etiket + " VARILDI (" + str(round(bekleme_sn, 1)) + " sn bekleme)")
        gecen = simdi - dm["wp_bekleme_baslangic"]
        if gecen < bekleme_sn:
            sonuc["neden"] = (
                etiket + " BEKLEME(" + str(round(gecen, 1)) + "/" + str(round(bekleme_sn, 1)) + " sn)"
            )
            return True, sonuc

        dm["wp_bekleme_baslangic"] = None
        olaylar.append(etiket + " TAMAM")
        dm["wp_indeks"] += 1
        if dm["wp_indeks"] >= toplam_wp:
            if dm["tur"] < maks_tur:
                dm["tur"] += 1
                dm["wp_indeks"] = 0
                yeni_etiket = "TUR " + str(dm["tur"]) + "/" + str(maks_tur)
                olaylar.append(yeni_etiket + " BASLADI")
                sonuc["tur"] = dm["tur"]
                sonuc["wp_no"] = 1
                sonuc["neden"] = yeni_etiket + " | WP 1/" + str(toplam_wp) + " BASLADI"
                return True, sonuc

            dm["gorev_sonucu"] = "KISMİ"
            olaylar.append("2_TUR_BITTI_KISMI_RTL")
            sonuc["bitti"] = True
            sonuc["rtl_gerekli"] = True
            sonuc["gorev_sonucu"] = "KISMİ"
            sonuc["vd"] = 0.0
            sonuc["neden"] = etiket + " 2_TUR_TAMAMLANDI -> KISMİ (RTL)"
            return True, sonuc

        sonuc["wp_no"] = dm["wp_indeks"] + 1
        sonuc["neden"] = "TUR " + str(dm["tur"]) + "/" + str(maks_tur) + " | WP " + str(sonuc["wp_no"]) + "/" + str(toplam_wp) + " GECIS"
        return True, sonuc

    vn = tarama_ayar["kp_yatay"] * hata_n
    ve = tarama_ayar["kp_yatay"] * hata_e
    hiz = math.hypot(vn, ve)
    if hiz > tarama_ayar["hiz_mps"]:
        oran = tarama_ayar["hiz_mps"] / hiz
        vn = vn * oran
        ve = ve * oran
    sonuc["ileri"], sonuc["sag"] = t.ned_den_govdeye(vn, ve, telem["yaw_rad"])
    sonuc["neden"] = etiket + " mesafe=" + str(round(mesafe, 2)) + "m"
    return True, sonuc


def coklu_gorev_olustur(tarama_ayar, takip_ayar, hedefler):
    """Çoklu hedef tarama + ara hedeflere GUIDED iniş/kalkış + son hedefe LAND durum makinesini kurar."""
    ok, mesaj = hedefleri_dogrula(hedefler)
    if not ok:
        return False, mesaj
    ok, pid_cifti = t.pid_cifti_olustur(takip_ayar)
    if not ok:
        return False, pid_cifti
    hedef_adlari = [h["ad"] for h in hedefler]
    hedef_etiketleri = {h["ad"]: h.get("etiket", h["ad"].upper()) for h in hedefler}
    return True, {
        "durum": "TARAMA",
        "gecmis": [],
        "hedefler": hedef_adlari,
        "hedef_etiketleri": hedef_etiketleri,
        "tamamlanan": [],
        "hedef_konumlari_ned": {},
        "hedef_raporlari": {},
        "kayitli_hedefler": {},
        "hedefe_git_ad": None,
        "hedefe_git_varis_t": None,
        "tarama_sayaclari": {ad: 0 for ad in hedef_adlari},
        "aktif_hedef": None,
        "wp_indeks": 0,
        "son_tamamlanan_wp": None,
        "donus_wp_indeks": 0,
        "tur": 1,
        "wp_bekleme_baslangic": None,
        "merkez_sayaci": 0,
        "son_tespit_t": None,
        "son_hedef_n": None,
        "son_hedef_e": None,
        "kayip_baslangic": None,
        "kayip_hedef_irtifa_m": None,
        "yeniden_yakalama_sayaci": 0,
        "guided_inis_baslangic": None,
        "guided_bekleme_baslangic": None,
        "gorev_sonucu": None,
        "pid": pid_cifti,
    }


def _coklu_gecis(cg, yeni, simdi, mesaj, olaylar):
    eski = cg["durum"]
    cg["durum"] = yeni
    t.pid_cifti_sifirla(cg["pid"])
    cg["merkez_sayaci"] = 0
    cg["gecmis"].append({"zaman": simdi, "kimden": eski, "kime": yeni, "mesaj": mesaj})
    metin = eski + " -> " + yeni + " (" + mesaj + ")"
    olaylar.append(metin)
    return metin


def _noktaya_git_komutu(hedef_n, hedef_e, hedef_irtifa_m, telem, tarama_ayar):
    hata_n = hedef_n - telem["ned"]["x"]
    hata_e = hedef_e - telem["ned"]["y"]
    mesafe = math.hypot(hata_n, hata_e)
    vd = tarama_ayar["kp_dikey"] * (telem["irtifa_m"] - hedef_irtifa_m)
    vn = tarama_ayar["kp_yatay"] * hata_n
    ve = tarama_ayar["kp_yatay"] * hata_e
    hiz = math.hypot(vn, ve)
    if hiz > tarama_ayar["hiz_mps"] and hiz > 0.0:
        oran = tarama_ayar["hiz_mps"] / hiz
        vn *= oran
        ve *= oran
    ileri, sag = t.ned_den_govdeye(vn, ve, telem["yaw_rad"])
    return ileri, sag, vd, mesafe


def _hedef_tespiti_al(coklu_tespit, hedef_adi):
    if not isinstance(coklu_tespit, dict):
        return None
    hedefler_dict = coklu_tespit.get("hedefler")
    if isinstance(hedefler_dict, dict):
        hd = hedefler_dict.get(hedef_adi)
        if isinstance(hd, dict) and hd.get("bulundu"):
            return hd
    return None


def coklu_gorev_adimi(cg, telem, coklu_tespit, simdi, yeni_kare, tarama_ayar, takip_ayar,
                      inis_ayar, ucus_ayar, kamera_ic, konumlar_ned=None, olcum_zaman=None):
    """
    Çoklu hedef otonom görev adımı:
    - TARAMA: ROTA üzerinde 2 tur (her WP'de 3 sn bekleme). Tamamlanmamış bir hedef
      tespit_onay_adim kare görülünce HEDEF_INIS'e geçer.
    - HEDEF_INIS: Aktif hedefe PID_X/PID_Y ile görsel iniş (~1 m ortalı).
      * Son hedefse -> SON_INIS (bitti=True, son_inis_hazir=True, gorev_sonucu="BAŞARILI", RTL YOK).
      * Daha hedef varsa -> GUIDED_INIS (disarm olmadan temas + kısa bekleme).
    - HEDEF_KAYIP: Aktif hedef kaybolursa yükselerek arama; bulunamazsa GUIDED_KALKIS -> ROTA_DONUS.
    - GUIDED_INIS: GUIDED modda disarm olmadan yere temas + guided_yerde_bekleme_sn bekleme -> GUIDED_KALKIS.
    - GUIDED_KALKIS: GUIDED modda tarama irtifasına (15 m) tırmanış -> ROTA_DONUS.
    - ROTA_DONUS: Son kalınan waypoint'e dönüş -> TARAMA (tamamlanan hedefler bir daha seçilmez).
    - 2 tur bittiğinde tüm hedefler tamamlanmadıysa -> BITTI (rtl_gerekli=True, gorev_sonucu="KISMİ").
    """
    noktalar = tarama_ayar["noktalar_ned"]
    toplam_wp = len(noktalar)
    if toplam_wp == 0:
        return False, "COKLU_GOREV_ROTA_BOS"
    maks_tur = tarama_ayar.get("maks_tur", 2)
    bekleme_sn = tarama_ayar.get("wp_bekleme_sn", 3.0)
    onay_adim = tarama_ayar["tespit_onay_adim"]
    zaman_pid = simdi if olcum_zaman is None else olcum_zaman
    irtifa = telem["irtifa_m"]

    olaylar = []
    sonuc = {
        "durum": cg["durum"],
        "tur": cg["tur"], "maks_tur": maks_tur,
        "wp_no": min(cg["wp_indeks"] + 1, toplam_wp), "toplam_wp": toplam_wp,
        "aktif_hedef": cg["aktif_hedef"],
        "tamamlanan": list(cg["tamamlanan"]),
        "toplam_hedef": len(cg["hedefler"]),
        "ileri": 0.0, "sag": 0.0, "vd": 0.0,
        "bitti": False, "ara_inis_hazir": False, "son_inis_hazir": False, "rtl_gerekli": False,
        "gorev_sonucu": cg["gorev_sonucu"],
        "merkez_sayaci": cg["merkez_sayaci"],
        "hata_px": None,
        "pid": _bos_pid_ozet(),
        "gecis_mesaji": "",
        "neden": "",
        "olaylar": olaylar,
    }

    durum = cg["durum"]
    wp_etiket = "TUR " + str(cg["tur"]) + "/" + str(maks_tur) + " | WP " + str(min(cg["wp_indeks"] + 1, toplam_wp)) + "/" + str(toplam_wp)

    if durum == "TARAMA":
        drone_n, drone_e = telem["ned"]["x"], telem["ned"]["y"]

        def _hedef_uzaklik(ad_k, hd_k):
            if isinstance(konumlar_ned, dict) and konumlar_ned.get(ad_k) is not None:
                kn, ke = konumlar_ned[ad_k]
                return math.hypot(kn - drone_n, ke - drone_e), "m"
            return math.hypot(hd_k["u"] - kamera_ic["cx"], hd_k["v"] - kamera_ic["cy"]), "px"

        adaylar = []
        gorunen_onaysiz = []
        for ad in cg["hedefler"]:
            if ad in cg["tamamlanan"]:
                cg["tarama_sayaclari"][ad] = 0
                continue
            hd = _hedef_tespiti_al(coklu_tespit, ad)
            if hd is not None:
                if yeni_kare:
                    cg["tarama_sayaclari"][ad] += 1
                uzaklik, birim = _hedef_uzaklik(ad, hd)
                if cg["tarama_sayaclari"][ad] >= onay_adim:
                    adaylar.append((uzaklik, birim, ad, hd))
                else:
                    gorunen_onaysiz.append((uzaklik, birim, ad, hd))
            else:
                cg["tarama_sayaclari"][ad] = 0

        if adaylar:
            adaylar.sort(key=lambda x: x[0])
            en_yakin_onayli = adaylar[0]
            # Aynı karede daha yakın ama henüz onay sayacını doldurmamış bir hedef varsa 1-2 kare bekle
            daha_yakin_bekleyen = [
                g_a for g_a in gorunen_onaysiz
                if g_a[1] == en_yakin_onayli[1] and g_a[0] < en_yakin_onayli[0]
            ]
            if not daha_yakin_bekleyen:
                uzaklik, birim, secilen_ad, hd = en_yakin_onayli
                cg["aktif_hedef"] = secilen_ad
                if cg["wp_bekleme_baslangic"] is not None:
                    cg["donus_wp_indeks"] = cg["wp_indeks"]
                elif cg["son_tamamlanan_wp"] is not None:
                    cg["donus_wp_indeks"] = cg["son_tamamlanan_wp"]
                else:
                    cg["donus_wp_indeks"] = cg["wp_indeks"]
                cg["son_tespit_t"] = simdi
                cg["hedef_raporlari"][secilen_ad] = {
                    "ad": secilen_ad,
                    "etiket": cg["hedef_etiketleri"].get(secilen_ad, secilen_ad),
                    "tur": cg["tur"],
                    "wp_no": cg["wp_indeks"] + 1,
                    "kilit_t": simdi,
                    "inildi": False,
                    "inis_t": None,
                    "kilit_inis_sure_sn": None,
                    "inis_ned": None,
                    "landed_state_adi": None,
                }
                if isinstance(konumlar_ned, dict) and konumlar_ned.get(secilen_ad) is not None:
                    cg["son_hedef_n"], cg["son_hedef_e"] = konumlar_ned[secilen_ad]
                    cg["hedef_konumlari_ned"][secilen_ad] = konumlar_ned[secilen_ad]
                cg["kayitli_hedefler"].pop(secilen_ad, None)
                # Aynı karede görünen diğer tamamlanmamış hedeflerin konumunu kaydet (iniş+kalkış sonrası direkt gidilecek)
                for diger_ad in cg["hedefler"]:
                    if diger_ad == secilen_ad or diger_ad in cg["tamamlanan"]:
                        continue
                    if _hedef_tespiti_al(coklu_tespit, diger_ad) is not None and isinstance(konumlar_ned, dict) and konumlar_ned.get(diger_ad) is not None:
                        dn, de = konumlar_ned[diger_ad]
                        cg["kayitli_hedefler"][diger_ad] = {
                            "n": dn, "e": de, "tur": cg["tur"], "wp_no": cg["wp_indeks"] + 1,
                        }
                        olaylar.append(
                            "DIGER_HEDEF_KONUM_KAYDEDILDI(" + diger_ad + ", NED=("
                            + str(round(dn, 2)) + ", " + str(round(de, 2)) + "))"
                        )
                for ad in cg["hedefler"]:
                    cg["tarama_sayaclari"][ad] = 0
                etiket = cg["hedef_etiketleri"].get(secilen_ad, secilen_ad)
                coklu_not = (
                    ", " + str(len(adaylar)) + " adaydan en yakini=" + str(round(uzaklik, 2)) + birim
                    if len(adaylar) > 1
                    else ", mesafe=" + str(round(uzaklik, 2)) + birim
                )
                gecis = _coklu_gecis(
                    cg, "HEDEF_INIS", simdi,
                    "HEDEF_BULUNDU(" + etiket + coklu_not + ", " + str(onay_adim) + " kare ardisik, PID_SIFIRLANDI, donus=WP" + str(cg["donus_wp_indeks"] + 1) + ")",
                    olaylar,
                )
                sonuc["gecis_mesaji"] = gecis
                sonuc["durum"] = cg["durum"]
                sonuc["aktif_hedef"] = secilen_ad

                hata_x_px = hd["u"] - kamera_ic["cx"]
                hata_y_px = hd["v"] - kamera_ic["cy"]
                sonuc["hata_px"] = {
                    "hata_x_px": hata_x_px, "hata_y_px": hata_y_px,
                    "piksel_hatasi_px": math.hypot(hata_x_px, hata_y_px),
                }
                kest_statik = {"hedef_vn": 0.0, "hedef_ve": 0.0, "ff_hazir": False}
                ok, komut = t.takip_hizi_hesapla(
                    hata_x_px, hata_y_px, kest_statik, telem, takip_ayar, cg["pid"], zaman_pid,
                    hedef_irtifa_m=inis_ayar["son_yaklasma_irtifasi_m"],
                    yeni_kare=bool(yeni_kare),
                    alcalma_hizi_mps=takip_ayar["alcalma_hizi_mps"],
                )
                if not ok:
                    return False, "TAKIP_HIZI_HATASI: " + str(komut)
                ileri, sag = _hiz_sinirla(komut["ileri"], komut["sag"], ucus_ayar)
                sonuc["ileri"], sonuc["sag"], sonuc["vd"] = ileri, sag, komut["vd"]
                sonuc["pid"] = komut["pid"]
                sonuc["neden"] = "HEDEF_INIS(" + secilen_ad + ") BASLADI"
                return True, sonuc

        hedef_n, hedef_e = noktalar[cg["wp_indeks"]]
        hata_n = hedef_n - telem["ned"]["x"]
        hata_e = hedef_e - telem["ned"]["y"]
        mesafe = math.hypot(hata_n, hata_e)
        sonuc["vd"] = tarama_ayar["kp_dikey"] * (irtifa - tarama_ayar["irtifa_m"])

        if cg["wp_bekleme_baslangic"] is not None or mesafe <= tarama_ayar["varis_tolerans_m"]:
            if cg["wp_bekleme_baslangic"] is None:
                cg["wp_bekleme_baslangic"] = simdi
                olaylar.append(wp_etiket + " VARILDI (" + str(round(bekleme_sn, 1)) + " sn bekleme)")
            gecen = simdi - cg["wp_bekleme_baslangic"]
            if gecen < bekleme_sn:
                sonuc["neden"] = wp_etiket + " BEKLEME(" + str(round(gecen, 1)) + "/" + str(round(bekleme_sn, 1)) + " sn)"
                return True, sonuc

            cg["wp_bekleme_baslangic"] = None
            cg["son_tamamlanan_wp"] = cg["wp_indeks"]
            olaylar.append(wp_etiket + " TAMAM")
            cg["wp_indeks"] += 1
            if cg["wp_indeks"] >= toplam_wp:
                if cg["tur"] < maks_tur:
                    cg["tur"] += 1
                    cg["wp_indeks"] = 0
                    cg["son_tamamlanan_wp"] = None
                    yeni_etiket = "TUR " + str(cg["tur"]) + "/" + str(maks_tur)
                    olaylar.append(yeni_etiket + " BASLADI")
                    sonuc["tur"] = cg["tur"]
                    sonuc["wp_no"] = 1
                    sonuc["neden"] = yeni_etiket + " | WP 1/" + str(toplam_wp) + " BASLADI"
                    return True, sonuc

                cg["gorev_sonucu"] = "KISMİ"
                gecis = _coklu_gecis(
                    cg, "BITTI", simdi,
                    "2_TUR_BITTI_EKSIK_HEDEF(" + str(len(cg["tamamlanan"])) + "/" + str(len(cg["hedefler"])) + ")",
                    olaylar,
                )
                sonuc["gecis_mesaji"] = gecis
                sonuc["durum"] = cg["durum"]
                sonuc["bitti"] = True
                sonuc["rtl_gerekli"] = True
                sonuc["gorev_sonucu"] = "KISMİ"
                sonuc["vd"] = 0.0
                sonuc["neden"] = wp_etiket + " 2_TUR_TAMAMLANDI -> KISMİ (RTL)"
                return True, sonuc

            sonuc["wp_no"] = cg["wp_indeks"] + 1
            sonuc["neden"] = "TUR " + str(cg["tur"]) + "/" + str(maks_tur) + " | WP " + str(sonuc["wp_no"]) + "/" + str(toplam_wp) + " GECIS"
            return True, sonuc

        ileri, sag, vd, mesafe = _noktaya_git_komutu(hedef_n, hedef_e, tarama_ayar["irtifa_m"], telem, tarama_ayar)
        sonuc["ileri"], sonuc["sag"], sonuc["vd"] = ileri, sag, vd
        sonuc["neden"] = wp_etiket + " mesafe=" + str(round(mesafe, 2)) + "m"
        return True, sonuc

    if durum == "HEDEF_INIS":
        ad = cg["aktif_hedef"]
        hd = _hedef_tespiti_al(coklu_tespit, ad)
        if hd is None:
            cg["merkez_sayaci"] = 0
            sonuc["merkez_sayaci"] = 0
            if cg["son_tespit_t"] is None:
                cg["son_tespit_t"] = simdi
            kacirma_sn = simdi - cg["son_tespit_t"]
            if kacirma_sn <= inis_ayar["takip_kacirma_tolerans_sn"]:
                if cg["son_hedef_n"] is not None and cg["son_hedef_e"] is not None:
                    ned = telem["ned"]
                    vn = inis_ayar["kayip_kp_yatay"] * (cg["son_hedef_n"] - ned["x"])
                    ve = inis_ayar["kayip_kp_yatay"] * (cg["son_hedef_e"] - ned["y"])
                    vn, ve = _hiz_sinirla(vn, ve, ucus_ayar)
                    sonuc["ileri"], sonuc["sag"] = t.ned_den_govdeye(vn, ve, telem["yaw_rad"])
                sonuc["vd"] = 0.0
                sonuc["neden"] = "HEDEF_INIS_KACIRMA(" + str(ad) + ", " + str(round(kacirma_sn, _ONDALIK)) + " sn)"
                return True, sonuc

            cg["kayip_baslangic"] = cg["son_tespit_t"]
            cg["kayip_hedef_irtifa_m"] = min(
                irtifa + inis_ayar["arama_yukselme_m"], inis_ayar["arama_maks_irtifa_m"]
            )
            cg["yeniden_yakalama_sayaci"] = 0
            gecis = _coklu_gecis(cg, "HEDEF_KAYIP", simdi, "HEDEF_KAYBOLDU(" + str(ad) + ")", olaylar)
            sonuc["gecis_mesaji"] = gecis
            sonuc["durum"] = cg["durum"]
            sonuc["neden"] = "HEDEF_KAYIP(" + str(ad) + ")"
            return True, sonuc

        cg["son_tespit_t"] = simdi
        if isinstance(konumlar_ned, dict) and konumlar_ned.get(ad) is not None:
            cg["son_hedef_n"], cg["son_hedef_e"] = konumlar_ned[ad]
            cg["hedef_konumlari_ned"][ad] = konumlar_ned[ad]
        if irtifa >= 4.0 and isinstance(konumlar_ned, dict):
            for diger_ad in cg["hedefler"]:
                if diger_ad == ad or diger_ad in cg["tamamlanan"]:
                    continue
                if _hedef_tespiti_al(coklu_tespit, diger_ad) is not None and konumlar_ned.get(diger_ad) is not None:
                    dn, de = konumlar_ned[diger_ad]
                    yeni_kayit = diger_ad not in cg["kayitli_hedefler"]
                    cg["kayitli_hedefler"][diger_ad] = {
                        "n": dn, "e": de, "tur": cg["tur"], "wp_no": cg["wp_indeks"] + 1,
                    }
                    if yeni_kayit:
                        olaylar.append(
                            "DIGER_HEDEF_KONUM_KAYDEDILDI(" + diger_ad + ", NED=("
                            + str(round(dn, 2)) + ", " + str(round(de, 2)) + "))"
                        )

        hata_x_px = hd["u"] - kamera_ic["cx"]
        hata_y_px = hd["v"] - kamera_ic["cy"]
        piksel_hatasi = math.hypot(hata_x_px, hata_y_px)
        hata_px = {"hata_x_px": hata_x_px, "hata_y_px": hata_y_px, "piksel_hatasi_px": piksel_hatasi}
        sonuc["hata_px"] = hata_px
        merkez_sayaci_guncelle(cg, True, hata_px, bool(yeni_kare), takip_ayar)
        sonuc["merkez_sayaci"] = cg["merkez_sayaci"]

        hedef_irtifa = inis_ayar["son_yaklasma_irtifasi_m"]
        yuksekte = irtifa > takip_ayar["takip_irtifasi_m"] + 2.0
        alcalma_hizi = takip_ayar["alcalma_hizi_mps"] if yuksekte else inis_ayar["son_yaklasma_alcalma_hizi_mps"]
        kest_statik = {"hedef_vn": 0.0, "hedef_ve": 0.0, "ff_hazir": False}
        ok, komut = t.takip_hizi_hesapla(
            hata_x_px, hata_y_px, kest_statik, telem, takip_ayar, cg["pid"], zaman_pid,
            hedef_irtifa_m=hedef_irtifa,
            yeni_kare=bool(yeni_kare),
            alcalma_hizi_mps=alcalma_hizi,
        )
        if not ok:
            return False, "TAKIP_HIZI_HATASI: " + str(komut)
        ileri, sag = _hiz_sinirla(komut["ileri"], komut["sag"], ucus_ayar)
        sonuc["ileri"], sonuc["sag"], sonuc["vd"] = ileri, sag, komut["vd"]
        sonuc["pid"] = komut["pid"]

        drone_hizi = math.hypot(telem["ned"]["vx"], telem["ned"]["vy"])
        irtifada = irtifa <= hedef_irtifa + takip_ayar["irtifa_ust_bant_m"]
        merkezde = cg["merkez_sayaci"] >= takip_ayar["merkez_sabit_kare"]
        yavas = drone_hizi <= inis_ayar["inis_maks_drone_hizi_mps"]

        if irtifada and merkezde and yavas:
            son_hedef_mi = (len(cg["tamamlanan"]) + 1) >= len(cg["hedefler"])
            if son_hedef_mi:
                if ad not in cg["tamamlanan"]:
                    cg["tamamlanan"].append(ad)
                cg["gorev_sonucu"] = "BAŞARILI"
                gecis = _coklu_gecis(
                    cg, "SON_INIS", simdi,
                    "SON_HEDEF_INIS_ONAY(" + str(ad) + ", " + str(len(cg["tamamlanan"])) + "/" + str(len(cg["hedefler"])) + ")",
                    olaylar,
                )
                sonuc["gecis_mesaji"] = gecis
                sonuc["durum"] = cg["durum"]
                sonuc["tamamlanan"] = list(cg["tamamlanan"])
                sonuc["ileri"], sonuc["sag"], sonuc["vd"] = 0.0, 0.0, 0.0
                sonuc["bitti"] = True
                sonuc["son_inis_hazir"] = True
                sonuc["rtl_gerekli"] = False
                sonuc["gorev_sonucu"] = "BAŞARILI"
                sonuc["neden"] = "SON_INIS_ONAY(" + str(ad) + ") -> LAND"
                return True, sonuc

            gecis = _coklu_gecis(
                cg, "ARA_INIS", simdi,
                "ARA_HEDEF_LAND_ONAY(" + str(ad) + ")",
                olaylar,
            )
            sonuc["gecis_mesaji"] = gecis
            sonuc["durum"] = cg["durum"]
            sonuc["ileri"], sonuc["sag"], sonuc["vd"] = 0.0, 0.0, 0.0
            sonuc["ara_inis_hazir"] = True
            sonuc["neden"] = "ARA_INIS_ONAY(" + str(ad) + ") -> LAND + LANDED_STATE"
            return True, sonuc

        etiket = "ALCALIYOR" if komut["alcaliyor"] else "ORTALIYOR"
        sonuc["neden"] = (
            "HEDEF_INIS(" + str(ad) + ") " + etiket
            + " h=" + str(round(irtifa, 2)) + "m px=" + str(round(piksel_hatasi, 1))
            + " kare=" + str(cg["merkez_sayaci"]) + "/" + str(takip_ayar["merkez_sabit_kare"])
            + " v=" + str(round(drone_hizi, 2))
        )
        return True, sonuc

    if durum == "HEDEF_KAYIP":
        ad = cg["aktif_hedef"]
        hd = _hedef_tespiti_al(coklu_tespit, ad)
        if hd is not None:
            if yeni_kare:
                cg["yeniden_yakalama_sayaci"] += 1
            if cg["yeniden_yakalama_sayaci"] >= inis_ayar["yeniden_yakalama_adim"]:
                cg["kayip_baslangic"] = None
                cg["kayip_hedef_irtifa_m"] = None
                cg["yeniden_yakalama_sayaci"] = 0
                cg["son_tespit_t"] = simdi
                gecis = _coklu_gecis(cg, "HEDEF_INIS", simdi, "HEDEF_YENIDEN_YAKALANDI(" + str(ad) + ")", olaylar)
                sonuc["gecis_mesaji"] = gecis
                sonuc["durum"] = cg["durum"]
                sonuc["neden"] = "HEDEF_YENIDEN_YAKALANDI(" + str(ad) + ")"
                return True, sonuc
            sonuc["neden"] = (
                "HEDEF_KAYIP YENIDEN_YAKALAMA(" + str(cg["yeniden_yakalama_sayaci"])
                + "/" + str(inis_ayar["yeniden_yakalama_adim"]) + ")"
            )
            return True, sonuc

        cg["yeniden_yakalama_sayaci"] = 0
        if cg["kayip_baslangic"] is None:
            cg["kayip_baslangic"] = simdi
        if cg["kayip_hedef_irtifa_m"] is None:
            cg["kayip_hedef_irtifa_m"] = min(
                irtifa + inis_ayar["arama_yukselme_m"], inis_ayar["arama_maks_irtifa_m"]
            )
        kayip_sure = simdi - cg["kayip_baslangic"]
        if cg["son_hedef_n"] is not None and cg["son_hedef_e"] is not None:
            ned = telem["ned"]
            vn = inis_ayar["kayip_kp_yatay"] * (cg["son_hedef_n"] - ned["x"])
            ve = inis_ayar["kayip_kp_yatay"] * (cg["son_hedef_e"] - ned["y"])
            vn, ve = _hiz_sinirla(vn, ve, ucus_ayar)
            sonuc["ileri"], sonuc["sag"] = t.ned_den_govdeye(vn, ve, telem["yaw_rad"])

        if kayip_sure <= inis_ayar["tahmini_takip_suresi_sn"]:
            sonuc["vd"] = 0.0
            sonuc["neden"] = "HEDEF_KAYIP(" + str(ad) + ") TAHMINI(" + str(round(kayip_sure, 1)) + " sn)"
            return True, sonuc
        if kayip_sure <= inis_ayar["arama_timeout_sn"]:
            if irtifa < cg["kayip_hedef_irtifa_m"]:
                sonuc["vd"] = -inis_ayar["arama_yukselme_hizi_mps"]
                sonuc["neden"] = (
                    "HEDEF_KAYIP(" + str(ad) + ") YUKSELIYOR(" + str(round(kayip_sure, 1))
                    + " sn, h=" + str(round(irtifa, 2)) + "/" + str(round(cg["kayip_hedef_irtifa_m"], 1)) + "m)"
                )
            else:
                sonuc["vd"] = 0.0
                sonuc["neden"] = "HEDEF_KAYIP(" + str(ad) + ") ARAMA_BEKLE(" + str(round(kayip_sure, 1)) + " sn)"
            return True, sonuc

        cg["aktif_hedef"] = None
        cg["kayip_baslangic"] = None
        cg["kayip_hedef_irtifa_m"] = None
        gecis = _coklu_gecis(cg, "GUIDED_KALKIS", simdi, "HEDEF_KAYIP_TIMEOUT_ROTAYA_DON(" + str(ad) + ")", olaylar)
        sonuc["gecis_mesaji"] = gecis
        sonuc["durum"] = cg["durum"]
        sonuc["aktif_hedef"] = None
        sonuc["vd"] = -tarama_ayar.get("guided_kalkis_hizi_mps", 1.5)
        sonuc["neden"] = "HEDEF_KAYIP_TIMEOUT -> ROTAYA_DON"
        return True, sonuc

    if durum == "GUIDED_INIS":
        ad = cg["aktif_hedef"]
        hedef_h = tarama_ayar.get("guided_inis_irtifa_m", 0.32)
        inis_hizi = tarama_ayar.get("guided_inis_hizi_mps", 0.4)
        yerde_bekleme = tarama_ayar.get("guided_yerde_bekleme_sn", 1.5)
        inis_timeout = tarama_ayar.get("guided_inis_timeout_sn", 6.0)
        if cg["guided_inis_baslangic"] is None:
            cg["guided_inis_baslangic"] = simdi

        if cg["guided_bekleme_baslangic"] is None:
            gecen = simdi - cg["guided_inis_baslangic"]
            temas = (
                irtifa <= hedef_h
                or (gecen >= inis_timeout and irtifa <= 0.55)
                or gecen >= inis_timeout + 4.0
            )
            if temas:
                cg["guided_bekleme_baslangic"] = simdi
                olaylar.append("GUIDED_TEMAS(" + str(ad) + ", h=" + str(round(irtifa, 2)) + "m)")
                sonuc["vd"] = 0.0
                sonuc["neden"] = "GUIDED_INIS(" + str(ad) + ") TEMAS h=" + str(round(irtifa, 2)) + "m"
                return True, sonuc
            sonuc["vd"] = inis_hizi
            sonuc["neden"] = "GUIDED_INIS(" + str(ad) + ") ALCALIYOR h=" + str(round(irtifa, 2)) + "m"
            return True, sonuc

        beklenen = simdi - cg["guided_bekleme_baslangic"]
        if beklenen < yerde_bekleme:
            sonuc["vd"] = 0.0
            sonuc["neden"] = (
                "GUIDED_INIS(" + str(ad) + ") YERDE_BEKLE("
                + str(round(beklenen, 1)) + "/" + str(round(yerde_bekleme, 1)) + " sn)"
            )
            return True, sonuc

        if ad is not None and ad not in cg["tamamlanan"]:
            cg["tamamlanan"].append(ad)
        olaylar.append(
            "HEDEF_TAMAMLANDI(" + str(ad) + ", " + str(len(cg["tamamlanan"])) + "/" + str(len(cg["hedefler"])) + ")"
        )
        cg["aktif_hedef"] = None
        cg["guided_inis_baslangic"] = None
        cg["guided_bekleme_baslangic"] = None
        gecis = _coklu_gecis(cg, "GUIDED_KALKIS", simdi, "ARA_HEDEF_TAMAM_KALKIS(" + str(ad) + ")", olaylar)
        sonuc["gecis_mesaji"] = gecis
        sonuc["durum"] = cg["durum"]
        sonuc["aktif_hedef"] = None
        sonuc["tamamlanan"] = list(cg["tamamlanan"])
        sonuc["vd"] = -tarama_ayar.get("guided_kalkis_hizi_mps", 1.5)
        sonuc["neden"] = "GUIDED_KALKIS BASLADI"
        return True, sonuc

    if durum == "GUIDED_KALKIS":
        hedef_h = tarama_ayar["irtifa_m"]
        kalkis_hizi = tarama_ayar.get("guided_kalkis_hizi_mps", 1.5)
        if irtifa >= hedef_h - 0.5:
            gecis = _coklu_gecis(
                cg, "ROTA_DONUS", simdi,
                "IRTIFA_TAMAM(h=" + str(round(irtifa, 2)) + "m, hedef=WP" + str(cg["donus_wp_indeks"] + 1) + ")",
                olaylar,
            )
            sonuc["gecis_mesaji"] = gecis
            sonuc["durum"] = cg["durum"]
            sonuc["vd"] = 0.0
            sonuc["neden"] = "ROTA_DONUS -> WP " + str(cg["donus_wp_indeks"] + 1) + "/" + str(toplam_wp)
            return True, sonuc
        sonuc["vd"] = -kalkis_hizi
        sonuc["neden"] = "GUIDED_KALKIS h=" + str(round(irtifa, 2)) + "/" + str(round(hedef_h, 1)) + "m"
        return True, sonuc

    if durum == "KAYITLI_HEDEFE_GIT":
        hedef_ad = cg.get("hedefe_git_ad")
        kayit = cg["kayitli_hedefler"].get(hedef_ad) if hedef_ad is not None else None
        if hedef_ad is None or kayit is None or hedef_ad in cg["tamamlanan"]:
            cg["hedefe_git_ad"] = None
            cg["hedefe_git_varis_t"] = None
            gecis = _coklu_gecis(
                cg, "ROTA_DONUS", simdi,
                "KAYITLI_HEDEF_YOK_ROTAYA_DON(WP" + str(cg["donus_wp_indeks"] + 1) + ")",
                olaylar,
            )
            sonuc["gecis_mesaji"] = gecis
            sonuc["durum"] = cg["durum"]
            sonuc["neden"] = "ROTA_DONUS"
            return True, sonuc

        hd = _hedef_tespiti_al(coklu_tespit, hedef_ad)
        if hd is not None:
            if yeni_kare:
                cg["tarama_sayaclari"][hedef_ad] += 1
            if cg["tarama_sayaclari"][hedef_ad] >= onay_adim:
                cg["kayitli_hedefler"].pop(hedef_ad, None)
                cg["hedefe_git_ad"] = None
                cg["hedefe_git_varis_t"] = None
                cg["aktif_hedef"] = hedef_ad
                cg["son_tespit_t"] = simdi
                cg["hedef_raporlari"][hedef_ad] = {
                    "ad": hedef_ad,
                    "etiket": cg["hedef_etiketleri"].get(hedef_ad, hedef_ad),
                    "tur": kayit.get("tur", cg["tur"]),
                    "wp_no": kayit.get("wp_no", cg["wp_indeks"] + 1),
                    "kilit_t": simdi,
                    "inildi": False,
                    "inis_t": None,
                    "kilit_inis_sure_sn": None,
                    "inis_ned": None,
                    "landed_state_adi": None,
                }
                if isinstance(konumlar_ned, dict) and konumlar_ned.get(hedef_ad) is not None:
                    cg["son_hedef_n"], cg["son_hedef_e"] = konumlar_ned[hedef_ad]
                    cg["hedef_konumlari_ned"][hedef_ad] = konumlar_ned[hedef_ad]
                else:
                    cg["son_hedef_n"], cg["son_hedef_e"] = kayit["n"], kayit["e"]
                for ad in cg["hedefler"]:
                    cg["tarama_sayaclari"][ad] = 0
                etiket = cg["hedef_etiketleri"].get(hedef_ad, hedef_ad)
                gecis = _coklu_gecis(
                    cg, "HEDEF_INIS", simdi,
                    "KAYITLI_HEDEF_KILITLENDI(" + etiket + ", " + str(onay_adim) + " kare ardisik, PID_SIFIRLANDI)",
                    olaylar,
                )
                sonuc["gecis_mesaji"] = gecis
                sonuc["durum"] = cg["durum"]
                sonuc["aktif_hedef"] = hedef_ad

                hata_x_px = hd["u"] - kamera_ic["cx"]
                hata_y_px = hd["v"] - kamera_ic["cy"]
                sonuc["hata_px"] = {
                    "hata_x_px": hata_x_px, "hata_y_px": hata_y_px,
                    "piksel_hatasi_px": math.hypot(hata_x_px, hata_y_px),
                }
                kest_statik = {"hedef_vn": 0.0, "hedef_ve": 0.0, "ff_hazir": False}
                ok, komut = t.takip_hizi_hesapla(
                    hata_x_px, hata_y_px, kest_statik, telem, takip_ayar, cg["pid"], zaman_pid,
                    hedef_irtifa_m=inis_ayar["son_yaklasma_irtifasi_m"],
                    yeni_kare=bool(yeni_kare),
                    alcalma_hizi_mps=takip_ayar["alcalma_hizi_mps"],
                )
                if not ok:
                    return False, "TAKIP_HIZI_HATASI: " + str(komut)
                ileri, sag = _hiz_sinirla(komut["ileri"], komut["sag"], ucus_ayar)
                sonuc["ileri"], sonuc["sag"], sonuc["vd"] = ileri, sag, komut["vd"]
                sonuc["pid"] = komut["pid"]
                sonuc["neden"] = "HEDEF_INIS(" + hedef_ad + ") BASLADI"
                return True, sonuc
        else:
            cg["tarama_sayaclari"][hedef_ad] = 0

        ileri, sag, vd, mesafe = _noktaya_git_komutu(kayit["n"], kayit["e"], tarama_ayar["irtifa_m"], telem, tarama_ayar)
        if mesafe <= tarama_ayar["varis_tolerans_m"]:
            if cg["hedefe_git_varis_t"] is None:
                cg["hedefe_git_varis_t"] = simdi
            gecen = simdi - cg["hedefe_git_varis_t"]
            if gecen >= bekleme_sn:
                cg["kayitli_hedefler"].pop(hedef_ad, None)
                cg["hedefe_git_ad"] = None
                cg["hedefe_git_varis_t"] = None
                gecis = _coklu_gecis(
                    cg, "ROTA_DONUS", simdi,
                    "KAYITLI_KONUMDA_GORUNMEDI(" + hedef_ad + ") -> WP" + str(cg["donus_wp_indeks"] + 1),
                    olaylar,
                )
                sonuc["gecis_mesaji"] = gecis
                sonuc["durum"] = cg["durum"]
                sonuc["vd"] = vd
                sonuc["neden"] = "ROTA_DONUS"
                return True, sonuc
            sonuc["vd"] = vd
            sonuc["neden"] = (
                "KAYITLI_HEDEFE_GIT(" + hedef_ad + ") ARANIYOR("
                + str(round(gecen, 1)) + "/" + str(round(bekleme_sn, 1)) + " sn)"
            )
            return True, sonuc

        cg["hedefe_git_varis_t"] = None
        sonuc["ileri"], sonuc["sag"], sonuc["vd"] = ileri, sag, vd
        sonuc["neden"] = (
            "KAYITLI_HEDEFE_GIT(" + hedef_ad + ") NED=(" + str(round(kayit["n"], 1)) + ","
            + str(round(kayit["e"], 1)) + ") mesafe=" + str(round(mesafe, 2)) + "m"
        )
        return True, sonuc

    if durum == "ROTA_DONUS":
        donus_idx = max(0, min(cg["donus_wp_indeks"], toplam_wp - 1))
        hedef_n, hedef_e = noktalar[donus_idx]
        ileri, sag, vd, mesafe = _noktaya_git_komutu(hedef_n, hedef_e, tarama_ayar["irtifa_m"], telem, tarama_ayar)
        if mesafe <= tarama_ayar["varis_tolerans_m"]:
            cg["wp_bekleme_baslangic"] = None
            for ad in cg["hedefler"]:
                cg["tarama_sayaclari"][ad] = 0
            gecis = _coklu_gecis(
                cg, "TARAMA", simdi,
                "ROTAYA_DONULDU(WP" + str(donus_idx + 1) + ", devam=WP" + str(cg["wp_indeks"] + 1) + ")",
                olaylar,
            )
            sonuc["gecis_mesaji"] = gecis
            sonuc["durum"] = cg["durum"]
            sonuc["vd"] = vd
            sonuc["neden"] = "ROTAYA_DONULDU -> " + wp_etiket
            return True, sonuc
        sonuc["ileri"], sonuc["sag"], sonuc["vd"] = ileri, sag, vd
        sonuc["neden"] = "ROTA_DONUS(WP " + str(donus_idx + 1) + "/" + str(toplam_wp) + ") mesafe=" + str(round(mesafe, 2)) + "m"
        return True, sonuc

    if durum == "ARA_INIS":
        sonuc["ara_inis_hazir"] = True
        sonuc["ileri"], sonuc["sag"], sonuc["vd"] = 0.0, 0.0, 0.0
        sonuc["neden"] = "ARA_INIS_HAZIR(" + str(cg["aktif_hedef"]) + ")"
        return True, sonuc

    if durum == "SON_INIS":
        sonuc["bitti"] = True
        sonuc["son_inis_hazir"] = True
        sonuc["rtl_gerekli"] = False
        sonuc["gorev_sonucu"] = "BAŞARILI"
        sonuc["neden"] = "SON_INIS_HAZIR"
        return True, sonuc

    if durum == "BITTI":
        sonuc["bitti"] = True
        sonuc["rtl_gerekli"] = True
        sonuc["gorev_sonucu"] = cg["gorev_sonucu"] or "KISMİ"
        sonuc["neden"] = "BITTI(" + sonuc["gorev_sonucu"] + ")"
        return True, sonuc

    return False, "COKLU_GOREV_BILINMEYEN_DURUM: " + str(durum)


def coklu_hedef_inis_kaydet(cg, hedef_adi, inis_sonuc, simdi):
    """Bir hedefe LAND + landed_state doğrulaması tamamlandığında iniş süresi ve konumunu kaydeder."""
    rapor = cg["hedef_raporlari"].get(hedef_adi)
    if rapor is None:
        rapor = {
            "ad": hedef_adi,
            "etiket": cg["hedef_etiketleri"].get(hedef_adi, str(hedef_adi)),
            "tur": cg["tur"],
            "wp_no": cg["wp_indeks"] + 1,
            "kilit_t": simdi,
        }
        cg["hedef_raporlari"][hedef_adi] = rapor
    rapor["inildi"] = True
    rapor["inis_t"] = simdi
    kilit_t = rapor.get("kilit_t")
    rapor["kilit_inis_sure_sn"] = None if kilit_t is None else round(max(0.0, simdi - kilit_t), _ONDALIK)
    if isinstance(inis_sonuc, dict) and isinstance(inis_sonuc.get("son_ned"), dict):
        rapor["inis_ned"] = {
            "n": inis_sonuc["son_ned"]["x"],
            "e": inis_sonuc["son_ned"]["y"],
            "irtifa_m": inis_sonuc.get("son_irtifa_m"),
        }
        rapor["landed_state_adi"] = inis_sonuc.get("landed_state_adi")
    return True, rapor


def coklu_ara_inis_tamamla(cg, simdi, inis_sonuc=None):
    """
    Ara hedefe LAND + landed_state doğrulaması ve tekrar kalkış sonrası:
    - inilen hedefi tamamlanan listesine ekleyerek sonraki taramadan çıkarır,
    - daha önce konumu kaydedilmiş başka bir hedef varsa direkt ona (KAYITLI_HEDEFE_GIT),
      yoksa son kalınan waypoint'e (ROTA_DONUS) geçirir ve her iki PID'i sıfırlar.
    """
    olaylar = []
    ad = cg["aktif_hedef"]
    ref_n, ref_e = cg["son_hedef_n"], cg["son_hedef_e"]
    if ad is not None:
        if inis_sonuc is not None:
            coklu_hedef_inis_kaydet(cg, ad, inis_sonuc, simdi)
            if isinstance(inis_sonuc.get("son_ned"), dict):
                ref_n = inis_sonuc["son_ned"]["x"]
                ref_e = inis_sonuc["son_ned"]["y"]
        if ad not in cg["tamamlanan"]:
            cg["tamamlanan"].append(ad)
        cg["kayitli_hedefler"].pop(ad, None)
    olaylar.append(
        "HEDEF_TAMAMLANDI_LISTEDEN_CIKARILDI(" + str(ad) + ", "
        + str(len(cg["tamamlanan"])) + "/" + str(len(cg["hedefler"])) + ")"
    )
    cg["aktif_hedef"] = None
    cg["son_tespit_t"] = None
    cg["son_hedef_n"] = None
    cg["son_hedef_e"] = None
    for h_ad in cg["hedefler"]:
        cg["tarama_sayaclari"][h_ad] = 0

    kalan_kayitlilar = [
        (k_ad, k_veri) for k_ad, k_veri in cg["kayitli_hedefler"].items()
        if k_ad not in cg["tamamlanan"]
    ]
    if kalan_kayitlilar:
        if ref_n is not None and ref_e is not None:
            kalan_kayitlilar.sort(key=lambda item: math.hypot(item[1]["n"] - ref_n, item[1]["e"] - ref_e))
        sonraki_ad, sonraki_veri = kalan_kayitlilar[0]
        cg["hedefe_git_ad"] = sonraki_ad
        cg["hedefe_git_varis_t"] = None
        _coklu_gecis(
            cg, "KAYITLI_HEDEFE_GIT", simdi,
            "KAYITLI_KONUMA_DIREKT_GIT(" + sonraki_ad + ", NED=("
            + str(round(sonraki_veri["n"], 2)) + ", " + str(round(sonraki_veri["e"], 2)) + "), PID_SIFIRLANDI)",
            olaylar,
        )
        return True, olaylar

    _coklu_gecis(
        cg, "ROTA_DONUS", simdi,
        "ARA_INIS_KALKIS_TAMAM(PID_SIFIRLANDI, hedef=WP" + str(cg["donus_wp_indeks"] + 1) + ")",
        olaylar,
    )
    return True, olaylar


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


def platforma_in_ve_dogrula(baglanti, inis_ayar, ucus_ayar, mav_ayar, ekran_guncelle=None):
    """~1 m'de ortalanmış durumdan doğrudan LAND moduna geçer; landed_state=ON_GROUND + disarm + irtifa doğrular."""
    baslangic = time.monotonic()
    ok, mesaj = b.mod_degistir(baglanti, inis_ayar["inis_modu"], mav_ayar, ekran_guncelle=ekran_guncelle)
    if not ok:
        return False, "INIS_MODU_HATASI: " + str(mesaj)
    print("[INIS-MOD] " + str(mesaj))

    son_mesaj = "telemetri yok"
    onceki_ls = None
    poll_sn = min(mav_ayar["bekleme_poll_sn"], 0.05) if callable(ekran_guncelle) else mav_ayar["bekleme_poll_sn"]
    while time.monotonic() - baslangic < inis_ayar["inis_timeout_sn"]:
        ok, telem = b.telemetri_guncelle(baglanti, mav_ayar)
        if ok:
            ls = telem.get("landed_state")
            ls_adi = telem.get("landed_state_adi", b.landed_state_adi(ls))
            if ls != onceki_ls:
                print("[INIS-LANDED-STATE] " + ls_adi + " | armed=" + str(telem["armed"])
                      + " | irtifa=" + str(round(telem["irtifa_m"], 2)) + " m")
                onceki_ls = ls
            son_mesaj = (
                "landed_state=" + ls_adi + ", armed=" + str(telem["armed"])
                + ", irtifa=" + str(round(telem["irtifa_m"], 2)) + " m"
            )
            b._ekran_tazele(ekran_guncelle, "LAND_INIS", son_mesaj)
            landed_on_ground = (ls == b.MAV_LANDED_STATE_ON_GROUND)
            if landed_on_ground and telem["armed"] is False and telem["irtifa_m"] <= inis_ayar["inis_maks_son_irtifa_m"]:
                return True, {
                    "son_ned": telem["ned"],
                    "son_irtifa_m": telem["irtifa_m"],
                    "inis_sure_sn": time.monotonic() - baslangic,
                    "landed_state": ls,
                    "landed_state_adi": ls_adi,
                    "armed": telem["armed"],
                }
        else:
            son_mesaj = str(telem)
            b._ekran_tazele(ekran_guncelle, "LAND_INIS", son_mesaj)
        time.sleep(poll_sn)
    return False, "INIS_DOGRULANAMADI_TIMEOUT(son: " + son_mesaj + ")"

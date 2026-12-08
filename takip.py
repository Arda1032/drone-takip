# -*- coding: utf-8 -*-
"""
takip.py - 2D Alpha-Beta hedef kestiricisi + piksel tabanlı ayrı PID_X/PID_Y
           (MAV_FRAME_BODY_NED) + yaw dönüşümlü ileri besleme + asimetrik dikey bant.
Ayarlar main.py sabitlerinden sözlük olarak gelir.
"""

import math

from baglanti import sayi_mi, tam_sayi_mi


# --------------------------------------------------------------------------
# Eksen dönüşümü: Dünya (NED) -> Gövde (BODY_NED)
# --------------------------------------------------------------------------
def ned_den_govdeye(vn, ve, yaw_rad):
    """Dünya NED hızını (vn, ve) drone yaw açısı ile gövde (ileri, sag) hızına çevirir."""
    c = math.cos(yaw_rad)
    s = math.sin(yaw_rad)
    ileri = vn * c + ve * s
    sag = -vn * s + ve * c
    return ileri, sag


# --------------------------------------------------------------------------
# Tek eksenli PID kontrolcü sınıfı
# --------------------------------------------------------------------------
class PID:
    """Piksel hatası alıp m/s gövde hız bileşeni üreten tek eksenli PID/P kontrolcü."""

    DT_MIN_SN = 0.001
    DT_MAKS_SN = 0.25

    def __init__(self, kp, ki, kd, integral_siniri=1.0, cikis_siniri=None, d_filtre_alpha=1.0, sadece_p=False):
        self.kp = float(kp)
        self.ki = float(ki)
        self.kd = float(kd)
        self.integral_siniri = float(integral_siniri)
        self.cikis_siniri = None if cikis_siniri is None else float(cikis_siniri)
        self.d_filtre_alpha = float(d_filtre_alpha)
        self.sadece_p = bool(sadece_p)
        self.sifirla()

    def sifirla(self):
        self.integral = 0.0
        self.onceki_hata = None
        self.onceki_zaman = None
        self.d_filtreli = 0.0
        self.son_p = 0.0
        self.son_i = 0.0
        self.son_d = 0.0
        self.son_cikis = 0.0
        self.son_dt = 0.0

    def guncelle(self, hata, simdi):
        if not (sayi_mi(hata) and sayi_mi(simdi)):
            raise ValueError("PID.guncelle: hata ve simdi sonlu sayı olmalı")

        p = self.kp * hata

        if self.onceki_zaman is None:
            cikis = p
            if self.cikis_siniri is not None:
                cikis = max(-self.cikis_siniri, min(self.cikis_siniri, cikis))
            self.onceki_hata = hata
            self.onceki_zaman = simdi
            self.son_p = p
            self.son_i = 0.0
            self.son_d = 0.0
            self.son_dt = 0.0
            self.son_cikis = cikis
            return self.son_cikis

        ham_dt = simdi - self.onceki_zaman
        dt = max(self.DT_MIN_SN, min(ham_dt, self.DT_MAKS_SN))

        if self.sadece_p:
            i = 0.0
            d = 0.0
            self.integral = 0.0
            self.d_filtreli = 0.0
        else:
            if self.ki > 0.0 and self.integral_siniri > 0.0:
                yeni_i = self.integral + self.ki * hata * dt
                self.integral = max(-self.integral_siniri, min(self.integral_siniri, yeni_i))
            else:
                self.integral = 0.0
            i = self.integral

            ham_d = (hata - self.onceki_hata) / dt
            self.d_filtreli = (
                self.d_filtre_alpha * ham_d
                + (1.0 - self.d_filtre_alpha) * self.d_filtreli
            )
            d = self.kd * self.d_filtreli

        cikis = p + i + d
        if self.cikis_siniri is not None:
            cikis = max(-self.cikis_siniri, min(self.cikis_siniri, cikis))

        self.onceki_hata = hata
        self.onceki_zaman = simdi
        self.son_p = p
        self.son_i = i
        self.son_d = d
        self.son_dt = dt
        self.son_cikis = cikis
        return self.son_cikis


def pid_cifti_olustur(takip_ayar):
    """Ayarlardaki PID_X ve PID_Y listelerinden ayrı iki PID nesnesi üretir."""
    sadece_p = takip_ayar["kontrolcu_tipi"] == "P"
    px = takip_ayar["pid_x"]
    py = takip_ayar["pid_y"]
    pid_x = PID(
        px[0], px[1], px[2],
        integral_siniri=takip_ayar["integral_siniri"],
        cikis_siniri=takip_ayar["cikis_siniri"],
        d_filtre_alpha=takip_ayar["d_filtre_alpha"],
        sadece_p=sadece_p,
    )
    pid_y = PID(
        py[0], py[1], py[2],
        integral_siniri=takip_ayar["integral_siniri"],
        cikis_siniri=takip_ayar["cikis_siniri"],
        d_filtre_alpha=takip_ayar["d_filtre_alpha"],
        sadece_p=sadece_p,
    )
    return True, {"x": pid_x, "y": pid_y}


def pid_cifti_sifirla(pid_cifti):
    pid_cifti["x"].sifirla()
    pid_cifti["y"].sifirla()
    return True, "PID_SIFIRLANDI"


# --------------------------------------------------------------------------
# Ayar doğrulama
# --------------------------------------------------------------------------
def _pid_listesi_gecerli_mi(liste):
    if not (isinstance(liste, (list, tuple)) and len(liste) == 3):
        return False
    kp, ki, kd = liste
    return sayi_mi(kp) and kp > 0 and sayi_mi(ki) and ki >= 0 and sayi_mi(kd) and kd >= 0


def takip_ayar_dogrula(takip_ayar, ucus_ayar):
    pozitif = [
        "baslangic_irtifasi_m", "takip_irtifasi_m",
        "irtifa_ust_bant_m", "irtifa_alt_bant_m",
        "alpha", "beta", "kestirici_min_dt_sn", "kestirici_sifirlama_dt_sn",
        "maks_kestirim_hizi_mps", "alcalma_hizi_mps", "yavas_yukselme_hizi_mps",
        "merkez_tolerans_px", "d_filtre_alpha", "cikis_siniri",
    ]
    negatif_olmayan = ["kp_ff", "gimbal_yerlesme_suresi_sn", "integral_siniri"]
    pozitif_tam = ["feedforward_min_ornek", "merkez_sabit_kare"]
    metin = ["debug_yuksek_dosyasi", "debug_alcak_dosyasi", "debug_son_alcak_dosyasi"]

    if not isinstance(takip_ayar, dict) or not isinstance(ucus_ayar, dict):
        return False, "'takip' ve 'ucus' bölümleri sözlük olmalı"
    for ad in pozitif:
        if not (ad in takip_ayar and sayi_mi(takip_ayar[ad]) and takip_ayar[ad] > 0):
            return False, "takip." + ad + " eksik/hatalı (pozitif sayı)"
    for ad in negatif_olmayan:
        if not (ad in takip_ayar and sayi_mi(takip_ayar[ad]) and takip_ayar[ad] >= 0):
            return False, "takip." + ad + " eksik/hatalı (negatif olmayan sayı)"
    for ad in pozitif_tam:
        if not (ad in takip_ayar and tam_sayi_mi(takip_ayar[ad]) and takip_ayar[ad] > 0):
            return False, "takip." + ad + " eksik/hatalı (pozitif tam sayı)"
    if not _pid_listesi_gecerli_mi(takip_ayar.get("pid_x")):
        return False, "takip.pid_x [kp, ki, kd] listesi olmalı (kp>0, ki>=0, kd>=0)"
    if not _pid_listesi_gecerli_mi(takip_ayar.get("pid_y")):
        return False, "takip.pid_y [kp, ki, kd] listesi olmalı (kp>0, ki>=0, kd>=0)"
    if takip_ayar.get("kontrolcu_tipi") not in ("PID", "P"):
        return False, "takip.kontrolcu_tipi 'PID' veya 'P' olmalı"
    for ad in ("kamera_x_govde_isareti", "kamera_y_govde_isareti"):
        if takip_ayar.get(ad) not in (-1, 1, -1.0, 1.0):
            return False, "takip." + ad + " yalnızca +1 veya -1 olmalı"
    if not sayi_mi(takip_ayar.get("gimbal_pitch_deg")):
        return False, "takip.gimbal_pitch_deg eksik/hatalı (sayı)"
    for ad in metin:
        if not (isinstance(takip_ayar.get(ad), str) and len(takip_ayar[ad]) > 0):
            return False, "takip." + ad + " eksik/hatalı (metin)"

    debug_dosyalari = [
        takip_ayar["debug_yuksek_dosyasi"],
        takip_ayar["debug_alcak_dosyasi"],
        takip_ayar["debug_son_alcak_dosyasi"],
    ]
    if len(set(debug_dosyalari)) != len(debug_dosyalari):
        return False, "takip.debug_*_dosyasi adları birbirinden farklı olmalı"

    if takip_ayar["alpha"] > 1.0:
        return False, "takip.alpha 1.0 değerini aşamaz"
    if takip_ayar["beta"] > takip_ayar["alpha"]:
        return False, "takip.beta, alpha değerini aşamaz (kararlılık)"
    if takip_ayar["kestirici_min_dt_sn"] >= takip_ayar["kestirici_sifirlama_dt_sn"]:
        return False, "takip.kestirici_min_dt_sn, kestirici_sifirlama_dt_sn değerinden küçük olmalı"
    if takip_ayar["baslangic_irtifasi_m"] <= takip_ayar["takip_irtifasi_m"] + takip_ayar["irtifa_ust_bant_m"]:
        return False, "takip.baslangic_irtifasi_m, takip_irtifasi_m + irtifa_ust_bant_m değerinden büyük olmalı"
    if takip_ayar["irtifa_alt_bant_m"] <= takip_ayar["irtifa_ust_bant_m"]:
        return False, "takip.irtifa_alt_bant_m, irtifa_ust_bant_m değerinden büyük olmalı (asimetrik bant)"

    for ad in ("maks_alcalma_hizi_mps", "maks_yukselme_hizi_mps", "maks_yatay_hiz_mps", "hiz_komut_hz"):
        if not (ad in ucus_ayar and sayi_mi(ucus_ayar[ad]) and ucus_ayar[ad] > 0):
            return False, "ucus." + ad + " eksik/hatalı"
    if takip_ayar["alcalma_hizi_mps"] > ucus_ayar["maks_alcalma_hizi_mps"]:
        return False, "takip.alcalma_hizi_mps, ucus.maks_alcalma_hizi_mps değerini aşamaz"
    if takip_ayar["yavas_yukselme_hizi_mps"] > ucus_ayar["maks_yukselme_hizi_mps"]:
        return False, "takip.yavas_yukselme_hizi_mps, ucus.maks_yukselme_hizi_mps değerini aşamaz"
    if takip_ayar["d_filtre_alpha"] > 1.0:
        return False, "takip.d_filtre_alpha 1.0 değerini aşamaz"
    if takip_ayar["cikis_siniri"] > ucus_ayar["maks_yatay_hiz_mps"]:
        return False, "takip.cikis_siniri, ucus.maks_yatay_hiz_mps değerini aşamaz"
    if takip_ayar["integral_siniri"] > takip_ayar["cikis_siniri"]:
        return False, "takip.integral_siniri, takip.cikis_siniri değerini aşamaz"
    return True, "TAKIP_AYARLARI_GECERLI"


# --------------------------------------------------------------------------
# 2D Alpha-Beta kestirici
# --------------------------------------------------------------------------
def kestirici_olustur():
    return True, {"pn": 0.0, "pe": 0.0, "vn": 0.0, "ve": 0.0, "onceki_zaman": None, "ornek": 0}


def kestirici_sonuc(durum, takip_ayar):
    ff_hazir = durum["ornek"] >= takip_ayar["feedforward_min_ornek"]
    return {
        "hedef_n": durum["pn"], "hedef_e": durum["pe"],
        "hedef_vn": durum["vn"], "hedef_ve": durum["ve"],
        "hedef_hiz_mps": math.hypot(durum["vn"], durum["ve"]),
        "ff_hazir": ff_hazir, "ornek_sayisi": durum["ornek"],
    }


def kestirici_guncelle(durum, olcum_n, olcum_e, zaman_sn, takip_ayar):
    for ad, deger in (("olcum_n", olcum_n), ("olcum_e", olcum_e), ("zaman_sn", zaman_sn)):
        if not sayi_mi(deger):
            return False, "KESTIRICI_GECERSIZ_GIRDI: " + ad

    ilk_olcum = durum["ornek"] == 0
    sifirla = False
    if not ilk_olcum:
        dt = zaman_sn - durum["onceki_zaman"]
        if dt <= 0:
            return False, "KESTIRICI_DT_GECERSIZ(dt=" + str(dt) + ")"
        if dt < takip_ayar["kestirici_min_dt_sn"]:
            return True, kestirici_sonuc(durum, takip_ayar)
        sifirla = dt > takip_ayar["kestirici_sifirlama_dt_sn"]

    if ilk_olcum or sifirla:
        durum["pn"] = olcum_n
        durum["pe"] = olcum_e
        durum["vn"] = 0.0
        durum["ve"] = 0.0
        durum["ornek"] = 1
        durum["onceki_zaman"] = zaman_sn
        return True, kestirici_sonuc(durum, takip_ayar)

    pn_on = durum["pn"] + durum["vn"] * dt
    pe_on = durum["pe"] + durum["ve"] * dt
    rn = olcum_n - pn_on
    re = olcum_e - pe_on
    durum["pn"] = pn_on + takip_ayar["alpha"] * rn
    durum["pe"] = pe_on + takip_ayar["alpha"] * re
    durum["vn"] = durum["vn"] + (takip_ayar["beta"] / dt) * rn
    durum["ve"] = durum["ve"] + (takip_ayar["beta"] / dt) * re

    hiz = math.hypot(durum["vn"], durum["ve"])
    if hiz > takip_ayar["maks_kestirim_hizi_mps"]:
        oran = takip_ayar["maks_kestirim_hizi_mps"] / hiz
        durum["vn"] = durum["vn"] * oran
        durum["ve"] = durum["ve"] * oran
    durum["ornek"] += 1
    durum["onceki_zaman"] = zaman_sn
    return True, kestirici_sonuc(durum, takip_ayar)


# --------------------------------------------------------------------------
# Piksel tabanlı BODY_NED takip + ileri besleme + asimetrik dikey kontrol
# --------------------------------------------------------------------------
def dikey_hiz_hesapla(irtifa_m, hedef_irtifa_m, piksel_hatasi_px, takip_ayar):
    """
    Asimetrik dikey bant + piksel toleransı:
    - Hedef irtifanın belirgin altındaysa: yavaşça yüksel.
    - Hedef irtifanın biraz üstündeyse ve piksel hatası tolerans içindeyse: alçal.
    - Tolerans dışındaysa veya bant içindeyse: irtifayı tut (vd = 0).
    """
    ust_bant = takip_ayar["irtifa_ust_bant_m"]
    alt_bant = takip_ayar["irtifa_alt_bant_m"]
    tol_px = takip_ayar["merkez_tolerans_px"]

    if irtifa_m < hedef_irtifa_m - alt_bant:
        return -takip_ayar["yavas_yukselme_hizi_mps"], False
    if irtifa_m > hedef_irtifa_m + ust_bant:
        if piksel_hatasi_px <= tol_px:
            return takip_ayar["alcalma_hizi_mps"], True
        return 0.0, False
    return 0.0, False


def takip_hizi_hesapla(hata_x_px, hata_y_px, kestirim, telem, takip_ayar, pid_cifti, zaman_sn, hedef_irtifa_m=None, yeni_kare=True):
    """
    Ham piksel hatalarından (hata_x_px = hedef_x - cx, hata_y_px = hedef_y - cy)
    MAV_FRAME_BODY_NED gövde hız komutu (ileri, sag, vd) üretir.
    """
    for ad, deger in (("hata_x_px", hata_x_px), ("hata_y_px", hata_y_px), ("zaman_sn", zaman_sn)):
        if not sayi_mi(deger):
            return False, "TAKIP_GECERSIZ_GIRDI: " + ad
    for ad in ("irtifa_m", "yaw_rad"):
        if not (isinstance(telem, dict) and sayi_mi(telem.get(ad))):
            return False, "TAKIP_GECERSIZ_GIRDI: telem." + ad
    for ad in ("hedef_vn", "hedef_ve"):
        if not (isinstance(kestirim, dict) and ad in kestirim and sayi_mi(kestirim[ad])):
            return False, "TAKIP_GECERSIZ_GIRDI: kestirim." + ad
    if not isinstance(kestirim.get("ff_hazir"), bool):
        return False, "TAKIP_GECERSIZ_GIRDI: kestirim.ff_hazir"

    pid_x = pid_cifti["x"]
    pid_y = pid_cifti["y"]

    if yeni_kare or pid_x.onceki_zaman is None or pid_y.onceki_zaman is None:
        cikis_x = pid_x.guncelle(hata_x_px, zaman_sn)
        cikis_y = pid_y.guncelle(hata_y_px, zaman_sn)
    else:
        cikis_x = pid_x.son_cikis
        cikis_y = pid_y.son_cikis

    isaret_x = takip_ayar["kamera_x_govde_isareti"]
    isaret_y = takip_ayar["kamera_y_govde_isareti"]
    pid_sag = isaret_x * cikis_x
    pid_ileri = isaret_y * cikis_y

    if kestirim["ff_hazir"]:
        ff_n = takip_ayar["kp_ff"] * kestirim["hedef_vn"]
        ff_e = takip_ayar["kp_ff"] * kestirim["hedef_ve"]
        ff_ileri, ff_sag = ned_den_govdeye(ff_n, ff_e, telem["yaw_rad"])
    else:
        ff_ileri, ff_sag = 0.0, 0.0

    ileri = pid_ileri + ff_ileri
    sag = pid_sag + ff_sag

    piksel_hatasi = math.hypot(hata_x_px, hata_y_px)
    hedef_irt = takip_ayar["takip_irtifasi_m"] if hedef_irtifa_m is None else hedef_irtifa_m
    vd, alcaliyor = dikey_hiz_hesapla(telem["irtifa_m"], hedef_irt, piksel_hatasi, takip_ayar)

    return True, {
        "ileri": ileri,
        "sag": sag,
        "vd": vd,
        "piksel_hatasi_px": piksel_hatasi,
        "alcaliyor": alcaliyor,
        "pid": {
            "x_p": pid_x.son_p, "x_i": pid_x.son_i, "x_d": pid_x.son_d, "x_cikis": cikis_x,
            "y_p": pid_y.son_p, "y_i": pid_y.son_i, "y_d": pid_y.son_d, "y_cikis": cikis_y,
            "ff_ileri": ff_ileri, "ff_sag": ff_sag,
        },
    }

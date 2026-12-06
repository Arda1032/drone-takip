# -*- coding: utf-8 -*-
"""
takip.py - 2D Alpha-Beta hedef kestiricisi + feedforward'lu huni (kademeli alçalma) kontrolcüsü.
Ayarlar main.py sabitlerinden sözlük olarak gelir. Tüm fonksiyonlar bool veya (bool, veri) döner.
"""

import math

from baglanti import sayi_mi, tam_sayi_mi


def takip_ayar_dogrula(takip_ayar, ucus_ayar):
    pozitif = [
        "baslangic_irtifasi_m", "takip_irtifasi_m", "irtifa_bant_m", "alpha", "beta",
        "kestirici_min_dt_sn", "kestirici_sifirlama_dt_sn", "maks_kestirim_hizi_mps",
        "kp_yatay", "kp_dikey", "alcalma_min_hata_m", "alcalma_hata_irtifa_orani",
        "alcalma_hizi_mps", "takip_yatay_tolerans_m", "d_filtre_alpha"
    ]
    negatif_olmayan = ["kp_ff", "olu_bant_m", "gimbal_yerlesme_suresi_sn", "i_maks_mps", "ki_yatay", "kd_yatay"]
    pozitif_tam = ["feedforward_min_ornek"]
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
    if not sayi_mi(takip_ayar.get("gimbal_pitch_deg")):
        return False, "takip.gimbal_pitch_deg eksik/hatalı (sayı)"
    for ad in metin:
        if not (isinstance(takip_ayar.get(ad), str) and len(takip_ayar[ad]) > 0):
            return False, "takip." + ad + " eksik/hatalı (metin)"
    debug_dosyalari = [takip_ayar["debug_yuksek_dosyasi"],
                       takip_ayar["debug_alcak_dosyasi"],
                       takip_ayar["debug_son_alcak_dosyasi"]]
    if len(set(debug_dosyalari)) != len(debug_dosyalari):
        return False, "takip.debug_*_dosyasi adları birbirinden farklı olmalı"

    if takip_ayar["alpha"] > 1.0:
        return False, "takip.alpha 1.0 değerini aşamaz"
    if takip_ayar["beta"] > takip_ayar["alpha"]:
        return False, "takip.beta, alpha değerini aşamaz (kararlılık)"
    if takip_ayar["kestirici_min_dt_sn"] >= takip_ayar["kestirici_sifirlama_dt_sn"]:
        return False, "takip.kestirici_min_dt_sn, kestirici_sifirlama_dt_sn değerinden küçük olmalı"
    if takip_ayar["baslangic_irtifasi_m"] <= takip_ayar["takip_irtifasi_m"] + takip_ayar["irtifa_bant_m"]:
        return False, "takip.baslangic_irtifasi_m, takip_irtifasi_m + irtifa_bant_m değerinden büyük olmalı"
    if takip_ayar["olu_bant_m"] > takip_ayar["takip_yatay_tolerans_m"]:
        return False, "takip.olu_bant_m, takip_yatay_tolerans_m değerini aşamaz"
    for ad in ("maks_alcalma_hizi_mps", "maks_yatay_hiz_mps", "hiz_komut_hz"):
        if not (ad in ucus_ayar and sayi_mi(ucus_ayar[ad]) and ucus_ayar[ad] > 0):
            return False, "ucus." + ad + " eksik/hatalı"
    if takip_ayar["alcalma_hizi_mps"] > ucus_ayar["maks_alcalma_hizi_mps"]:
        return False, "takip.alcalma_hizi_mps, ucus.maks_alcalma_hizi_mps değerini aşamaz"
    if takip_ayar["d_filtre_alpha"] > 1.0:
        return False, "takip.d_filtre_alpha 1.0 değerini aşamaz"
    if takip_ayar["i_maks_mps"] > ucus_ayar["maks_yatay_hiz_mps"]:
        return False, "takip.i_maks_mps, ucus.maks_yatay_hiz_mps değerini aşamaz"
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
# Feedforward'lu yatay + huni dikey kontrolcü
# --------------------------------------------------------------------------
def takip_hizi_hesapla(hata_ned, kestirim, telem, takip_ayar, pid, zaman_sn, maks_yatay_hiz_mps=None):
    for ad in ("hata_n_m", "hata_e_m", "yatay_mesafe_m"):
        if not (isinstance(hata_ned, dict) and ad in hata_ned and sayi_mi(hata_ned[ad])):
            return False, "TAKIP_GECERSIZ_GIRDI: hata_ned." + ad
    if not (isinstance(telem, dict) and sayi_mi(telem.get("irtifa_m"))):
        return False, "TAKIP_GECERSIZ_GIRDI: telem.irtifa_m"
    for ad in ("hedef_vn", "hedef_ve"):
        if not (isinstance(kestirim, dict) and ad in kestirim and sayi_mi(kestirim[ad])):
            return False, "TAKIP_GECERSIZ_GIRDI: kestirim." + ad
    if not isinstance(kestirim.get("ff_hazir"), bool):
        return False, "TAKIP_GECERSIZ_GIRDI: kestirim.ff_hazir"

    e_n = hata_ned["hata_n_m"]
    e_e = hata_ned["hata_e_m"]
    yatay_hata = hata_ned["yatay_mesafe_m"]

    if kestirim["ff_hazir"]:
        ff_n = takip_ayar["kp_ff"] * kestirim["hedef_vn"]
        ff_e = takip_ayar["kp_ff"] * kestirim["hedef_ve"]
    else:
        ff_n = 0.0
        ff_e = 0.0

    ok, pid_sonuc = pid_hesapla(
        pid, e_n, e_e, zaman_sn,
        kp=takip_ayar["kp_yatay"], ki=takip_ayar["ki_yatay"], kd=takip_ayar["kd_yatay"],
        i_maks=takip_ayar["i_maks_mps"], d_alpha=takip_ayar["d_filtre_alpha"],
        olu_bant=takip_ayar["olu_bant_m"],
        min_dt=takip_ayar["kestirici_min_dt_sn"], sifirla_dt=takip_ayar["kestirici_sifirlama_dt_sn"],
        ff_n=ff_n, ff_e=ff_e, maks_hiz=maks_yatay_hiz_mps,
    )
    if not ok:
        return False, pid_sonuc

    irtifa = telem["irtifa_m"]
    takip_irtifasi = takip_ayar["takip_irtifasi_m"]
    izin_yaricap = max(takip_ayar["alcalma_min_hata_m"], irtifa * takip_ayar["alcalma_hata_irtifa_orani"])
    alcaliyor = False
    if irtifa > takip_irtifasi + takip_ayar["irtifa_bant_m"]:
        if yatay_hata <= izin_yaricap:
            vd = min(takip_ayar["alcalma_hizi_mps"], takip_ayar["kp_dikey"] * (irtifa - takip_irtifasi))
            alcaliyor = True
        else:
            vd = 0.0
    else:
        vd = takip_ayar["kp_dikey"] * (irtifa - takip_irtifasi)

    return True, {
        "vn": pid_sonuc["vn"], "ve": pid_sonuc["ve"], "vd": vd,
        "yatay_hata_m": yatay_hata, "alcaliyor": alcaliyor, "izin_yaricap_m": izin_yaricap,
        "pid": pid_sonuc,
    }


# --------------------------------------------------------------------------
# PID fonskiyonları 
# --------------------------------------------------------------------------
def pid_olustur():
    return True, {
        "i_n": 0.0, "i_e": 0.0,
        "onceki_en": None, "onceki_ee": None,
        "d_n": 0.0, "d_e": 0.0,
        "onceki_t": None,
    }

def pid_sifirla(pid):
    pid["i_n"] = 0.0
    pid["i_e"] = 0.0
    pid["onceki_en"] = None
    pid["onceki_ee"] = None
    pid["d_n"] = 0.0
    pid["d_e"] = 0.0
    pid["onceki_t"] = None
    return True, "PID_SIFIRLANDI"

def pid_hesapla(pid, e_n, e_e, zaman_sn, kp, ki, kd, i_maks, d_alpha, olu_bant, min_dt, sifirla_dt, ff_n = 0.0, ff_e = 0.0, maks_hiz=None):
    for ad, deger in (("e_n", e_n), ("e_e", e_e), ("zaman_sn", zaman_sn)):
        if not sayi_mi(deger):
            return False, "PID_GECERSIZ_GIRDI:" + ad
    yatay_hata = math.hypot(e_n, e_e)

    #Zaman farkı (dt)
    if pid["onceki_t"] is None:
        pid["onceki_en"] = e_n
        pid["onceki_ee"] = e_e
        pid["onceki_t"] = zaman_sn
    else:
        dt = zaman_sn - pid["onceki_t"]
        if dt < 0:
            return False, "PID_DT_GECERSIZ(dt=" + str(dt) + ")"
        if dt > sifirla_dt:
            pid_sifirla(pid)
            pid["onceki_en"] = e_n
            pid["onceki_ee"] = e_e
            pid["onceki_t"] = zaman_sn
        elif dt >= min_dt:
            # Türev filtresi
            d_ham_n = (e_n - pid["onceki_en"]) / dt
            d_ham_e = (e_e - pid["onceki_ee"]) / dt
            pid["d_n"] = d_alpha * d_ham_n + (1.0 - d_alpha) * pid["d_n"]
            pid["d_e"] = d_alpha * d_ham_e + (1.0 - d_alpha) * pid["d_e"]


            # İntegral ölü bant dışındaysa sıfırlama değilse dondurma
            if yatay_hata > olu_bant and ki > 0.0 and i_maks > 0.0:
                vn_mevcut = kp * e_n + pid["i_n"] + kd * pid["d_n"] + ff_n
                ve_mevcut = kp * e_e + pid["i_e"] + kd * pid["d_e"] + ff_e
                doygun = (maks_hiz is not None and math.hypot(vn_mevcut, ve_mevcut) >= maks_hiz and (e_n * vn_mevcut + e_e * ve_mevcut) > 0.0)

                if not doygun:
                    yeni_in = pid["i_n"] + ki * e_n * dt
                    yeni_ie = pid["i_e"] + ki * e_e * dt
                    i_buyukluk = math.hypot(yeni_in, yeni_ie)
                    if i_buyukluk > i_maks:
                        oran = i_maks / i_buyukluk
                        yeni_in = yeni_in * oran
                        yeni_ie = yeni_ie * oran
                    pid["i_n"] = yeni_in
                    pid["i_e"] = yeni_ie

            pid["onceki_en"] = e_n
            pid["onceki_ee"] = e_e
            pid["onceki_t"] = zaman_sn


    #Bileşenleri topalama
    if yatay_hata <= olu_bant:
        p_n, p_e = 0.0, 0.0
        d_katki_n, d_katki_e = 0.0, 0.0
    else:
        p_n = kp * e_n
        p_e = kp * e_e
        d_katki_n = kd * pid["d_n"]
        d_katki_e = kd * pid["d_e"]

    vn = p_n + pid["i_n"] + d_katki_n + ff_n
    ve = p_e + pid["i_e"] + d_katki_e + ff_e
    return True, {"vn": vn, "ve": ve, 
                  "p_n": p_n, "p_e": p_e, 
                  "i_n": pid["i_n"], "i_e": pid["i_e"], 
                  "d_n": d_katki_n, "d_e": d_katki_e, 
                  "ff_n": ff_n, "ff_e": ff_e,}
# -*- coding: utf-8 -*-
"""
baglanti.py - Aşama 2A: ArduPilot SITL için çift MAVLink istemcisi (pymavlink).

- komut_master     : yalnızca komut + COMMAND_ACK (bloklayan, timeout'lu). Telemetri için KULLANILMAZ.
- telemetri_master : yalnızca LOCAL_POSITION_NED / ATTITUDE / HEARTBEAT (bloklamayan, en yeni veri).
Tüm sayısal değerler ayarlar.json "mavlink" ve "ucus" bölümlerinden parametre olarak gelir.
Tüm fonksiyonlar bool veya (bool, veri) döner ve çağrıldığı her yerde kontrol edilir.
"""

import math
import time

from pymavlink import mavutil


# --------------------------------------------------------------------------
# Ayar doğrulama
# --------------------------------------------------------------------------
def sayi_mi(deger):
    return isinstance(deger, (int, float)) and not isinstance(deger, bool) and math.isfinite(deger)


def tam_sayi_mi(deger):
    return isinstance(deger, int) and not isinstance(deger, bool)


def ayar_dogrula(mav_ayar, ucus_ayar):
    mav_metin = ["komut_adresi", "telemetri_adresi"]
    mav_pozitif = [
        "heartbeat_timeout_sn", "ack_timeout_sn", "mod_dogrulama_timeout_sn", "arm_timeout_sn",
        "ilk_telemetri_timeout_sn", "bekleme_poll_sn", "maks_veri_yasi_sn",
    ]
    mav_pozitif_tam = ["maks_kuyruk_temizleme_adimi", "maks_komut_kuyruk_temizleme_adimi"]
    ucus_metin = ["kalkis_modu", "rtl_modu"]
    ucus_pozitif = [
        "kalkis_irtifasi_m", "irtifa_tolerans_m", "kalkis_timeout_sn", "maks_yatay_hiz_mps",
        "maks_yukselme_hizi_mps", "maks_alcalma_hizi_mps", "hiz_komut_hz", "min_hiz_komut_hz",
        "hiz_dogrulama_tolerans_mps", "rtl_timeout_sn",
    ]
    ucus_pozitif_tam = ["hiz_komut_maks_adim", "rtl_deneme_sayisi"]

    if not isinstance(mav_ayar, dict) or not isinstance(ucus_ayar, dict):
        return False, "'mavlink' ve 'ucus' bölümleri JSON nesnesi olmalı"
    for ad in mav_metin:
        if not (ad in mav_ayar and isinstance(mav_ayar[ad], str) and len(mav_ayar[ad]) > 0):
            return False, "mavlink." + ad + " eksik/hatalı (metin bekleniyor)"
    for ad in mav_pozitif:
        if not (ad in mav_ayar and sayi_mi(mav_ayar[ad]) and mav_ayar[ad] > 0):
            return False, "mavlink." + ad + " eksik/hatalı (pozitif sayı bekleniyor)"
    for ad in mav_pozitif_tam:
        if not (ad in mav_ayar and tam_sayi_mi(mav_ayar[ad]) and mav_ayar[ad] > 0):
            return False, "mavlink." + ad + " eksik/hatalı (pozitif tam sayı bekleniyor)"
    araliklar = mav_ayar.get("mesaj_araliklari_us")
    if not isinstance(araliklar, dict):
        return False, "mavlink.mesaj_araliklari_us eksik/hatalı (sözlük bekleniyor)"
    for ad in ("LOCAL_POSITION_NED", "ATTITUDE"):
        if not (ad in araliklar and sayi_mi(araliklar[ad]) and araliklar[ad] > 0):
            return False, "mavlink.mesaj_araliklari_us." + ad + " eksik/hatalı"
    for ad in ucus_metin:
        if not (ad in ucus_ayar and isinstance(ucus_ayar[ad], str) and len(ucus_ayar[ad]) > 0):
            return False, "ucus." + ad + " eksik/hatalı (metin bekleniyor)"
    for ad in ucus_pozitif:
        if not (ad in ucus_ayar and sayi_mi(ucus_ayar[ad]) and ucus_ayar[ad] > 0):
            return False, "ucus." + ad + " eksik/hatalı (pozitif sayı bekleniyor)"
    for ad in ucus_pozitif_tam:
        if not (ad in ucus_ayar and tam_sayi_mi(ucus_ayar[ad]) and ucus_ayar[ad] > 0):
            return False, "ucus." + ad + " eksik/hatalı (pozitif tam sayı bekleniyor)"
    if not isinstance(ucus_ayar.get("hiz_dogrulama_aktif"), bool):
        return False, "ucus.hiz_dogrulama_aktif eksik/hatalı (bool bekleniyor)"
    if ucus_ayar["hiz_komut_hz"] < ucus_ayar["min_hiz_komut_hz"]:
        return False, "ucus.hiz_komut_hz, min_hiz_komut_hz değerinden küçük olamaz"
    return True, "AYARLAR_GECERLI"


# --------------------------------------------------------------------------
# Düşük seviye: kuyruk temizleme, telemetri
# --------------------------------------------------------------------------
def komut_kuyrugunu_temizle(baglanti, maks_adim):
    """komut_master'daki eski paketleri (eski ACK'ler dahil) atar; veri olarak KULLANMAZ."""
    master = baglanti["komut_master"]
    for _ in range(maks_adim):
        try:
            msg = master.recv_match(blocking=False)
        except Exception as hata:
            return False, "KOMUT_KUYRUGU_OKUNAMADI: " + str(hata)
        if msg is None:
            return True, "KOMUT_KUYRUGU_BOS"
    return False, "KOMUT_KUYRUGU_TEMIZLEME_SINIRI_ASILDI"


def telemetri_kuyrugu_isle(baglanti, maks_adim):
    """telemetri_master kuyruğunu bloklamadan boşaltır; en yeni veriyi saklar. (True, bosaldi_mi)"""
    master = baglanti["telemetri_master"]
    durum = baglanti["telem"]
    for _ in range(maks_adim):
        try:
            msg = master.recv_match(type=["LOCAL_POSITION_NED", "ATTITUDE", "HEARTBEAT"], blocking=False)
        except Exception as hata:
            return False, "TELEMETRI_OKUNAMADI: " + str(hata)
        if msg is None:
            return True, True
        if msg.get_srcSystem() != baglanti["hedef_sistem"]:
            continue
        simdi = time.monotonic()
        tip = msg.get_type()
        if tip == "LOCAL_POSITION_NED":
            if durum["ned_boot_ms"] is None or msg.time_boot_ms > durum["ned_boot_ms"]:
                durum["ned"] = {"x": msg.x, "y": msg.y, "z": msg.z, "vx": msg.vx, "vy": msg.vy, "vz": msg.vz}
                durum["ned_boot_ms"] = msg.time_boot_ms
                durum["ned_t"] = simdi
        elif tip == "ATTITUDE":
            if durum["att_boot_ms"] is None or msg.time_boot_ms > durum["att_boot_ms"]:
                durum["attitude"] = {"roll": msg.roll, "pitch": msg.pitch, "yaw": msg.yaw}
                durum["att_boot_ms"] = msg.time_boot_ms
                durum["att_t"] = simdi
        elif tip == "HEARTBEAT":
            if msg.type == mavutil.mavlink.MAV_TYPE_GCS or msg.autopilot == mavutil.mavlink.MAV_AUTOPILOT_INVALID:
                continue
            esleme = mavutil.mode_mapping_bynumber(msg.type)
            if esleme is not None and msg.custom_mode in esleme:
                mod = esleme[msg.custom_mode]
            else:
                mod = "BILINMIYOR(custom_mode=" + str(msg.custom_mode) + ")"
            durum["armed"] = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            durum["mod"] = mod
            durum["hb_t"] = simdi
    return True, False


def telemetri_guncelle(baglanti, mav_ayar):
    ok, bosaldi = telemetri_kuyrugu_isle(baglanti, mav_ayar["maks_kuyruk_temizleme_adimi"])
    if not ok:
        return False, bosaldi
    if not bosaldi:
        return False, "TELEMETRI_KUYRUK_TEMIZLEME_SINIRI_ASILDI (en yeni veri garanti edilemez)"
    durum = baglanti["telem"]
    simdi = time.monotonic()
    yaslar = {}
    for ad, zaman_anahtari in (("ned", "ned_t"), ("attitude", "att_t"), ("heartbeat", "hb_t")):
        if durum[zaman_anahtari] is None:
            return False, "VERI_YOK: " + ad + " henüz hiç alınmadı"
        yaslar[ad] = simdi - durum[zaman_anahtari]
        if yaslar[ad] > mav_ayar["maks_veri_yasi_sn"]:
            return False, ("VERI_ESKI: " + ad + " yaşı=" + str(yaslar[ad])
                           + " sn > maks_veri_yasi_sn=" + str(mav_ayar["maks_veri_yasi_sn"]))
    return True, {
        "ned": dict(durum["ned"]),
        "attitude": dict(durum["attitude"]),
        "armed": durum["armed"],
        "mod": durum["mod"],
        "irtifa_m": -durum["ned"]["z"],
        "yas_sn": yaslar,
    }


def telemetri_hazir_bekle(baglanti, mav_ayar):
    bitis = time.monotonic() + mav_ayar["ilk_telemetri_timeout_sn"]
    son_mesaj = "hiç denenmedi"
    while time.monotonic() < bitis:
        ok, sonuc = telemetri_guncelle(baglanti, mav_ayar)
        if ok:
            return True, sonuc
        son_mesaj = sonuc
        time.sleep(mav_ayar["bekleme_poll_sn"])
    return False, "ILK_TELEMETRI_TIMEOUT: " + str(son_mesaj)


# --------------------------------------------------------------------------
# Bağlantı
# --------------------------------------------------------------------------
def baglanti_kapat(baglanti):
    hatalar = []
    for ad in ("komut_master", "telemetri_master"):
        master = baglanti.get(ad)
        if master is None:
            continue
        try:
            master.close()
        except Exception as hata:
            hatalar.append(ad + ": " + str(hata))
        baglanti[ad] = None
    if hatalar:
        return False, "KAPATMA_HATASI: " + " | ".join(hatalar)
    return True, "BAGLANTILAR_KAPATILDI"


def hata_ile_kapat(baglanti, mesaj):
    kapat_ok, kapat_mesaj = baglanti_kapat(baglanti)
    if not kapat_ok:
        return False, mesaj + " | " + kapat_mesaj
    return False, mesaj


def heartbeat_dogrula(master, timeout_sn):
    """GCS heartbeat'lerini atlayarak timeout içinde gerçek otopilot heartbeat'ini doğrular."""
    bitis = time.monotonic() + timeout_sn
    son_neden = "HEARTBEAT_GELMEDI_TIMEOUT"
    while time.monotonic() < bitis:
        kalan = bitis - time.monotonic()
        if kalan <= 0:
            break
        try:
            hb = master.recv_match(type="HEARTBEAT", blocking=True, timeout=kalan)
        except Exception as hata:
            return False, "HEARTBEAT_ISTISNA: " + str(hata)
        if hb is None:
            break
        if hb.type == mavutil.mavlink.MAV_TYPE_GCS or hb.autopilot == mavutil.mavlink.MAV_AUTOPILOT_INVALID:
            son_neden = "SADECE_GCS_HEARTBEAT_ALINDI(type=" + str(hb.type) + ")"
            continue
        src_sys = hb.get_srcSystem()
        src_comp = hb.get_srcComponent()
        if src_sys == 0:
            son_neden = "HEDEF_SISTEM_BELIRLENEMEDI"
            continue
        master.target_system = src_sys
        master.target_component = src_comp
        return True, hb
    return False, son_neden


def mavlink_baglan(mav_ayar):
    baglanti = {
        "komut_master": None, "telemetri_master": None,
        "hedef_sistem": None, "hedef_bilesen": None, "arac_tipi": None,
        "telem": {
            "ned": None, "ned_boot_ms": None, "ned_t": None,
            "attitude": None, "att_boot_ms": None, "att_t": None,
            "armed": None, "mod": None, "hb_t": None,
        },
    }
    try:
        baglanti["komut_master"] = mavutil.mavlink_connection(mav_ayar["komut_adresi"])
        baglanti["telemetri_master"] = mavutil.mavlink_connection(mav_ayar["telemetri_adresi"])
    except Exception as hata:
        return hata_ile_kapat(baglanti, "BAGLANTI_ACILAMADI: " + str(hata))

    ok, hb_komut = heartbeat_dogrula(baglanti["komut_master"], mav_ayar["heartbeat_timeout_sn"])
    if not ok:
        return hata_ile_kapat(baglanti, "komut_master: " + str(hb_komut))
    ok, hb_telem = heartbeat_dogrula(baglanti["telemetri_master"], mav_ayar["heartbeat_timeout_sn"])
    if not ok:
        return hata_ile_kapat(baglanti, "telemetri_master: " + str(hb_telem))
    if baglanti["komut_master"].target_system != baglanti["telemetri_master"].target_system:
        return hata_ile_kapat(baglanti, "Çift istemci farklı sistem ID'lerine bağlandı")

    baglanti["hedef_sistem"] = baglanti["komut_master"].target_system
    baglanti["hedef_bilesen"] = baglanti["komut_master"].target_component
    baglanti["arac_tipi"] = hb_komut.type

    tm = baglanti["telemetri_master"]
    for ad, aralik_us in mav_ayar["mesaj_araliklari_us"].items():
        mesaj_id = getattr(mavutil.mavlink, "MAVLINK_MSG_ID_" + ad, None)
        if mesaj_id is None:
            return hata_ile_kapat(baglanti, "Bilinmeyen mesaj adı (mesaj_araliklari_us): " + ad)
        try:
            tm.mav.command_long_send(
                tm.target_system, tm.target_component,
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                mesaj_id, aralik_us, 0, 0, 0, 0, 0)
        except Exception as hata:
            return hata_ile_kapat(baglanti, "MESAJ_ARALIGI_ISTENEMEDI(" + ad + "): " + str(hata))

    ok, sonuc = telemetri_hazir_bekle(baglanti, mav_ayar)
    if not ok:
        return hata_ile_kapat(baglanti, str(sonuc))
    return True, baglanti


# --------------------------------------------------------------------------
# Komut + ACK
# --------------------------------------------------------------------------
def komut_ack_bekle(baglanti, beklenen_komut, timeout_sn):
    """Yalnızca beklenen_komut için COMMAND_ACK bekler. IN_PROGRESS nihai sonuç değildir; beklenir."""
    master = baglanti["komut_master"]
    bitis = time.monotonic() + timeout_sn
    while time.monotonic() < bitis:
        kalan = bitis - time.monotonic()
        if kalan <= 0:
            break
        try:
            msg = master.recv_match(type="COMMAND_ACK", blocking=True, timeout=kalan)
        except Exception as hata:
            return False, "ACK_OKUMA_ISTISNASI: " + str(hata)
        if msg is None:
            break
        if msg.command != beklenen_komut or msg.get_srcSystem() != baglanti["hedef_sistem"]:
            continue
        if msg.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
            return True, "KABUL"
        if msg.result == mavutil.mavlink.MAV_RESULT_IN_PROGRESS:
            continue
        return False, "REDDEDILDI(kod=" + str(msg.result) + ")"
    return False, "ACK_GELMEDI_TIMEOUT"


def komut_gonder_ve_ack(baglanti, komut_id, parametreler, mav_ayar):
    ok, mesaj = komut_kuyrugunu_temizle(baglanti, mav_ayar["maks_komut_kuyruk_temizleme_adimi"])
    if not ok:
        return False, mesaj
    try:
        baglanti["komut_master"].mav.command_long_send(
            baglanti["hedef_sistem"], baglanti["hedef_bilesen"], komut_id, 0, *parametreler)
    except Exception as hata:
        return False, "KOMUT_GONDERILEMEDI: " + str(hata)
    return komut_ack_bekle(baglanti, komut_id, mav_ayar["ack_timeout_sn"])


def mod_degistir(baglanti, mod_adi, mav_ayar):
    esleme = mavutil.mode_mapping_byname(baglanti["arac_tipi"])
    if esleme is None or mod_adi.upper() not in esleme:
        return False, "BILINMEYEN_MOD: " + mod_adi
    hedef_mod = mod_adi.upper()

    ok, bosaldi = telemetri_kuyrugu_isle(baglanti, mav_ayar["maks_kuyruk_temizleme_adimi"])
    if not ok:
        return False, bosaldi
    if not bosaldi:
        return False, "TELEMETRI_KUYRUK_TEMIZLEME_SINIRI_ASILDI"
    gonderim_zamani = time.monotonic()

    ok, mesaj = komut_gonder_ve_ack(
        baglanti, mavutil.mavlink.MAV_CMD_DO_SET_MODE,
        [mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, esleme[hedef_mod], 0, 0, 0, 0, 0], mav_ayar)
    if not ok:
        return False, "MOD_KOMUTU_ACK_HATASI(" + hedef_mod + "): " + mesaj

    bitis = time.monotonic() + mav_ayar["mod_dogrulama_timeout_sn"]
    son_mod = "heartbeat yok"
    while time.monotonic() < bitis:
        ok, bosaldi = telemetri_kuyrugu_isle(baglanti, mav_ayar["maks_kuyruk_temizleme_adimi"])
        if not ok:
            return False, bosaldi
        if not bosaldi:
            return False, "TELEMETRI_KUYRUK_TEMIZLEME_SINIRI_ASILDI"
        durum = baglanti["telem"]
        if durum["hb_t"] is not None and durum["hb_t"] > gonderim_zamani:
            son_mod = durum["mod"]
            if durum["mod"] == hedef_mod:
                return True, "MOD_DOGRULANDI(" + hedef_mod + ")"
        time.sleep(mav_ayar["bekleme_poll_sn"])
    return False, "MOD_DOGRULANAMADI_TIMEOUT(beklenen=" + hedef_mod + ", son=" + str(son_mod) + ")"


def arm_et(baglanti, mav_ayar):
    ok, bosaldi = telemetri_kuyrugu_isle(baglanti, mav_ayar["maks_kuyruk_temizleme_adimi"])
    if not ok:
        return False, bosaldi
    if not bosaldi:
        return False, "TELEMETRI_KUYRUK_TEMIZLEME_SINIRI_ASILDI"
    gonderim_zamani = time.monotonic()

    ok, mesaj = komut_gonder_ve_ack(
        baglanti, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, [1, 0, 0, 0, 0, 0, 0], mav_ayar)
    if not ok:
        return False, "ARM_ACK_HATASI: " + mesaj

    bitis = time.monotonic() + mav_ayar["arm_timeout_sn"]
    while time.monotonic() < bitis:
        ok, bosaldi = telemetri_kuyrugu_isle(baglanti, mav_ayar["maks_kuyruk_temizleme_adimi"])
        if not ok:
            return False, bosaldi
        if not bosaldi:
            return False, "TELEMETRI_KUYRUK_TEMIZLEME_SINIRI_ASILDI"
        durum = baglanti["telem"]
        if durum["hb_t"] is not None and durum["hb_t"] > gonderim_zamani and durum["armed"] is True:
            return True, "ARM_DOGRULANDI"
        time.sleep(mav_ayar["bekleme_poll_sn"])
    return False, "ARM_DOGRULANAMADI_TIMEOUT(heartbeat armed bitini göstermedi)"


def kalkis_yap(baglanti, hedef_irtifa_m, ucus_ayar, mav_ayar):
    if not (sayi_mi(hedef_irtifa_m) and hedef_irtifa_m > 0):
        return False, "hedef_irtifa_m pozitif sayı olmalı"
    ok, mesaj = mod_degistir(baglanti, ucus_ayar["kalkis_modu"], mav_ayar)
    if not ok:
        return False, "KALKIS_MOD: " + mesaj
    ok, mesaj = arm_et(baglanti, mav_ayar)
    if not ok:
        return False, "KALKIS_ARM: " + mesaj
    ok, mesaj = komut_gonder_ve_ack(
        baglanti, mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, [0, 0, 0, 0, 0, 0, hedef_irtifa_m], mav_ayar)
    if not ok:
        return False, "KALKIS_TAKEOFF_ACK: " + mesaj

    bitis = time.monotonic() + ucus_ayar["kalkis_timeout_sn"]
    son_mesaj = "telemetri yok"
    while time.monotonic() < bitis:
        ok, sonuc = telemetri_guncelle(baglanti, mav_ayar)
        if ok:
            irtifa = sonuc["irtifa_m"]
            son_mesaj = "irtifa=" + str(irtifa)
            if abs(irtifa - hedef_irtifa_m) <= ucus_ayar["irtifa_tolerans_m"]:
                return True, "IRTIFA_DOGRULANDI(" + str(irtifa) + " m)"
        else:
            son_mesaj = str(sonuc)
        time.sleep(mav_ayar["bekleme_poll_sn"])
    return False, "KALKIS_IRTIFA_TIMEOUT(hedef=" + str(hedef_irtifa_m) + ", son: " + son_mesaj + ")"


def gimbal_egim_ayarla(baglanti, pitch_deg, mav_ayar):
    if not sayi_mi(pitch_deg):
        return False, "pitch_deg sonlu sayı olmalı"
    return komut_gonder_ve_ack(
        baglanti, mavutil.mavlink.MAV_CMD_DO_MOUNT_CONTROL,
        [pitch_deg, 0, 0, 0, 0, 0, mavutil.mavlink.MAV_MOUNT_MODE_MAVLINK_TARGETING], mav_ayar)


# --------------------------------------------------------------------------
# Hız komutları
# --------------------------------------------------------------------------
def hiz_komutu_gonder(baglanti, vn, ve, vd, limit_ayar):
    for ad, deger in (("vn", vn), ("ve", ve), ("vd", vd)):
        if not sayi_mi(deger):
            return False, "HIZ_GECERSIZ: " + ad + " sonlu sayı değil"
    yatay = math.hypot(vn, ve)
    if yatay > limit_ayar["maks_yatay_hiz_mps"]:
        oran = limit_ayar["maks_yatay_hiz_mps"] / yatay
        vn = vn * oran
        ve = ve * oran
    vd = min(max(vd, -limit_ayar["maks_yukselme_hizi_mps"]), limit_ayar["maks_alcalma_hizi_mps"])

    tm = mavutil.mavlink
    tip_maskesi = (
        tm.POSITION_TARGET_TYPEMASK_X_IGNORE | tm.POSITION_TARGET_TYPEMASK_Y_IGNORE
        | tm.POSITION_TARGET_TYPEMASK_Z_IGNORE
        | tm.POSITION_TARGET_TYPEMASK_AX_IGNORE | tm.POSITION_TARGET_TYPEMASK_AY_IGNORE
        | tm.POSITION_TARGET_TYPEMASK_AZ_IGNORE
        | tm.POSITION_TARGET_TYPEMASK_YAW_IGNORE | tm.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE
    )
    try:
        baglanti["komut_master"].mav.set_position_target_local_ned_send(
            0, baglanti["hedef_sistem"], baglanti["hedef_bilesen"],
            tm.MAV_FRAME_LOCAL_NED, tip_maskesi,
            0, 0, 0, vn, ve, vd, 0, 0, 0, 0, 0)
    except Exception as hata:
        return False, "HIZ_KOMUTU_GONDERILEMEDI: " + str(hata)
    return True, (vn, ve, vd)


def hiz_komutu_sureli_uygula(baglanti, vn, ve, vd, sure_sn, limit_ayar, mav_ayar):
    if not (sayi_mi(sure_sn) and sure_sn > 0):
        return False, "sure_sn pozitif sayı olmalı"
    adim_suresi = 1.0 / limit_ayar["hiz_komut_hz"]
    baslangic = time.monotonic()
    hedef_zaman = baslangic
    onceki = None
    araliklar = []
    adim = 0
    uygulanan = None
    while time.monotonic() - baslangic < sure_sn:
        if adim >= limit_ayar["hiz_komut_maks_adim"]:
            return False, "HIZ_KOMUT_MAKS_ADIM_ASILDI"
        simdi = time.monotonic()
        if onceki is not None:
            araliklar.append(simdi - onceki)
        onceki = simdi
        ok, uygulanan = hiz_komutu_gonder(baglanti, vn, ve, vd, limit_ayar)
        if not ok:
            return False, str(uygulanan)
        adim += 1
        hedef_zaman += adim_suresi
        kalan = hedef_zaman - time.monotonic()
        if kalan > 0:
            time.sleep(kalan)
        else:
            hedef_zaman = time.monotonic()

    if len(araliklar) == 0 or sum(araliklar) <= 0:
        return False, "HZ_OLCULEMEDI (yeterli adım yok)"
    ortalama_hz = len(araliklar) / sum(araliklar)
    if ortalama_hz < limit_ayar["min_hiz_komut_hz"]:
        return False, ("HIZ_KOMUT_HZ_YETERSIZ: ortalama=" + str(ortalama_hz)
                       + " Hz < min=" + str(limit_ayar["min_hiz_komut_hz"]) + " Hz")

    sonuc = {"ortalama_hz": ortalama_hz, "adim": adim, "uygulanan": uygulanan}
    if limit_ayar["hiz_dogrulama_aktif"]:
        ok, telem = telemetri_guncelle(baglanti, mav_ayar)
        if not ok:
            return False, "HIZ_DOGRULAMA_TELEMETRISI_YOK: " + str(telem)
        hata = math.dist(
            (telem["ned"]["vx"], telem["ned"]["vy"], telem["ned"]["vz"]), uygulanan)
        sonuc["hiz_hatasi_mps"] = hata
        if hata > limit_ayar["hiz_dogrulama_tolerans_mps"]:
            return False, ("HIZ_TAKIP_DOGRULANAMADI: hata=" + str(hata) + " m/s > tolerans="
                           + str(limit_ayar["hiz_dogrulama_tolerans_mps"]))
    return True, sonuc


# --------------------------------------------------------------------------
# Güvenli RTL
# --------------------------------------------------------------------------
def guvenli_rtl(baglanti, ucus_ayar, mav_ayar):
    ok, telem = telemetri_guncelle(baglanti, mav_ayar)
    if ok and telem["armed"] is False:
        return True, "ZATEN_DISARM"

    son_mesaj = "hiç denenmedi"
    mod_tamam = False
    for _ in range(ucus_ayar["rtl_deneme_sayisi"]):
        ok, mesaj = mod_degistir(baglanti, ucus_ayar["rtl_modu"], mav_ayar)
        if ok:
            mod_tamam = True
            break
        son_mesaj = mesaj
    if not mod_tamam:
        return False, "RTL_MODU_DOGRULANAMADI: " + son_mesaj

    bitis = time.monotonic() + ucus_ayar["rtl_timeout_sn"]
    son_mesaj = "telemetri yok"
    while time.monotonic() < bitis:
        ok, telem = telemetri_guncelle(baglanti, mav_ayar)
        if ok:
            if telem["armed"] is False:
                return True, "RTL_TAMAM_DISARM_DOGRULANDI"
            son_mesaj = "irtifa=" + str(telem["irtifa_m"]) + " m, hala armed"
        else:
            son_mesaj = str(telem)
        time.sleep(mav_ayar["bekleme_poll_sn"])
    return False, "RTL_TIMEOUT_DISARM_DOGRULANAMADI(son: " + son_mesaj + ")"
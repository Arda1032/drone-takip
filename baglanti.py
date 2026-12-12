"""
baglanti.py - Aşama 2A: ArduPilot SITL için çift MAVLink istemcisi (pymavlink).

- komut_master     : yalnızca komut + COMMAND_ACK (bloklayan, timeout'lu). Telemetri için KULLANILMAZ.
- telemetri_master : yalnızca LOCAL_POSITION_NED / ATTITUDE / HEARTBEAT (bloklamayan, en yeni veri).
Ayarlar main.py sabitlerinden sözlük olarak gelir.
Tüm fonksiyonlar bool veya (bool, veri) döner ve çağrıldığı her yerde kontrol edilir.
"""

import math
import time

from pymavlink import mavutil

MAV_LANDED_STATE_UNDEFINED = getattr(mavutil.mavlink, "MAV_LANDED_STATE_UNDEFINED", 0)
MAV_LANDED_STATE_ON_GROUND = getattr(mavutil.mavlink, "MAV_LANDED_STATE_ON_GROUND", 1)
MAV_LANDED_STATE_IN_AIR = getattr(mavutil.mavlink, "MAV_LANDED_STATE_IN_AIR", 2)
MAV_LANDED_STATE_TAKEOFF = getattr(mavutil.mavlink, "MAV_LANDED_STATE_TAKEOFF", 3)
MAV_LANDED_STATE_LANDING = getattr(mavutil.mavlink, "MAV_LANDED_STATE_LANDING", 4)

_LANDED_STATE_ADLARI = {
    MAV_LANDED_STATE_UNDEFINED: "UNDEFINED",
    MAV_LANDED_STATE_ON_GROUND: "ON_GROUND",
    MAV_LANDED_STATE_IN_AIR: "IN_AIR",
    MAV_LANDED_STATE_TAKEOFF: "TAKEOFF",
    MAV_LANDED_STATE_LANDING: "LANDING",
}


def landed_state_adi(kod):
    if kod is None:
        return "YOK"
    return _LANDED_STATE_ADLARI.get(kod, "BILINMIYOR") + "(" + str(kod) + ")"


# --------------------------------------------------------------------------
# Ayar doğrulama
# --------------------------------------------------------------------------
def sayi_mi(deger):
    return isinstance(deger, (int, float)) and not isinstance(deger, bool) and math.isfinite(deger)


def tam_sayi_mi(deger):
    return isinstance(deger, int) and not isinstance(deger, bool)


def ayar_dogrula(mav_ayar, ucus_ayar):
    if not (mav_ayar.get("komut_adresi") and mav_ayar.get("telemetri_adresi")):
        return False, "mavlink komut/telemetri adresi boş olamaz"
    if ucus_ayar["min_hiz_komut_hz"] <= 0 or ucus_ayar["hiz_komut_hz"] < ucus_ayar["min_hiz_komut_hz"]:
        return False, "ucus.hiz_komut_hz >= min_hiz_komut_hz > 0 olmalı"
    for ad in ("maks_yatay_hiz_mps", "maks_yukselme_hizi_mps", "maks_alcalma_hizi_mps"):
        if not (sayi_mi(ucus_ayar.get(ad)) and ucus_ayar[ad] > 0):
            return False, "ucus." + ad + " pozitif sayı olmalı"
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
    tipler = [
        "LOCAL_POSITION_NED", "ATTITUDE", "HEARTBEAT",
        "EXTENDED_SYS_STATE", "MOUNT_STATUS", "MOUNT_ORIENTATION", "GIMBAL_DEVICE_ATTITUDE_STATUS",
    ]
    for _ in range(maks_adim):
        try:
            msg = master.recv_match(type=tipler, blocking=False)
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
        elif tip == "EXTENDED_SYS_STATE":
            durum["landed_state"] = int(msg.landed_state)
            durum["landed_t"] = simdi
        elif tip == "MOUNT_STATUS":
            durum["gimbal_pitch_deg"] = float(msg.pointing_a) / 100.0
            durum["gimbal_t"] = simdi
        elif tip == "MOUNT_ORIENTATION":
            durum["gimbal_pitch_deg"] = float(msg.pitch)
            durum["gimbal_t"] = simdi
        elif tip == "GIMBAL_DEVICE_ATTITUDE_STATUS":
            q = getattr(msg, "q", None)
            if q is not None and len(q) == 4:
                w, x, y, z = float(q[0]), float(q[1]), float(q[2]), float(q[3])
                sinp = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
                durum["gimbal_pitch_deg"] = math.degrees(math.asin(sinp))
                durum["gimbal_t"] = simdi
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
    landed_state = durum.get("landed_state")
    gimbal_pitch = durum.get("gimbal_pitch_deg")
    gimbal_yas = None if durum.get("gimbal_t") is None else (simdi - durum["gimbal_t"])
    return True, {
        "ned": dict(durum["ned"]),
        "attitude": dict(durum["attitude"]),
        "armed": durum["armed"],
        "mod": durum["mod"],
        "irtifa_m": -durum["ned"]["z"],
        "landed_state": landed_state,
        "landed_state_adi": landed_state_adi(landed_state),
        "gimbal_pitch_deg": gimbal_pitch,
        "gimbal_yas_sn": gimbal_yas,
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
            "landed_state": None, "landed_t": None,
            "gimbal_pitch_deg": None, "gimbal_t": None,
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
def _ekran_tazele(ekran_guncelle, etiket, bilgi=""):
    if callable(ekran_guncelle):
        try:
            ekran_guncelle(etiket, bilgi)
        except Exception:
            pass


def ekranli_bekle(sure_sn, ekran_guncelle=None, etiket="BEKLEME", bilgi="", poll_sn=0.05):
    """Belirtilen süre boyunca canlı kamera penceresini dondurmadan bekler."""
    bitis = time.monotonic() + max(0.0, float(sure_sn))
    if not callable(ekran_guncelle):
        if sure_sn > 0:
            time.sleep(sure_sn)
        return
    while True:
        _ekran_tazele(ekran_guncelle, etiket, bilgi)
        kalan = bitis - time.monotonic()
        if kalan <= 0:
            break
        time.sleep(min(poll_sn, kalan))


def komut_ack_bekle(baglanti, beklenen_komut, timeout_sn, ekran_guncelle=None, ekran_etiket="KOMUT"):
    """Yalnızca beklenen_komut için COMMAND_ACK bekler. IN_PROGRESS nihai sonuç değildir; beklenir."""
    master = baglanti["komut_master"]
    bitis = time.monotonic() + timeout_sn
    while time.monotonic() < bitis:
        kalan = bitis - time.monotonic()
        if kalan <= 0:
            break
        dilim = min(kalan, 0.05) if callable(ekran_guncelle) else kalan
        try:
            msg = master.recv_match(type="COMMAND_ACK", blocking=True, timeout=dilim)
        except Exception as hata:
            return False, "ACK_OKUMA_ISTISNASI: " + str(hata)
        _ekran_tazele(ekran_guncelle, ekran_etiket, "ACK bekleniyor")
        if msg is None:
            if callable(ekran_guncelle):
                continue
            break
        if msg.command != beklenen_komut or msg.get_srcSystem() != baglanti["hedef_sistem"]:
            continue
        if msg.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
            return True, "KABUL"
        if msg.result == mavutil.mavlink.MAV_RESULT_IN_PROGRESS:
            continue
        return False, "REDDEDILDI(kod=" + str(msg.result) + ")"
    return False, "ACK_GELMEDI_TIMEOUT"


def komut_gonder_ve_ack(baglanti, komut_id, parametreler, mav_ayar, ekran_guncelle=None, ekran_etiket="KOMUT"):
    ok, mesaj = komut_kuyrugunu_temizle(baglanti, mav_ayar["maks_komut_kuyruk_temizleme_adimi"])
    if not ok:
        return False, mesaj
    try:
        baglanti["komut_master"].mav.command_long_send(
            baglanti["hedef_sistem"], baglanti["hedef_bilesen"], komut_id, 0, *parametreler)
    except Exception as hata:
        return False, "KOMUT_GONDERILEMEDI: " + str(hata)
    return komut_ack_bekle(
        baglanti, komut_id, mav_ayar["ack_timeout_sn"],
        ekran_guncelle=ekran_guncelle, ekran_etiket=ekran_etiket,
    )


def mod_degistir(baglanti, mod_adi, mav_ayar, ekran_guncelle=None):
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
        [mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, esleme[hedef_mod], 0, 0, 0, 0, 0], mav_ayar,
        ekran_guncelle=ekran_guncelle, ekran_etiket="MOD:" + hedef_mod,
    )
    if not ok:
        return False, "MOD_KOMUTU_ACK_HATASI(" + hedef_mod + "): " + mesaj

    bitis = time.monotonic() + mav_ayar["mod_dogrulama_timeout_sn"]
    son_mod = "heartbeat yok"
    poll_sn = min(mav_ayar["bekleme_poll_sn"], 0.05) if callable(ekran_guncelle) else mav_ayar["bekleme_poll_sn"]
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
                _ekran_tazele(ekran_guncelle, "MOD:" + hedef_mod, "DOGRULANDI")
                return True, "MOD_DOGRULANDI(" + hedef_mod + ")"
        _ekran_tazele(ekran_guncelle, "MOD:" + hedef_mod, "bekleniyor (son=" + str(son_mod) + ")")
        time.sleep(poll_sn)
    return False, "MOD_DOGRULANAMADI_TIMEOUT(beklenen=" + hedef_mod + ", son=" + str(son_mod) + ")"


def arm_et(baglanti, mav_ayar, ekran_guncelle=None):
    ok, bosaldi = telemetri_kuyrugu_isle(baglanti, mav_ayar["maks_kuyruk_temizleme_adimi"])
    if not ok:
        return False, bosaldi
    if not bosaldi:
        return False, "TELEMETRI_KUYRUK_TEMIZLEME_SINIRI_ASILDI"
    gonderim_zamani = time.monotonic()

    ok, mesaj = komut_gonder_ve_ack(
        baglanti, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, [1, 0, 0, 0, 0, 0, 0], mav_ayar,
        ekran_guncelle=ekran_guncelle, ekran_etiket="ARM",
    )
    if not ok:
        return False, "ARM_ACK_HATASI: " + mesaj

    bitis = time.monotonic() + mav_ayar["arm_timeout_sn"]
    poll_sn = min(mav_ayar["bekleme_poll_sn"], 0.05) if callable(ekran_guncelle) else mav_ayar["bekleme_poll_sn"]
    while time.monotonic() < bitis:
        ok, bosaldi = telemetri_kuyrugu_isle(baglanti, mav_ayar["maks_kuyruk_temizleme_adimi"])
        if not ok:
            return False, bosaldi
        if not bosaldi:
            return False, "TELEMETRI_KUYRUK_TEMIZLEME_SINIRI_ASILDI"
        durum = baglanti["telem"]
        if durum["hb_t"] is not None and durum["hb_t"] > gonderim_zamani and durum["armed"] is True:
            _ekran_tazele(ekran_guncelle, "ARM", "DOGRULANDI")
            return True, "ARM_DOGRULANDI"
        _ekran_tazele(ekran_guncelle, "ARM", "motorlar hazırlanıyor")
        time.sleep(poll_sn)
    return False, "ARM_DOGRULANAMADI_TIMEOUT(heartbeat armed bitini göstermedi)"


def kalkis_yap(baglanti, hedef_irtifa_m, ucus_ayar, mav_ayar, ekran_guncelle=None):
    if not (sayi_mi(hedef_irtifa_m) and hedef_irtifa_m > 0):
        return False, "hedef_irtifa_m pozitif sayı olmalı"
    ok, mesaj = mod_degistir(baglanti, ucus_ayar["kalkis_modu"], mav_ayar, ekran_guncelle=ekran_guncelle)
    if not ok:
        return False, "KALKIS_MOD: " + mesaj

    arm_ok = False
    arm_mesaj = "denenmedi"
    for deneme in range(3):
        ok, arm_mesaj = arm_et(baglanti, mav_ayar, ekran_guncelle=ekran_guncelle)
        if ok:
            arm_ok = True
            break
        if deneme < 2:
            ekranli_bekle(1.0, ekran_guncelle, "ARM_TEKRAR", "deneme " + str(deneme + 2) + "/3")
    if not arm_ok:
        return False, "KALKIS_ARM: " + arm_mesaj

    ok, mesaj = komut_gonder_ve_ack(
        baglanti, mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, [0, 0, 0, 0, 0, 0, hedef_irtifa_m], mav_ayar,
        ekran_guncelle=ekran_guncelle, ekran_etiket="KALKIS",
    )
    if not ok:
        return False, "KALKIS_TAKEOFF_ACK: " + mesaj

    bitis = time.monotonic() + ucus_ayar["kalkis_timeout_sn"]
    son_mesaj = "telemetri yok"
    poll_sn = min(mav_ayar["bekleme_poll_sn"], 0.05) if callable(ekran_guncelle) else mav_ayar["bekleme_poll_sn"]
    while time.monotonic() < bitis:
        ok, sonuc = telemetri_guncelle(baglanti, mav_ayar)
        if ok:
            irtifa = sonuc["irtifa_m"]
            ls = sonuc.get("landed_state")
            ls_adi = sonuc.get("landed_state_adi", "YOK")
            havada = (ls is None) or (ls in (MAV_LANDED_STATE_IN_AIR, MAV_LANDED_STATE_TAKEOFF))
            son_mesaj = "irtifa=" + str(round(irtifa, 2)) + " m, landed_state=" + ls_adi
            _ekran_tazele(
                ekran_guncelle, "KALKIS",
                "h=" + str(round(irtifa, 2)) + "/" + str(round(hedef_irtifa_m, 1)) + " m | " + ls_adi,
            )
            if abs(irtifa - hedef_irtifa_m) <= ucus_ayar["irtifa_tolerans_m"] and havada:
                return True, (
                    "MOD=" + ucus_ayar["kalkis_modu"] + " | ARM_DOGRULANDI | IRTIFA_DOGRULANDI("
                    + str(round(irtifa, 2)) + " m) | landed_state=" + ls_adi
                )
        else:
            son_mesaj = str(sonuc)
            _ekran_tazele(ekran_guncelle, "KALKIS", son_mesaj)
        time.sleep(poll_sn)
    return False, "KALKIS_IRTIFA_TIMEOUT(hedef=" + str(hedef_irtifa_m) + ", son: " + son_mesaj + ")"


def gimbal_egim_ayarla(baglanti, pitch_deg, mav_ayar, ekran_guncelle=None):
    if not sayi_mi(pitch_deg):
        return False, "pitch_deg sonlu sayı olmalı"
    return komut_gonder_ve_ack(
        baglanti, mavutil.mavlink.MAV_CMD_DO_MOUNT_CONTROL,
        [pitch_deg, 0, 0, 0, 0, 0, mavutil.mavlink.MAV_MOUNT_MODE_MAVLINK_TARGETING], mav_ayar,
        ekran_guncelle=ekran_guncelle, ekran_etiket="GIMBAL",
    )


def gimbal_egim_ayarla_ve_dogrula(baglanti, pitch_deg, mav_ayar, yerlesme_sn=2.0, tolerans_deg=10.0, timeout_sn=5.0,
                                  ekran_guncelle=None):
    """
    Gimbal eğimini ayarlar; MOUNT_STATUS / MOUNT_ORIENTATION / GIMBAL_DEVICE_ATTITUDE_STATUS telemetrisi geliyorsa
    gimbalin gerçekten aşağıya (pitch_deg ± tolerans_deg) baktığını doğrular.
    """
    ok, mesaj = gimbal_egim_ayarla(baglanti, pitch_deg, mav_ayar, ekran_guncelle=ekran_guncelle)
    if not ok:
        return False, "GIMBAL_KOMUT_HATASI: " + str(mesaj)

    baslangic = time.monotonic()
    tekrar_gonderildi = False
    son_olcum = None
    en_az_bekleme = baslangic + max(0.0, float(yerlesme_sn))
    bitis = baslangic + max(float(timeout_sn), float(yerlesme_sn))
    poll_sn = min(mav_ayar["bekleme_poll_sn"], 0.05) if callable(ekran_guncelle) else mav_ayar["bekleme_poll_sn"]

    while time.monotonic() < bitis:
        ok_t, telem = telemetri_guncelle(baglanti, mav_ayar)
        if ok_t and telem.get("gimbal_pitch_deg") is not None:
            son_olcum = telem["gimbal_pitch_deg"]
            _ekran_tazele(
                ekran_guncelle, "GIMBAL_KONTROL",
                "hedef=" + str(pitch_deg) + " deg | olculen=" + str(round(son_olcum, 1)) + " deg",
            )
            if abs(son_olcum - pitch_deg) <= tolerans_deg and time.monotonic() >= en_az_bekleme:
                return True, (
                    "GIMBAL_ASAGI_DOGRULANDI(hedef=" + str(pitch_deg)
                    + " deg, olculen=" + str(round(son_olcum, 1)) + " deg)"
                )
            if not tekrar_gonderildi and time.monotonic() >= en_az_bekleme:
                tekrar_gonderildi = True
                gimbal_egim_ayarla(baglanti, pitch_deg, mav_ayar, ekran_guncelle=ekran_guncelle)
        else:
            _ekran_tazele(ekran_guncelle, "GIMBAL_KONTROL", "hedef=" + str(pitch_deg) + " deg (yerlesiyor)")
            if son_olcum is None and time.monotonic() >= en_az_bekleme:
                return True, (
                    "GIMBAL_KOMUT_KABUL(hedef=" + str(pitch_deg)
                    + " deg, yerlesme=" + str(round(yerlesme_sn, 1)) + " sn | gimbal telemetrisi yok)"
                )
        time.sleep(poll_sn)

    if son_olcum is not None:
        return False, (
            "GIMBAL_EGIM_DOGRULANAMADI(hedef=" + str(pitch_deg)
            + " deg, olculen=" + str(round(son_olcum, 1)) + " deg)"
        )
    return True, "GIMBAL_KOMUT_KABUL(hedef=" + str(pitch_deg) + " deg)"


# --------------------------------------------------------------------------
# Hız komutları
# --------------------------------------------------------------------------
def hiz_komutu_gonder(baglanti, ileri, sag, asagi, limit_ayar):
    for ad, deger in (("ileri", ileri), ("sag", sag), ("asagi", asagi)):
        if not sayi_mi(deger):
            return False, "HIZ_GECERSIZ: " + ad + " sonlu sayı değil"
    yatay = math.hypot(ileri, sag)
    if yatay > limit_ayar["maks_yatay_hiz_mps"]:
        oran = limit_ayar["maks_yatay_hiz_mps"] / yatay
        ileri = ileri * oran
        sag = sag * oran
    asagi = min(max(asagi, -limit_ayar["maks_yukselme_hizi_mps"]), limit_ayar["maks_alcalma_hizi_mps"])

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
            tm.MAV_FRAME_BODY_NED, tip_maskesi,
            0, 0, 0, ileri, sag, asagi, 0, 0, 0, 0, 0)
    except Exception as hata:
        return False, "HIZ_KOMUTU_GONDERILEMEDI: " + str(hata)
    return True, (ileri, sag, asagi)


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
def guvenli_rtl(baglanti, ucus_ayar, mav_ayar, ekran_guncelle=None):
    ok, telem = telemetri_guncelle(baglanti, mav_ayar)
    if ok and telem["armed"] is False:
        return True, "ZATEN_DISARM"

    son_mesaj = "hiç denenmedi"
    mod_tamam = False
    for _ in range(ucus_ayar["rtl_deneme_sayisi"]):
        ok, mesaj = mod_degistir(baglanti, ucus_ayar["rtl_modu"], mav_ayar, ekran_guncelle=ekran_guncelle)
        if ok:
            mod_tamam = True
            break
        son_mesaj = mesaj
    if not mod_tamam:
        return False, "RTL_MODU_DOGRULANAMADI: " + son_mesaj

    bitis = time.monotonic() + ucus_ayar["rtl_timeout_sn"]
    son_mesaj = "telemetri yok"
    poll_sn = min(mav_ayar["bekleme_poll_sn"], 0.05) if callable(ekran_guncelle) else mav_ayar["bekleme_poll_sn"]
    while time.monotonic() < bitis:
        ok, telem = telemetri_guncelle(baglanti, mav_ayar)
        if ok:
            ls = telem.get("landed_state")
            ls_adi = telem.get("landed_state_adi", "YOK")
            on_ground = (ls is None) or (ls == MAV_LANDED_STATE_ON_GROUND)
            son_mesaj = "irtifa=" + str(round(telem["irtifa_m"], 2)) + " m, armed=" + str(telem["armed"]) + ", landed_state=" + ls_adi
            _ekran_tazele(ekran_guncelle, "RTL", son_mesaj)
            if telem["armed"] is False and on_ground:
                return True, "RTL_TAMAM(landed_state=" + ls_adi + ", armed=False)"
        else:
            son_mesaj = str(telem)
            _ekran_tazele(ekran_guncelle, "RTL", son_mesaj)
        time.sleep(poll_sn)
    return False, "RTL_TIMEOUT_DISARM_DOGRULANAMADI(son: " + son_mesaj + ")"
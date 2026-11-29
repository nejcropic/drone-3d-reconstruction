"""Temporary Windows Wi-Fi connection using saved profiles, without passwords.

Native WLAN API avoids parsing localized netsh output. No network action on import.
https://learn.microsoft.com/windows/win32/nativewifi/native-wifi-functions
"""

from contextlib import contextmanager
import ctypes as C
from dataclasses import dataclass
import logging
import ipaddress
from pathlib import Path
import sys
import socket
import time

from ..config import load_wifi_config

logger = logging.getLogger(__name__)
DWORD = C.c_uint32


class Guid(C.Structure):
    _fields_ = [("a", DWORD), ("b", C.c_uint16), ("c", C.c_uint16), ("d", C.c_ubyte * 8)]


class Interface(C.Structure):
    _fields_ = [("guid", Guid), ("description", C.c_wchar * 256), ("state", DWORD)]


class Ssid(C.Structure):
    _fields_ = [("length", DWORD), ("data", C.c_ubyte * 32)]


class Association(C.Structure):
    _fields_ = [("ssid", Ssid), ("bss_type", DWORD), ("bssid", C.c_ubyte * 6),
                ("phy_type", DWORD), ("phy_index", DWORD), ("signal", DWORD),
                ("rx_rate", DWORD), ("tx_rate", DWORD)]


class Connection(C.Structure):
    _fields_ = [("state", DWORD), ("mode", DWORD), ("profile", C.c_wchar * 256),
                ("association", Association), ("security", DWORD * 4)]


class Parameters(C.Structure):
    _fields_ = [("mode", DWORD), ("profile", C.c_wchar_p), ("ssid", C.POINTER(Ssid)),
                ("bssid_list", C.c_void_p), ("bss_type", DWORD), ("flags", DWORD)]


class Profile(C.Structure):
    _fields_ = [("name", C.c_wchar * 256), ("flags", DWORD)]


@dataclass(frozen=True)
class WifiConnection:
    profile: str
    ssid: str


class WindowsWifi:
    def __init__(self):
        if sys.platform != "win32":
            raise RuntimeError("Samodejni Wi-Fi je podprt na Windows; nastavi wifi.enabled: false.")
        self.api = C.WinDLL("wlanapi.dll")
        pointer = C.c_void_p
        guid = C.POINTER(Guid)
        signatures = {
            "WlanOpenHandle": [DWORD, pointer, C.POINTER(DWORD), C.POINTER(pointer)],
            "WlanCloseHandle": [pointer, pointer],
            "WlanEnumInterfaces": [pointer, pointer, C.POINTER(pointer)],
            "WlanGetProfileList": [pointer, guid, pointer, C.POINTER(pointer)],
            "WlanQueryInterface": [pointer, guid, DWORD, pointer, C.POINTER(DWORD), C.POINTER(pointer), pointer],
            "WlanConnect": [pointer, guid, C.POINTER(Parameters), pointer],
            "WlanDisconnect": [pointer, guid, pointer],
        }
        for name, args in signatures.items():
            function = getattr(self.api, name)
            function.argtypes, function.restype = args, DWORD
        self.api.WlanFreeMemory.argtypes = [pointer]
        self.api.WlanFreeMemory.restype = None
        self.handle = pointer()
        version = DWORD()
        self._check(self.api.WlanOpenHandle(2, None, C.byref(version), C.byref(self.handle)))

    @staticmethod
    def _check(code):
        if code:
            error = C.WinError(code)
            raise OSError(code, f"Windows WLAN: {error.strerror}")

    def _list(self, function, item_type, *args):
        data = C.c_void_p()
        self._check(function(self.handle, *args, None, C.byref(data)))
        try:
            count = DWORD.from_address(data.value).value
            # Both WLAN lists start with count and current-index DWORDs.
            return [item_type.from_buffer_copy(C.string_at(data.value + 8 + i * C.sizeof(item_type),
                                                           C.sizeof(item_type))) for i in range(count)]
        finally:
            self.api.WlanFreeMemory(data)

    def select_interface(self):
        interfaces = self._list(self.api.WlanEnumInterfaces, Interface)
        connected = [item for item in interfaces if item.state == 1]
        candidates = connected if connected else interfaces
        if len(candidates) != 1:
            raise RuntimeError("Ni enega jasno določenega Wi-Fi vmesnika; poveži Wi-Fi ročno in izklopi wifi.enabled.")
        return candidates[0].guid

    def profiles(self, interface):
        return [item.name for item in self._list(self.api.WlanGetProfileList, Profile, C.byref(interface))]

    def current(self, interface):
        data, size = C.c_void_p(), DWORD()
        code = self.api.WlanQueryInterface(self.handle, C.byref(interface), 7, None,
                                           C.byref(size), C.byref(data), None)
        if code == 5023:  # ERROR_INVALID_STATE: interface is disconnected.
            return None
        self._check(code)
        try:
            info = C.cast(data, C.POINTER(Connection)).contents
            if info.state != 1:
                return None
            ssid = info.association.ssid
            return WifiConnection(info.profile, bytes(ssid.data[:ssid.length]).decode("utf-8", errors="replace"))
        finally:
            self.api.WlanFreeMemory(data)

    def connect(self, interface, profile):
        params = Parameters(0, profile, None, None, 1, 0)
        self._check(self.api.WlanConnect(self.handle, C.byref(interface), C.byref(params), None))

    def connect_open(self, interface, ssid):
        encoded = ssid.encode("utf-8")
        if len(encoded) > 32:
            raise ValueError("Wi-Fi SSID sme vsebovati največ 32 bajtov.")
        target = Ssid()
        target.length = len(encoded)
        target.data[:len(encoded)] = encoded
        # Discovery-unsecure connects to this SSID without creating a saved
        # profile. Password-protected drones must use a saved Windows profile.
        params = Parameters(3, None, C.pointer(target), None, 1, 0)
        self._check(self.api.WlanConnect(self.handle, C.byref(interface), C.byref(params), None))

    def disconnect(self, interface):
        self._check(self.api.WlanDisconnect(self.handle, C.byref(interface), None))

    def wait_for_ipv4(self, host, timeout):
        return wait_for_drone_ipv4(host, timeout)

    def close(self):
        self.api.WlanCloseHandle(self.handle, None)


def wait_for_connection(wifi, interface, profile, ssid, timeout):
    deadline = time.monotonic() + timeout
    while True:
        current = wifi.current(interface)
        if current and (profile is None or current.profile == profile) and current.ssid == ssid:
            return
        if time.monotonic() >= deadline:
            raise TimeoutError(f"Wi-Fi povezava na {ssid!r} ni uspela v {timeout:g} s.")
        time.sleep(0.25)


def wait_for_drone_ipv4(host, timeout):
    """Wait for the standard Tello /24 IPv4 route, not just WLAN association.

    UDP connect here only asks Windows to select a route; no packet is sent.
    A leftover home-network address or DHCP link-local address is not ready.
    """
    network = ipaddress.IPv4Network(f"{host}/24", strict=False)
    deadline = time.monotonic() + timeout
    last_state = "brez IPv4 poti"
    while True:
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as route:
                route.connect((host, 8889))
                local_ip = route.getsockname()[0]
            if ipaddress.IPv4Address(local_ip) in network and local_ip != host:
                return local_ip
            last_state = f"lokalni naslov {local_ip}"
        except OSError as exc:
            last_state = str(exc)
        if time.monotonic() >= deadline:
            raise TimeoutError(f"Wi-Fi je povezan, vendar IPv4 pot do {host} še ni pripravljena ({last_state}).")
        time.sleep(0.25)


def _restore_connection(wifi, interface, previous, timeout):
    if previous is None:
        wifi.disconnect(interface)
        return
    logger.info("Wi-Fi: vračam povezavo na %s ...", previous.ssid)
    if previous.profile:
        wifi.connect(interface, previous.profile)
    else:
        wifi.connect_open(interface, previous.ssid)
    wait_for_connection(wifi, interface, previous.profile or None, previous.ssid, timeout)
    logger.info("Wi-Fi: povezava na %s obnovljena.", previous.ssid)


@contextmanager
def drone_wifi(config_path: Path, *, backend_factory=WindowsWifi):
    """Switch on entry and restore the original profile after drone cleanup."""
    settings = load_wifi_config(config_path)
    if not settings["enabled"]:
        yield
        return
    ssid = settings["ssid"]
    profile = settings.get("profile", ssid)
    timeout = settings["timeout_seconds"]
    wifi = backend_factory()
    changed, failed, preserve_for_operator = False, False, False
    try:
        interface = wifi.select_interface()
        previous = wifi.current(interface)
        if previous is None or previous.ssid != ssid:
            saved = profile in wifi.profiles(interface)
            if not saved and "profile" in settings:
                raise RuntimeError(f"Windows nima shranjenega Wi-Fi profila {profile!r}. Najprej se enkrat poveži ročno.")
            logger.info("Wi-Fi: povezujem na %s ...", ssid)
            changed = True  # Also restore after an interrupted/failed connection.
            if saved:
                wifi.connect(interface, profile)
            else:
                logger.info("Wi-Fi: začasna povezava na odprto omrežje Tella (brez shranjenega profila).")
                wifi.connect_open(interface, ssid)
            wait_for_connection(wifi, interface, profile if saved else None, ssid, timeout)
        local_ip = wifi.wait_for_ipv4(settings["drone_host"], timeout)
        logger.info("Wi-Fi: povezan na %s; IPv4 %s.", ssid, local_ip)
        yield
    except BaseException as exc:
        failed = True
        preserve_for_operator = getattr(exc, "preserve_drone_wifi", False) is True
        raise
    finally:
        cleanup_error = None
        try:
            if preserve_for_operator:
                logger.error("Wi-Fi ostaja na omrežju Tella; povezave ne obnavljam, ker "
                             "native pristanek ni potrjen. Najprej fizično preveri dron.")
            elif changed:
                _restore_connection(wifi, interface, previous, timeout)
        except BaseException as exc:
            if failed:
                logger.exception("Wi-Fi cleanup ni uspel; poveži se ročno.")
            else:
                cleanup_error = exc
        finally:
            if not preserve_for_operator:
                try:
                    wifi.close()
                except BaseException as exc:
                    if failed or cleanup_error is not None:
                        logger.exception("WLAN ročice ni bilo mogoče zapreti.")
                    else:
                        cleanup_error = exc
        if cleanup_error is not None:
            raise cleanup_error

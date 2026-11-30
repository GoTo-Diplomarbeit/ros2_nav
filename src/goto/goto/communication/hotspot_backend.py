import subprocess

CON_NAME = "GoGuideAP"
IFNAME = "wlan0"  # dongle interface name on the robot

PROFILE_ARGS = [
    "type",
    "wifi",
    "ifname",
    IFNAME,
    "con-name",
    CON_NAME,
    "autoconnect",
    "no",
    "ssid",
    "GoGuide",
    "802-11-wireless.mode",
    "ap",
    "wifi-sec.key-mgmt",
    "wpa-psk",
    "wifi-sec.psk",
    "yourpassword123",
    "ipv4.method",
    "shared",
    "ipv6.method",
    "ignore",
]


def _nmcli(*args, check=True):
    result = subprocess.run(["nmcli", *args], capture_output=True, text=True, timeout=15)
    if check and result.returncode:
        raise RuntimeError(f"nmcli {' '.join(args[:2])} failed: {result.stderr.strip()}")
    return result


def _create_profile():
    _nmcli("connection", "delete", CON_NAME, check=False)
    _nmcli("connection", "add", *PROFILE_ARGS)


def hotspot_start():
    if _nmcli("connection", "up", CON_NAME, check=False).returncode:
        _create_profile()  # profile missing or broken
        _nmcli("connection", "up", CON_NAME)


def hotspot_stop():
    _nmcli("connection", "down", CON_NAME)


def hotspot_active():
    result = _nmcli("-t", "-f", "NAME", "connection", "show", "--active")
    return CON_NAME in result.stdout.splitlines()

"""
Which constants file a leading tree loads on this Wi-Fi.

One rule for every way a leading tree is started: the launch file, a tree run
with `ros2 run` and no `--yaml_path`, and `check_route`. Until 2026-12-10 the
launch file chose by SSID but the dog and LED trees fell back to the Ethology
room's file whatever the network, so a tree started without a path in the AI
department ran on the Ethology route and constants.

The table matches `mecanumbot_web/behaviour_catalog.py`'s `LEADING.ssid_files`;
change both together. No ROS here.
"""

import subprocess

ETO_CONSTANTS = "Eto_behaviour_setting_constants.yaml"
AI_DEPT_CONSTANTS = "behaviour_setting_constants.yaml"

SSID_CONSTANTS = {
    "MecanumNet": AI_DEPT_CONSTANTS,
    "MecanumetoNet": ETO_CONSTANTS,
    "APOLLO2028": AI_DEPT_CONSTANTS,
}
DEFAULT_CONSTANTS = AI_DEPT_CONSTANTS


def get_wifi_ssid():
    """Return the SSID the machine is connected to (nmcli, else iwgetid), or None."""
    try:
        out = subprocess.check_output(
            ["nmcli", "-t", "-f", "ACTIVE,SSID", "dev", "wifi"],
            stderr=subprocess.DEVNULL,
            text=True,
            timeout=2,
        )
        for line in out.splitlines():
            if line.startswith("yes:"):
                return line.split(":", 1)[1].strip() or None
    except Exception:
        pass
    try:
        out = subprocess.check_output(
            ["iwgetid", "-r"], stderr=subprocess.DEVNULL, text=True, timeout=2
        )
        return out.strip() or None
    except Exception:
        return None


def constants_filename(ssid):
    """Return the constants file name for `ssid`; an unknown or no network gets the default."""
    return SSID_CONSTANTS.get(ssid or "", DEFAULT_CONSTANTS)


def wifi_constants_filename():
    """Return the constants file name for the network the machine is on now."""
    return constants_filename(get_wifi_ssid())

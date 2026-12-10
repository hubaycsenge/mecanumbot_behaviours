"""Every way of starting a leading tree picks its constants file by Wi-Fi network."""

from mecanumbot_leading_behaviour import wifi


def test_the_ethology_network_gets_the_ethology_file():
    assert wifi.constants_filename("MecanumetoNet") == "Eto_behaviour_setting_constants.yaml"


def test_the_ai_department_gets_its_own_file():
    assert wifi.constants_filename("MecanumNet") == "behaviour_setting_constants.yaml"


def test_no_network_or_an_unknown_one_is_not_the_ethology_room():
    assert wifi.constants_filename(None) == wifi.DEFAULT_CONSTANTS
    assert wifi.constants_filename("") == wifi.DEFAULT_CONSTANTS
    assert wifi.constants_filename("SomeCafe") == wifi.DEFAULT_CONSTANTS
    assert wifi.DEFAULT_CONSTANTS != wifi.ETO_CONSTANTS


def test_the_current_network_is_looked_up(monkeypatch):
    monkeypatch.setattr(wifi, "get_wifi_ssid", lambda: "MecanumetoNet")
    assert wifi.wifi_constants_filename() == wifi.ETO_CONSTANTS

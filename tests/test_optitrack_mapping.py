import pytest

from examples.drone import _optitrack_mapping as mapping, optitrack_step


@pytest.fixture
def trials():
    return [
        {"heading_group": group, "channel": axis, "amplitude_rc": sign * 10,
         "gain": (0.002, 0, 0) if axis == "lr" else (0, 0, -0.003),
         "heading_deg": 175 if group == 1 else -95}
        for group, axis, sign in mapping.TRIAL_KEYS
        for _ in range(mapping.REPETITIONS)
    ]


def test_mapping_requires_both_signs_and_headings_and_round_trips(tmp_path, trials):
    config = tmp_path / "config.yaml"
    config.write_text("wifi: {enabled: true, ssid: TELLO-test}\n"
                      "optitrack: {rigid_body_id: 15}\n", encoding="utf-8")
    folder, identity = mapping.mapping_location(config)
    folder.mkdir(parents=True)
    assert mapping.fit_mapping(trials[:-1]) is None
    response = mapping.fit_mapping(trials)
    assert response == ((0.002, 0), (0, -0.003))
    mapping.save_mapping(folder / "mapping.json", identity, response)
    assert mapping.load_mapping(config) == response
    config.write_text("wifi: {enabled: true, ssid: TELLO-other}\n"
                      "optitrack: {rigid_body_id: 15}\n", encoding="utf-8")
    with pytest.raises(ValueError, match="drugi nastavitvi"):
        mapping.load_mapping(config)


@pytest.mark.parametrize("problem", ["heading", "reversed", "parallel"])
def test_mapping_rejects_bad_geometry(trials, problem):
    if problem == "heading":
        for trial in trials:
            trial["heading_deg"] = 0
    elif problem == "reversed":
        trials[0]["gain"] = (0, 0, 0.003)
    else:
        for trial in trials:
            trial["gain"] = (0.002, 0, 0)
    with pytest.raises(ValueError):
        mapping.fit_mapping(trials)


def test_live_step_requires_mapping_before_wifi(monkeypatch, tmp_path):
    config = tmp_path / "config.yaml"
    config.write_text("wifi: {enabled: true, ssid: TELLO-test}\n"
                      "optitrack: {rigid_body_id: 15}\n", encoding="utf-8")
    monkeypatch.setattr(optitrack_step, "CONFIG", config)
    monkeypatch.setattr(optitrack_step, "drone_wifi",
                        lambda *args: pytest.fail("Must check calibration before connecting"))
    with pytest.raises(SystemExit, match="Najprej dokončaj kalibracijo"):
        optitrack_step.main()

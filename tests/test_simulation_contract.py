"""Static design acceptance only; this is not a simulation config runtime loader."""

from __future__ import annotations

import copy
import json
import math
import re
from pathlib import Path

import pytest
import yaml
from jsonschema import Draft202012Validator
from yaml.tokens import AliasToken, AnchorToken, TagToken

ROOT = Path(__file__).resolve().parents[1]
SCHEMA = json.loads((ROOT / "schemas/simulation.schema.json").read_text())
VALIDATOR = Draft202012Validator(SCHEMA)


class StrictLoader(yaml.SafeLoader):
    """Keep source-level errors visible before JSON Schema sees a mapping."""


def strict_boolean(loader, node):
    if node.value not in {"true", "false"}:
        raise ValueError("boolean must be lowercase true/false")
    return node.value == "true"


StrictLoader.add_constructor("tag:yaml.org,2002:bool", strict_boolean)
StrictLoader.add_implicit_resolver(
    "tag:yaml.org,2002:bool",
    re.compile(r"(?:true|false|yes|no|on|off)\Z", re.IGNORECASE),
    list("tTfFyYnNoO"),
)


def strict_mapping(loader, node):
    result = {}
    for key_node, value_node in node.value:
        key = loader.construct_object(key_node)
        if not isinstance(key, str) or key == "<<" or key in result:
            raise ValueError("non-string, merge or duplicate key")
        result[key] = loader.construct_object(value_node)
    return result


StrictLoader.add_constructor(yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG, strict_mapping)


def load_design(text):
    if any(isinstance(token, (AliasToken, AnchorToken, TagToken)) for token in yaml.scan(text)):
        raise ValueError("anchors, aliases and explicit tags are forbidden")
    data = yaml.load(text, Loader=StrictLoader)

    def finite(value):
        if isinstance(value, float) and not math.isfinite(value):
            raise ValueError("non-finite value")
        if isinstance(value, dict):
            for item in value.values():
                finite(item)
        if isinstance(value, list):
            for item in value:
                finite(item)

    finite(data)
    return data


@pytest.fixture
def config():
    return load_design((ROOT / "configs/simulation.yaml").read_text())


def test_schema_and_complete_example(config):
    Draft202012Validator.check_schema(SCHEMA)
    VALIDATOR.validate(config)
    assert len(config["trajectories"]) > 1
    assert len(config["instances"]) > 1
    for instance in config["instances"].values():
        trajectory = config["trajectories"][instance["trajectory"]]
        params = instance["init_params"]
        assert params["Freq_IMU"] == trajectory["sampling"]["imu_hz"]
        for key in ("Freq_timeupdate", "Freq_meaupdate", "Freq_master_update"):
            assert params["Freq_IMU"] % params[key] == 0
        stages = trajectory["stages"]
        assert len({stage["id"] for stage in stages}) == len(stages)
        for source in instance["errors"].values():
            assert len({model["id"] for model in source["models"]}) == len(source["models"])


def test_initial_speed_magnitude_is_required_and_component_form_is_rejected(config):
    initial = config["trajectories"]["maneuver"]["initial"]
    VALIDATOR.validate(config)
    initial["velocity_enu_mps"] = [0, 90, 0]
    assert not VALIDATOR.is_valid(config)
    initial.pop("velocity_enu_mps")
    initial["speed_mps"] = -1
    assert not VALIDATOR.is_valid(config)
    initial.pop("speed_mps")
    assert not VALIDATOR.is_valid(config)


def test_imu_calibration_is_not_in_the_v2_contract(config):
    VALIDATOR.validate(config)
    assert config["version"] == "simulation-config-v2"
    assert "imu_calibration" not in SCHEMA["$defs"]
    assert all("imu_calibration" not in instance for instance in config["instances"].values())
    errors = config["instances"]["combined"]["errors"]
    assert {"slave_mounting", "slave_flexure"} <= errors.keys()
    assert [name for name, source in errors.items() if source["target"] == "imu.mounting"] == [
        "slave_mounting"
    ]
    assert {"master.delay", "master.velocity", "gnss.velocity", "gnss.position"} <= {
        source["target"] for source in errors.values()
    }
    assert errors["master_latency"]["axis"] == "n"
    assert all({"typical", "models", "axis", "unit"} <= source.keys()
               for source in errors.values())
    modified = copy.deepcopy(config)
    modified["instances"]["combined"]["imu_calibration"] = {}
    assert not VALIDATOR.is_valid(modified)


def test_combined_example_has_matching_gyro_and_accel_error_sources(config):
    errors = config["instances"]["combined"]["errors"]
    for sensor, unit, white_name in (
        ("gyro", "deg/h", "arw"),
        ("accel", "m/s^2", "vrw"),
    ):
        for name, axis, model_type in (
            ("repeatability", "n", "gaussian"),
            ("stability", "t", "markov1"),
            (white_name, "t", "white_psd"),
        ):
            source = errors[f"{sensor}_{name}"]
            assert source["enabled"]
            assert (source["target"], source["unit"], source["axis"]) == (
                f"imu.{sensor}_additive", unit, axis
            )
            assert len(source["models"]) == 1
            assert source["models"][0]["type"] == model_type

    repeatability = errors["accel_repeatability"]
    stability = errors["accel_stability"]
    ug_to_mps2 = 9.80665e-6
    assert repeatability["typical"] == pytest.approx(
        [100 * ug_to_mps2, -100 * ug_to_mps2, 100 * ug_to_mps2]
    )
    assert repeatability["models"][0]["sigma"] == pytest.approx([100 * ug_to_mps2] * 3)
    assert stability["models"][0]["correlation_s"] == [100, 100, 100]
    assert stability["typical"] == pytest.approx([20 * ug_to_mps2] * 3)
    assert stability["models"][0]["sigma"] == pytest.approx([20 * ug_to_mps2] * 3)


def test_transfer_example_consumes_master_and_slave_sources(config):
    instance = config["instances"]["transfer"]
    assert instance["trajectory"] == "maneuver"
    assert instance["init_params"]["AlignMode"] == "transfer"
    assert instance["control"]["after_alignment"] == "integrated"
    assert instance["experiments"] == {
        "zero": {"enabled": True},
        "typical": {"enabled": True},
        "monte_carlo": {"enabled": True, "runs": 10},
    }
    errors = instance["errors"]
    assert {source["target"] for source in errors.values()} == {
        "imu.gyro_additive", "imu.accel_additive", "imu.mounting", "imu.flexure",
        "master.delay", "master.velocity",
    }
    assert errors["slave_flexure"]["models"][0]["type"] == "markov2"
    assert errors["slave_mounting"]["activation"] == {"mode": "stages", "stage_ids": ["maneuvering"]}
    assert errors["slave_flexure"]["activation"] == {"mode": "stages", "stage_ids": ["maneuvering"]}
    assert errors["master_latency"]["axis"] == "n"


def test_document_records_discrete_markov_and_adapter_order():
    document = (ROOT / "docs/simulation_configuration_spec.md").read_text()
    assert "Both first- and second-order filters start from zero state" in document
    assert "first retained sample\nafter finite warm-up is not guaranteed" in document
    assert "transform slave IMU per 4.1.1 and add additive errors" in document
    assert "wrapper divides increments by the configured period and does not\nchange axes again" in document
    assert "Gnss.LCT_flg=1" in document
    assert "Gnss.SatsNum=8" in document
    assert "Gnss.H_dop=Gnss.V_dop=Gnss.P_dop=1" in document
    assert "Pulse_flg=1" in document and "Data_flg=1" in document


def test_all_cpp_init_fields_are_required_and_documented():
    header = (ROOT / "cpp/navi_algorithm.h").read_bytes().decode("gb18030")
    body = re.search(r"struct _INITPARAMS\s*\{(.*?)\};", header, re.DOTALL).group(1)
    fields = re.findall(r"\b(\w+)\s*(?:\[3\])?\s*;", body)
    definition = SCHEMA["$defs"]["init_params"]
    assert len(fields) == 14
    assert set(fields) == set(definition["properties"]) == set(definition["required"])
    document = (ROOT / "docs/simulation_configuration_spec.md").read_text()
    assert all(f"`{field}`" in document for field in fields)


def test_lever_arms_must_be_zero(config):
    for instance in config["instances"].values():
        assert instance["init_params"]["level_arm_master"] == [0, 0, 0]
        assert instance["init_params"]["level_arm_reciver"] == [0, 0, 0]
    for field in ("level_arm_master", "level_arm_reciver"):
        changed = copy.deepcopy(config)
        changed["instances"]["combined"]["init_params"][field] = [1, 0, 0]
        assert not VALIDATOR.is_valid(changed)


@pytest.mark.parametrize(
    "text",
    [
        "a: 1\na: 2",
        "a: {b: 1, b: 2}",
        "a: &ref [1]\nb: *ref",
        "a: !!str hi",
        "1: value",
        "a: .nan",
        "a: [.inf]",
        "a: {<<: {b: 1}}",
    ],
)
def test_yaml_source_rejects_ambiguity(text):
    with pytest.raises((ValueError, yaml.YAMLError)):
        load_design(text)


@pytest.mark.parametrize(
    ("path", "value"),
    [
        (("unexpected",), 1),
        (("simulation", "include"), "other.yaml"),
        (("version",), "simulation-config-v1"),
        (("trajectories", "maneuver", "sampling", "imu_hz"), 0),
        (("trajectories", "maneuver", "initial", "attitude_deg"), [0, 0]),
        (("trajectories", "maneuver", "stages", 0, "segments", 0, "rate_dps"), 1),
        (("instances", "combined", "init_params", "AlignMode"), "typo"),
        (("instances", "combined", "init_params", "Freq_IMU"), 200.5),
        (("instances", "combined", "init_params", "Duration_CA"), -1),
        (("instances", "combined", "initial_input", "avp", "source"), "first_sample"),
        (("instances", "combined", "control", "after_alignment"), "alignment"),
        (("instances", "combined", "experiments", "monte_carlo", "runs"), 0),
        (("instances", "combined", "experiments", "zero", "enabled"), "true"),
    ],
)
def test_invalid_structure_is_rejected(config, path, value):
    node = config
    for key in path[:-1]:
        node = node[key]
    node[path[-1]] = value
    assert not VALIDATOR.is_valid(config)


def test_missing_required_fields_rejected(config):
    for field in SCHEMA["$defs"]["init_params"]["required"]:
        invalid = copy.deepcopy(config)
        del invalid["instances"]["combined"]["init_params"][field]
        assert not VALIDATOR.is_valid(invalid)
    del config["instances"]["combined"]["experiments"]["monte_carlo"]["runs"]
    assert not VALIDATOR.is_valid(config)


@pytest.mark.parametrize(
    ("field", "value"),
    [
        ("target", "gnss.attitude"),
        ("unit", "rad/s"),
        ("axis", "time"),
        ("typical", [0]),
        ("extra", 1),
        ("models", [{"id": "bad", "type": "gaussian", "mean": [0] * 3, "sigma": [-1] * 3}]),
        (
            "models",
            [
                {
                    "id": "bad",
                    "type": "markov1",
                    "mean": [0] * 3,
                    "sigma": [1] * 3,
                    "correlation_s": [1] * 3,
                }
            ],
        ),
    ],
)
def test_invalid_error_source_rejected(config, field, value):
    config["instances"]["combined"]["errors"]["gyro_repeatability"][field] = value
    assert not VALIDATOR.is_valid(config)


def test_white_psd_and_initial_target_restrictions(config):
    errors = config["instances"]["combined"]["errors"]
    white = errors["gyro_arw"]
    white["models"][0]["sigma"] = [1] * 3
    assert not VALIDATOR.is_valid(config)
    del white["models"][0]["sigma"]
    white["axis"] = "n"
    assert not VALIDATOR.is_valid(config)
    del errors["gyro_arw"]
    errors["gyro_repeatability"].update(target="initial.attitude", unit="arcmin", axis="t")
    assert not VALIDATOR.is_valid(config)


@pytest.mark.parametrize("source_id", ["gyro_stability", "slave_flexure"])
def test_markov_has_one_implicit_algorithm(config, source_id):
    model = config["instances"]["combined"]["errors"][source_id]["models"][0]
    assert model["type"] in {"markov1", "markov2"}
    VALIDATOR.validate(config)
    model["semantics"] = "psins-discrete-v1"
    assert not VALIDATOR.is_valid(config)


@pytest.mark.parametrize(
    ("target", "unit", "psd_unit"),
    [
        ("imu.gyro_additive", "deg/h", "rad^2/s"),
        ("imu.accel_additive", "m/s^2", "m^2/s^3"),
    ],
)
def test_white_psd_schema_scope(config, target, unit, psd_unit):
    source = {
        "enabled": True,
        "target": target,
        "unit": unit,
        "typical": [0, 0, 0],
        "axis": "t",
        "activation": {"mode": "full"},
        "models": [{"id": "white", "type": "white_psd", "psd": [0, 1e-8, 2e-8],
                    "psd_unit": psd_unit}],
    }
    config["instances"]["combined"]["errors"] = {"probe": source}
    VALIDATOR.validate(config)

    def rejects(change):
        invalid = copy.deepcopy(config)
        change(invalid["instances"]["combined"]["errors"]["probe"])
        assert not VALIDATOR.is_valid(invalid)

    rejects(lambda item: item.update(axis="n"))
    rejects(lambda item: item.update(target="gnss.velocity", unit="m/s"))
    rejects(lambda item: item["models"][0].update(psd_unit="wrong"))
    other_unit = "m^2/s^3" if target == "imu.gyro_additive" else "rad^2/s"
    rejects(lambda item: item["models"][0].update(psd_unit=other_unit))
    rejects(lambda item: item["models"][0].update(psd=[0, -1, 0]))
    rejects(lambda item: item["models"][0].update(psd=[0, 1]))
    rejects(lambda item: item["models"][0].update(psd=[0, 1, 2, 3]))
    rejects(lambda item: item["models"][0].update(mean=[0, 0, 0]))
    rejects(lambda item: item["models"][0].update(noise_density=[0.01] * 3))

    legacy = source["models"][0]
    legacy.clear()
    legacy_unit = "deg/sqrt(h)" if target == "imu.gyro_additive" else "m/s/sqrt(h)"
    legacy.update(id="white", type="gaussian", mean=[0] * 3,
                  noise_density=[0.01] * 3, density_unit=legacy_unit)
    assert not VALIDATOR.is_valid(config)


@pytest.mark.parametrize("dt", [0.005, 0.02])
def test_white_psd_increment_variance_and_legacy_magnitude(config, dt):
    gyro_psd = config["instances"]["combined"]["errors"]["gyro_arw"]["models"][0]["psd"][0]
    configured_accel = config["instances"]["combined"]["errors"]["accel_vrw"]
    assert configured_accel["enabled"] and configured_accel["target"] == "imu.accel_additive"
    assert configured_accel["axis"] == "t"
    document = (ROOT / "docs/simulation_configuration_spec.md").read_text()
    accel_example = load_design(re.search(r"```yaml\n(accel_vrw:.*?)```", document, re.DOTALL).group(1))
    assert configured_accel == accel_example["accel_vrw"]
    accel_psd = configured_accel["models"][0]["psd"][0]
    assert gyro_psd == pytest.approx((0.01 * math.pi / 180 / 60) ** 2, rel=1e-12, abs=0)
    assert accel_psd == pytest.approx((0.01 / 60) ** 2, rel=1e-12, abs=0)

    gyro_rate_std_deg_h = math.sqrt(gyro_psd / dt) * 180 / math.pi * 3600
    accel_rate_std_mps2 = math.sqrt(accel_psd / dt)
    gyro_increment_std = gyro_rate_std_deg_h * math.pi / 180 / 3600 * dt
    accel_increment_std = accel_rate_std_mps2 * dt
    assert gyro_increment_std**2 == pytest.approx(gyro_psd * dt, rel=1e-12, abs=0)
    assert accel_increment_std**2 == pytest.approx(accel_psd * dt, rel=1e-12, abs=0)
    assert gyro_increment_std == pytest.approx(
        0.01 * math.pi / 180 / 60 * math.sqrt(dt), rel=1e-12, abs=0
    )
    assert accel_increment_std == pytest.approx(0.01 / 60 * math.sqrt(dt), rel=1e-12, abs=0)


def test_trajectory_only_and_independent_experiments(config):
    instance = config["instances"]["combined"]
    for zero in (False, True):
        for typical in (False, True):
            for mc in (False, True):
                instance["experiments"] = {
                    "zero": {"enabled": zero},
                    "typical": {"enabled": typical},
                    "monte_carlo": {"enabled": mc, **({"runs": 1} if mc else {})},
                }
                VALIDATOR.validate(config)
    config["instances"] = {}
    VALIDATOR.validate(config)


def test_document_yaml_fragments(config):
    document = (ROOT / "docs/simulation_configuration_spec.md").read_text()
    for text in re.findall(r"```yaml\n(.*?)```", document, re.DOTALL):
        fragment = load_design(text)
        candidate = copy.deepcopy(config)
        if "instances" in fragment:
            candidate["instances"] = fragment["instances"]
        elif "errors" in fragment:
            candidate["instances"]["combined"]["errors"] = fragment["errors"]
        elif "experiments" in fragment:
            candidate["instances"]["single_typical"]["experiments"] = fragment["experiments"]
        elif "segments" in fragment:
            candidate["trajectories"]["maneuver"]["stages"] = [fragment]
        else:
            candidate["instances"]["combined"]["errors"].update(fragment)
        VALIDATOR.validate(candidate)


def test_schema_does_not_claim_cross_field_validation(config):
    # These are deliberately deferred semantic errors, explicitly listed in the manual.
    config["instances"]["combined"]["trajectory"] = "missing"
    config["instances"]["combined"]["init_params"]["Freq_meaupdate"] = 199
    VALIDATOR.validate(config)


@pytest.mark.parametrize(
    ("target", "unit", "size", "axes"),
    [
        ("imu.gyro_additive", "deg/h", 3, ("n", "t")),
        ("imu.accel_additive", "m/s^2", 3, ("n", "t")),
        ("imu.mounting", "arcmin", 3, ("n",)),
        ("imu.flexure", "arcmin", 3, ("t",)),
        ("master.velocity", "m/s", 3, ("n", "t")),
        ("master.delay", "s", 1, ("n",)),
        ("gnss.velocity", "m/s", 3, ("n", "t")),
        ("gnss.position", "m", 3, ("n", "t")),
    ],
)
def test_target_catalogue_model_shapes(config, target, unit, size, axes):
    for axis in ("n", "t"):
        scale = "correlation_trials" if axis == "n" else "correlation_s"
        source = {
            "enabled": True,
            "target": target,
            "unit": unit,
            "typical": [0] * size,
            "axis": axis,
            "activation": {"mode": "full"},
            "models": [
                {"id": "uniform", "type": "uniform", "low": [0] * size, "high": [1] * size},
                {"id": "gaussian", "type": "gaussian", "mean": [0] * size, "sigma": [1] * size},
                *[
                    {
                        "id": kind,
                        "type": kind,
                        "mean": [0] * size,
                        "sigma": [1] * size,
                        scale: [5] * size,
                    }
                    for kind in ("markov1", "markov2")
                ],
            ],
        }
        config["instances"]["combined"]["errors"] = {"probe": source}
        assert VALIDATOR.is_valid(config) == (axis in axes)
        source["models"][-1][scale] = [0] * size
        assert not VALIDATOR.is_valid(config)
        source["models"] = []
        source["typical"] = [0] * (size + 1)
        assert not VALIDATOR.is_valid(config)


@pytest.mark.parametrize("value", ["yes", "no", "on", "off", "True", "False", "TRUE", "FALSE",
                                  "Yes", "No", "ON", "OFF", "YES", "NO", "On", "Off",
                                  "tRuE", "fAlSe", "yEs", "nO", "oN", "oFf"])
def test_noncanonical_boolean_rejected(value):
    with pytest.raises(ValueError, match="boolean"):
        load_design(f"enabled: {value}")


def test_canonical_booleans():
    assert load_design("a: true\nb: false") == {"a": True, "b": False}


@pytest.mark.parametrize("bad_id", ["valid\n", "valid\r\n", "Bad", "a-b", "a b", "1a", "aé", ""])
@pytest.mark.parametrize("location", ["instance", "trajectory", "source", "model", "stage",
                                      "reference", "simulation"])
def test_invalid_identifiers(config, bad_id, location):
    instance = config["instances"]["combined"]
    if location in {"instance", "trajectory", "source"}:
        mapping = {"instance": config["instances"], "trajectory": config["trajectories"],
                   "source": instance["errors"]}[location]
        mapping[bad_id] = mapping.pop(next(iter(mapping)))
    elif location == "model":
        instance["errors"]["gyro_repeatability"]["models"][0]["id"] = bad_id
    elif location == "stage":
        config["trajectories"]["maneuver"]["stages"][0]["id"] = bad_id
    elif location == "reference":
        instance["trajectory"] = bad_id
    else:
        config["simulation"]["name"] = bad_id
    assert not VALIDATOR.is_valid(config)


@pytest.mark.parametrize("enabled", [False, True])
@pytest.mark.parametrize("field", ["typical", "low", "high"])
def test_delay_nonnegative_bounds(config, enabled, field):
    source = {
        "enabled": enabled, "target": "master.delay", "unit": "s", "axis": "n",
        "activation": {"mode": "full"},
        "typical": [0],
        "models": [{"id": "uniform", "type": "uniform", "low": [0], "high": [0]}],
    }
    config["instances"]["combined"]["errors"] = {"delay": source}
    VALIDATOR.validate(config)
    (source if field == "typical" else source["models"][0])[field] = [-0.01]
    assert not VALIDATOR.is_valid(config)


@pytest.mark.parametrize(
    ("target", "unit", "size"),
    [
        ("imu.gyro_scale", "ppm", 3),
        ("imu.accel_scale", "ppm", 3),
        ("initial.attitude", "arcmin", 3),
        ("initial.velocity", "m/s", 3),
        ("initial.position", "m", 3),
        ("master.attitude", "arcmin", 3),
        ("master.position", "m", 3),
        ("gnss.delay", "s", 1),
    ],
)
def test_removed_error_targets_are_rejected(config, target, unit, size):
    config["instances"]["combined"]["errors"] = {
        "removed": {
            "enabled": True,
            "target": target,
            "unit": unit,
            "typical": [0] * size,
            "axis": "n",
            "models": [],
        }
    }
    assert not VALIDATOR.is_valid(config)


def test_activation_schema_is_required_and_strict(config):
    source = config["instances"]["combined"]["errors"]["slave_flexure"]
    del source["activation"]
    assert not VALIDATOR.is_valid(config)
    source["activation"] = {"mode": "full", "stage_ids": ["unused"]}
    assert not VALIDATOR.is_valid(config)

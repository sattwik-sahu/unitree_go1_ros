"""Tests for go1_isaac_deploy.params (no ROS needed)."""

from go1_isaac_deploy.params import (
    find_bundle, merge_params, PolicyConfigError, set_param, write_params)
import pytest
import yaml

BUNDLE = {'models': {'policy': {}}, 'pipeline': {'configs': {'frequency': 50.0}}}


def write(path, data):
    path.write_text(yaml.safe_dump(data))
    return path


def test_find_bundle_in_export_folder(tmp_path):
    bundle = write(tmp_path / 'Task.yaml', BUNDLE)
    write(tmp_path / 'params.policy.yaml', {'/**/safety_controller': {}})
    assert find_bundle(str(tmp_path)) == str(bundle)


def test_find_bundle_accepts_the_yaml_itself(tmp_path):
    bundle = write(tmp_path / 'Task.yaml', BUNDLE)
    assert find_bundle(str(bundle)) == str(bundle)


@pytest.mark.parametrize('bundles', [0, 2])
def test_find_bundle_needs_exactly_one(tmp_path, bundles):
    for i in range(bundles):
        write(tmp_path / f'Task{i}.yaml', BUNDLE)
    with pytest.raises(PolicyConfigError, match='exactly one'):
        find_bundle(str(tmp_path))


def test_find_bundle_missing_path(tmp_path):
    with pytest.raises(PolicyConfigError, match='LEAPP_POLICY_PATH'):
        find_bundle(str(tmp_path / 'nope'))


def test_merge_matches_nodes_by_name_and_merges_deeply():
    base = {'/**/controller_manager': {'ros__parameters': {
        'update_rate': 500, 'stand_controller': {'type': 'jtc'}}}}
    overlay = {'controller_manager': {'ros__parameters': {
        'enforce_command_limits': False, 'safety_controller': {'type': 'safety'}}}}
    merged = merge_params(base, overlay)
    assert list(merged) == ['/**/controller_manager']
    params = merged['/**/controller_manager']['ros__parameters']
    assert params == {'update_rate': 500, 'stand_controller': {'type': 'jtc'},
                      'enforce_command_limits': False, 'safety_controller': {'type': 'safety'}}


def test_merge_overlay_wins_and_inputs_are_untouched():
    base = {'/**/imu': {'ros__parameters': {'sensor_name': 'old', 'joints': ['a', 'b']}}}
    overlay = {'/**/imu': {'ros__parameters': {'sensor_name': 'imu', 'joints': ['c']}}}
    merged = merge_params(base, overlay)
    assert merged['/**/imu']['ros__parameters'] == {'sensor_name': 'imu', 'joints': ['c']}
    assert base['/**/imu']['ros__parameters']['sensor_name'] == 'old'


def test_set_param_existing_and_new_node():
    params = {'/go1/inference_controller': {'ros__parameters': {'decimation': 10}}}
    set_param(params, 'inference_controller', 'config_path', '/p.yaml')
    set_param(params, 'other', 'x', 1)
    assert params['/go1/inference_controller']['ros__parameters'] == {
        'decimation': 10, 'config_path': '/p.yaml'}
    assert params['/**/other'] == {'ros__parameters': {'x': 1}}


def test_write_params_round_trips():
    params = {'/**/a': {'ros__parameters': {'x': [1, 2]}}}
    with open(write_params(params)) as f:
        assert yaml.safe_load(f) == params

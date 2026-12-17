"""Find the LEAPP bundle of an export and build the controller manager's params file.

ROS-free, so the launch file and the tests can use it directly.
"""

import copy
import os
import tempfile

import yaml


class PolicyConfigError(RuntimeError):
    """The policy export or a params file is not usable."""


def load_yaml(path):
    """Load a YAML file into a dict (empty file -> ``{}``)."""
    with open(path) as f:
        return yaml.safe_load(f) or {}


def is_bundle(data):
    """Return True for a LEAPP bundle: top-level ``models`` and ``pipeline``."""
    return isinstance(data, dict) and 'models' in data and 'pipeline' in data


def find_bundle(path):
    """Return the bundle YAML of a LEAPP export folder, or ``path`` if it is a file.

    An export folder holds exactly one bundle YAML next to its ONNX and
    safetensors files. Other YAML files (e.g. a params file kept with the
    export) are ignored.
    """
    path = os.path.abspath(os.path.expanduser(path))
    if os.path.isfile(path):
        return path
    if not os.path.isdir(path):
        raise PolicyConfigError(
            f"policy not found: '{path}' (set LEAPP_POLICY_PATH to the LEAPP export folder)")
    bundles = []
    for name in sorted(os.listdir(path)):
        if not name.endswith(('.yaml', '.yml')):
            continue
        try:
            if is_bundle(load_yaml(os.path.join(path, name))):
                bundles.append(os.path.join(path, name))
        except yaml.YAMLError:
            continue
    if len(bundles) != 1:
        found = ', '.join(os.path.basename(b) for b in bundles) or 'none'
        raise PolicyConfigError(
            f"expected exactly one LEAPP bundle YAML in '{path}', found: {found}. "
            'Point LEAPP_POLICY_PATH at one export folder, or at the bundle YAML itself.')
    return bundles[0]


def node_name(key):
    """Node name of a params-file key: ``/**/safety_controller`` -> ``safety_controller``."""
    return key.rsplit('/', 1)[-1]


def merge_params(base, overlay):
    """Merge two ROS 2 params dicts; ``overlay`` wins.

    Nodes are matched by name whatever their namespace pattern, and nested
    keys are merged, so ``overlay`` only needs the keys it changes.
    """
    out = copy.deepcopy(base)
    keys = {node_name(k): k for k in out}
    for key, value in overlay.items():
        target = keys.get(node_name(key), key)
        out[target] = _deep_merge(out.get(target, {}), value)
    return out


def set_param(params, node, name, value):
    """Set ``node``'s parameter ``name``, adding the node block if it is missing."""
    key = next((k for k in params if node_name(k) == node), f'/**/{node}')
    params.setdefault(key, {}).setdefault('ros__parameters', {})[name] = value


def write_params(params):
    """Write ``params`` to a new temporary YAML file and return its path.

    The file outlives the launch on purpose: spawners read it while starting.
    """
    with tempfile.NamedTemporaryFile(
            'w', prefix='go1_policy_params_', suffix='.yaml', delete=False) as f:
        yaml.safe_dump(params, f, sort_keys=False)
        return f.name


def _deep_merge(a, b):
    if not (isinstance(a, dict) and isinstance(b, dict)):
        return copy.deepcopy(b)
    out = copy.deepcopy(a)
    for key, value in b.items():
        out[key] = _deep_merge(out[key], value) if key in out else copy.deepcopy(value)
    return out

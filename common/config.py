"""Load config/system.yaml and resolve paths relative to the repo folder."""
import os
import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def load_config(path=None):
    path = path or os.path.join(ROOT, "config", "system.yaml")
    with open(path, encoding="utf-8") as f:
        return yaml.safe_load(f)


def repo_path(p):
    """Turn a path written in the config (relative to the repo) into a full path."""
    return p if os.path.isabs(p) else os.path.join(ROOT, p)

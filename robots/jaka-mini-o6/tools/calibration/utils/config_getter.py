# Description: reads configuration parameters so modules don't duplicate the same load code

import os
import yaml
from typing import Any
from pathlib import Path

def load_config(config_file: str) -> dict:
    """
    Load the YAML configuration file
    """
    if not os.path.exists(config_file):
        raise FileNotFoundError(
            f"configuration file not found: {config_file}. Create the configuration file {config_file} from {config_file}.example"
        )

    with open(config_file, "r", encoding="utf-8") as f:
        config = yaml.safe_load(f)
    return config


CONFIG = load_config((Path(__file__).parent.parent / "config.yaml").as_posix())


def get_config_value(key: str, default=None, raise_if_missing: bool = True) -> Any:
    """
    Get a value from the configuration file
    """
    if raise_if_missing and key not in CONFIG:
        raise KeyError(f"configuration key not found: {key}")
    return CONFIG.get(key, default)

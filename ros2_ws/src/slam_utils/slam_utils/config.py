import importlib.util
from pathlib import Path
from typing import Mapping, Optional, Tuple

from ament_index_python.packages import get_package_share_directory


def default_config_path(package_name: str, filename: str) -> Path:
    """
    Resolve the default config path for a package.
    """
    config_dir = Path(get_package_share_directory(package_name)) / 'config'
    py_path = (config_dir / filename).resolve()
    if not py_path.exists():
        raise FileNotFoundError(f'Default config file not found: {py_path}')
    return py_path


def load_config(config_path: Optional[str], default_path: Path) -> Tuple[dict, Path]:
    """
    Load a Python CONFIG mapping from the given path (or the provided default).
    """
    resolved_path = Path(config_path) if config_path else default_path
    if resolved_path.suffix != '.py':
        raise ValueError(f'Unsupported config format for {resolved_path}; only Python files are supported.')
    config = _load_python_config(resolved_path)
    return config, resolved_path


def resolve_relative_path(path_value: Optional[str], config_path: Path) -> Optional[Path]:
    """
    Resolve a path relative to the config file, if not absolute.
    """
    if path_value is None:
        return None

    candidate = Path(path_value).expanduser()
    if candidate.is_absolute():
        return candidate

    base_dir = config_path.parent.parent if config_path.parent.name == 'config' else config_path.parent
    return (base_dir / candidate).resolve()


def _load_python_config(path: Path) -> dict:
    """
    Import a Python config file and extract a mapping named CONFIG.
    """
    spec = importlib.util.spec_from_file_location(path.stem, path)
    if spec is None or spec.loader is None:
        raise ImportError(f'Could not load config module from {path}')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    if not hasattr(module, 'CONFIG'):
        raise ValueError(f'{path} must define a CONFIG mapping')
    config_obj = module.CONFIG
    if not isinstance(config_obj, Mapping):
        raise TypeError(f'{path}: CONFIG must be a mapping')
    return dict(config_obj)


__all__ = ['default_config_path', 'load_config', 'resolve_relative_path']

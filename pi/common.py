"""项目公共工具：路径解析、YAML 读取、日志初始化。

与 WSL 里 `~/vision_project/common.py` **同一份语义**（合并时以那份为准）：
项目根 = 本文件所在目录，因此从任何子目录运行脚本都能找到 config/ 与 logs/。
"""

from __future__ import annotations

import logging
import sys
from pathlib import Path

import yaml

PROJECT_ROOT = Path(__file__).resolve().parent
CONFIG_DIR = PROJECT_ROOT / "config"
DATASET_DIR = PROJECT_ROOT / "dataset"
LOG_DIR = PROJECT_ROOT / "logs"


def resolve(path) -> Path:
    """相对路径按项目根解析，绝对路径原样返回。"""
    p = Path(path)
    return p if p.is_absolute() else PROJECT_ROOT / p


def load_yaml(path) -> dict:
    p = resolve(path)
    if not p.exists():
        raise FileNotFoundError(f"配置文件不存在: {p}")
    with p.open("r", encoding="utf-8") as f:
        return yaml.safe_load(f) or {}


def setup_logging(level: str = "INFO", log_file: str = "logs/vision.log") -> None:
    handlers = [logging.StreamHandler(sys.stdout)]
    if log_file:
        p = resolve(log_file)
        p.parent.mkdir(parents=True, exist_ok=True)
        handlers.append(logging.FileHandler(p, encoding="utf-8"))
    logging.basicConfig(
        level=getattr(logging, str(level).upper(), logging.INFO),
        format="%(asctime)s %(levelname)-7s [%(name)s] %(message)s",
        handlers=handlers,
        force=True,
    )

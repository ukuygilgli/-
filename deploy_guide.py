#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
部署与迁移辅助脚本（Windows 专用）

用途:
    - 这是一个“可运行的帮助文档”。直接运行本脚本，将执行 Windows 环境检查（默认等同 --check）。
    - 如需手动执行其他动作，可使用命令行参数。

项目已知信息（静态）:
    - 目标 OS: Windows 10/11（工控机环境）
    - Python: 3.9.x 或 3.10.x（推荐 3.10）
    - 关键依赖（详见 requirements.txt）:
        PyQt5~=5.15, numpy~=1.24, pandas~=2.0, matplotlib~=3.7,
        pyserial~=3.5, modbus-tk~=1.1
    - 目录结构（应保持不变）:
        zhinengtongfeng/
        ├── system.py                  # 主程序（实际运行）
        ├── main.py                    # 主程序（模拟/演示）
        ├── requirements.txt           # 依赖清单
        ├── config/                    # 配置目录（JSON）
        ├── modules/                   # 功能模块
        ├── docs/                      # 文档目录（仅 .md 文档）
        └── tests/                     # 测试脚本

本脚本在“运行”时会做哪些检查（动态输出）:
    1) OS 与版本（仅支持 Windows，非 Windows 会给出提示）
    2) Python 可执行路径与版本
    3) pip 版本
    4) 关键文件与目录存在性: system.py / main.py / requirements.txt / config / modules / docs
    5) 虚拟环境目录 .venv 是否存在
    6) 可选: 列出可用串口（如 pyserial 可用）
    7) PowerShell 执行策略提示（如需手动激活 .venv）

参数（可选）:
    --check         仅执行检查（默认行为，无参数也执行）
    --setup-venv    创建 .venv 虚拟环境（Windows）
    --install       安装依赖（需先手动激活 .venv）
    --run-system    启动 system.py
    --run-main      启动 main.py（演示/模拟）

使用提示（Windows PowerShell）:
    - 激活虚拟环境: .\\.venv\\Scripts\\Activate.ps1
    - 执行策略:      Set-ExecutionPolicy -Scope CurrentUser RemoteSigned
"""

import argparse
import os
import platform
import subprocess
import sys
from pathlib import Path


PROJECT_ROOT = Path(__file__).resolve().parent
VENV_DIR = PROJECT_ROOT / ".venv"
REQUIREMENTS_FILE = PROJECT_ROOT / "requirements.txt"


def print_header(title: str) -> None:
    print("\n" + "=" * 80)
    print(title)
    print("=" * 80)


def run_cmd(cmd, check=True) -> int:
    print(f"$ {' '.join(cmd) if isinstance(cmd, (list, tuple)) else cmd}")
    return subprocess.run(cmd, check=check).returncode


def check_environment() -> None:
    print_header("环境检查（Windows）")
    print(f"操作系统: {platform.system()} {platform.release()}  ({platform.version()})")
    if platform.system() != "Windows":
        print("⚠ 当前非 Windows 环境。本脚本仅针对 Windows 做检查项提示。")
    print(f"Python可执行: {sys.executable}")
    print(f"Python版本: {platform.python_version()}  |  期望: 3.9.x 或 3.10.x")

    try:
        import pip  # noqa: F401
        # 获取 pip 版本
        result = subprocess.run([sys.executable, "-m", "pip", "--version"], capture_output=True, text=True)
        print(f"pip: {result.stdout.strip()}")
    except Exception as e:
        print(f"pip 检查失败: {e}")

    print("\n关键文件/目录:")
    for p in ["system.py", "main.py", "requirements.txt", "config", "modules", "docs"]:
        fp = PROJECT_ROOT / p
        status = "✓" if fp.exists() else "✗"
        print(f"  {status} {fp}")

    print("\n虚拟环境:")
    if VENV_DIR.exists():
        print(f"  ✓ 已检测到虚拟环境: {VENV_DIR}")
    else:
        print("  ✗ 未检测到 .venv，请创建或手动激活后安装依赖")

    # 可选：列出可用串口（依赖 pyserial）
    try:
        import serial.tools.list_ports as list_ports  # type: ignore
        ports = list(list_ports.comports())
        print("\n可用串口 (COM):")
        if not ports:
            print("  (无)")
        else:
            for it in ports:
                desc = f"{it.device} - {it.description}".strip()
                print(f"  - {desc}")
    except Exception:
        print("\n未安装或无法导入 pyserial，跳过串口检查")


def ensure_venv() -> None:
    print_header("创建虚拟环境（Windows）")
    if VENV_DIR.exists():
        print(f"已检测到虚拟环境: {VENV_DIR}")
    else:
        print("正在创建虚拟环境 .venv ...")
        run_cmd([sys.executable, "-m", "venv", str(VENV_DIR)])
        print("虚拟环境已创建")

    activate_hint = str(VENV_DIR / "Scripts" / "Activate.ps1")
    print(f"\n激活命令 (PowerShell):\n  {activate_hint}")
    print("如遇执行策略限制，可先执行:\n  Set-ExecutionPolicy -Scope CurrentUser RemoteSigned")


def install_requirements() -> None:
    print_header("安装依赖")
    if not REQUIREMENTS_FILE.exists():
        print(f"未找到 {REQUIREMENTS_FILE}，请确认项目根目录")
        sys.exit(1)

    # 使用当前解释器的 pip 安装到已激活的 venv 中
    run_cmd([sys.executable, "-m", "pip", "install", "--upgrade", "pip", "setuptools", "wheel"])
    run_cmd([sys.executable, "-m", "pip", "install", "-r", str(REQUIREMENTS_FILE)])
    print("依赖安装完成")


def run_system() -> None:
    print_header("启动 system.py")
    target = PROJECT_ROOT / "system.py"
    if not target.exists():
        print("未找到 system.py")
        sys.exit(1)
    run_cmd([sys.executable, str(target)], check=False)


def run_main() -> None:
    print_header("启动 main.py（演示/模拟）")
    target = PROJECT_ROOT / "main.py"
    if not target.exists():
        print("未找到 main.py")
        sys.exit(1)
    run_cmd([sys.executable, str(target)], check=False)


def main():
    parser = argparse.ArgumentParser(description="项目部署与迁移辅助脚本")
    parser.add_argument("--check", action="store_true", help="仅检查环境（默认行为）")
    parser.add_argument("--setup-venv", action="store_true", help="创建虚拟环境（.venv）")
    parser.add_argument("--install", action="store_true", help="安装依赖（需已激活 .venv）")
    parser.add_argument("--run-system", action="store_true", help="启动 system.py")
    parser.add_argument("--run-main", action="store_true", help="启动 main.py（演示/模拟）")

    args = parser.parse_args()

    # 无参数时，默认执行检查（Windows）
    if not any(vars(args).values()):
        check_environment()
        return

    if args.check:
        check_environment()
    if args.setup_venv:
        ensure_venv()
    if args.install:
        install_requirements()
    if args.run_system:
        run_system()
    if args.run_main:
        run_main()


if __name__ == "__main__":
    main()
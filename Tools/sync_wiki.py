#!/usr/bin/env python3
"""
sync_wiki.py — 一键同步 Skills 工具集、Wiki 文档，生成 CLAUDE.md，并修复本地运行配置。
"""

from __future__ import annotations

import os
import shutil
import stat
import subprocess
import sys
from pathlib import Path

# ── 常量 ────────────────────────────────────────────────────────────────────

REPO_URL = "https://github.com/TsingYun-Training-EC/TsingYun_Electronic_Control_Framework_RTOS.wiki.git"
ROOT = Path(__file__).resolve().parent.parent  # 仓库根目录，任意 CWD 运行均正确
WIKI_DIR = ROOT / "Wiki"
SKILLS_CMD = "npx skills add TsingYun-Training-EC/Electronic_Control_Toolsets -y"

# ── 辅助函数 ────────────────────────────────────────────────────────────────

def _git(*args: str) -> bool:
    """执行 git 子命令，返回是否成功。"""
    return subprocess.run(["git", *args]).returncode == 0


def _rmtree(path: Path) -> None:
    """强制删除目录。Windows 下 git 对象文件带只读属性，需先去除再重试。"""
    def _retry(func, target, _exc):
        os.chmod(target, stat.S_IWRITE)
        func(target)

    try:
        shutil.rmtree(path, onexc=_retry)  # Python 3.12+
    except TypeError:
        shutil.rmtree(path, onerror=_retry)  # Python 3.11 及以下

# ── 同步步骤 ────────────────────────────────────────────────────────────────

def sync_skills() -> bool:
    """通过 npx 同步 Skills，返回是否成功。"""
    print("── 同步 Skills ──")
    if shutil.which("npx") is None:
        print("[WARN] 未找到 npx (需安装 Node.js)，已跳过 Skills 同步")
        return False
    # 命令为固定字面量、无外部输入拼接；shell 方式规避 Windows 下 npx.cmd 的调用差异
    code = subprocess.run(SKILLS_CMD, shell=True).returncode
    if code == 0:
        print("[OK] Skills 同步完成")
        return True
    print(f"[WARN] Skills 同步失败 (退出码 {code})，继续同步 Wiki")
    return False


def sync_wiki() -> bool:
    """同步 Wiki 仓库，返回是否成功。"""
    print("── 同步 Wiki ──")

    # 情况1: Wiki 目录不存在，直接 clone
    if not WIKI_DIR.exists():
        print("Wiki 目录不存在，开始 clone 仓库...")
        if _git("clone", REPO_URL, str(WIKI_DIR)):
            print(f"[OK] 仓库已成功 clone 到 {WIKI_DIR}")
            return True
        print("[ERROR] clone 失败")
        return False

    # 情况2: 已是有效 Git 仓库，pull 更新
    if (WIKI_DIR / ".git").exists():
        print("检测到已有 Git 仓库，执行 git pull 更新...")
        if _git("-C", str(WIKI_DIR), "pull"):
            print("[OK] 仓库已更新完成")
            return True
        print("[ERROR] pull 失败")
        return False

    # 情况3: 存在但非有效仓库，删除后重新 clone
    print("检测到 Wiki 目录存在但非有效 Git 仓库，将删除后重新 clone...")
    _rmtree(WIKI_DIR)
    if _git("clone", REPO_URL, str(WIKI_DIR)):
        print("[OK] 已清理旧目录并重新 clone 完成")
        return True
    print("[ERROR] 重新 clone 失败")
    return False


def copy_agents_md() -> bool:
    """复制 AGENTS.md 为 CLAUDE.md，返回是否成功。"""
    src, dst = ROOT / "AGENTS.md", ROOT / "CLAUDE.md"
    if not src.exists():
        print(f"[WARN] 未找到 {src}，跳过 CLAUDE.md 生成")
        return False
    shutil.copyfile(src, dst)
    print("[OK] 已复制 AGENTS.md -> CLAUDE.md")
    return True


def fix_run_configs() -> bool:
    """将 .run/*-NoRTT.run.xml 中相对的 noRTT 板级配置改为绝对路径。

    CLion 的"运行"（仅下载）模式启动 openocd 时的 CWD 不在仓库根目录，
    相对路径的 board-config 会报 Can't find，故替换为含引号的绝对路径。
    替换串同样带引号，避免对已修复的文件重复替换。
    修复结果为机器相关路径，无提交价值，最后设为 skip-worktree 以免污染 git status。
    """
    name = "daplink_stm32H723_noRTT.cfg"
    old = f'"{name}"'
    new = f'"{ROOT / name}"'
    targets = sorted((ROOT / ".run").glob("*-NoRTT.run.xml"))
    for xml in targets:
        text = xml.read_text(encoding="utf-8")
        if old not in text:
            continue
        xml.write_text(text.replace(old, new), encoding="utf-8")
        print(f"[OK] 已修复 {xml.relative_to(ROOT)}")

    rels = [p.relative_to(ROOT).as_posix() for p in targets]
    if _git("-C", str(ROOT), "update-index", "--skip-worktree", *rels):
        print("[OK] 已对 .run 本地配置设置 git skip-worktree")
    else:
        print("[WARN] git update-index --skip-worktree 失败，.run 本地改动仍会显示在 git status 中")
    return True

# ── 入口 ────────────────────────────────────────────────────────────────────

def main() -> int:
    # 控制台走宽字符 API 无需处理；重定向到管道/文件时统一 UTF-8，避免本地编码乱码
    for stream in (sys.stdout, sys.stderr):
        if not stream.isatty() and stream.encoding and stream.encoding.lower() not in ("utf-8", "utf8"):
            stream.reconfigure(encoding="utf-8", errors="replace")

    sync_skills()
    wiki_ok = sync_wiki()
    copy_agents_md()
    fix_run_configs()
    return 0 if wiki_ok else 1


if __name__ == "__main__":
    sys.exit(main())

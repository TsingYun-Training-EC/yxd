#!/bin/bash

set -euo pipefail

REPO_URL="https://github.com/TsingYun-RoboMaster/TsingYun_Electronic_Control_Framework_RTOS.wiki.git"
WIKI_DIR="./Wiki"

# 情况1: Wiki 目录不存在，直接 clone
if [ ! -d "$WIKI_DIR" ]; then
    echo "Wiki 目录不存在，开始 clone 仓库..."
    git clone "$REPO_URL" "$WIKI_DIR"
    echo "✅ 仓库已成功 clone 到 $WIKI_DIR"
    exit 0
fi

# 情况2: Wiki 目录已存在，判断是否为有效 Git 仓库
if [ -d "$WIKI_DIR/.git" ]; then
    echo "检测到已有 Git 仓库，执行 git pull 更新..."
    cd "$WIKI_DIR"
    git pull
    echo "✅ 仓库已更新完成"
else
    # 情况3: 存在但不是有效仓库，删除后重新 clone
    echo "检测到 $WIKI_DIR 目录存在但非有效 Git 仓库，将删除后重新 clone..."
    rm -rf "$WIKI_DIR"
    git clone "$REPO_URL" "$WIKI_DIR"
    echo "✅ 已清理旧目录并重新 clone 完成"
fi
@echo off
setlocal enabledelayedexpansion

set "REPO_URL=https://github.com/TsingYun-RoboMaster/TsingYun_Electronic_Control_Framework_RTOS.wiki.git"
set "WIKI_DIR=Wiki"

REM 情况1: Wiki 目录不存在，直接 clone
if not exist "%WIKI_DIR%\" (
    echo Wiki 目录不存在，开始 clone 仓库...
    git clone "%REPO_URL%" "%WIKI_DIR%"
    if !errorlevel! equ 0 (
        echo [OK] 仓库已成功 clone 到 %WIKI_DIR%
    ) else (
        echo [ERROR] clone 失败
        exit /b 1
    )
    exit /b 0
)

REM 情况2: Wiki 目录已存在，判断是否为有效 Git 仓库（检查 .git 目录）
if exist "%WIKI_DIR%\.git\" (
    echo 检测到已有 Git 仓库，执行 git pull 更新...
    cd /d "%WIKI_DIR%"
    git pull
    if !errorlevel! equ 0 (
        echo [OK] 仓库已更新完成
    ) else (
        echo [ERROR] pull 失败
        exit /b 1
    )
) else (
    REM 情况3: 存在但不是有效仓库，删除后重新 clone
    echo 检测到 %WIKI_DIR% 目录存在但非有效 Git 仓库，将删除后重新 clone...
    rmdir /s /q "%WIKI_DIR%"
    git clone "%REPO_URL%" "%WIKI_DIR%"
    if !errorlevel! equ 0 (
        echo [OK] 已清理旧目录并重新 clone 完成
    ) else (
        echo [ERROR] 重新 clone 失败
        exit /b 1
    )
)

endlocal

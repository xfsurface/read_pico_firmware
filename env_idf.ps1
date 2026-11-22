# SPDX-FileCopyrightText: 2026 mindreset
# SPDX-License-Identifier: Apache-2.0
# 仅在当前 PowerShell 会话注入 ESP-IDF v6.1 环境变量，不污染系统全局环境。
$ErrorActionPreference = "Stop"
$root = $PSScriptRoot
$env:IDF_PATH = "$root\.espressif\esp-idf"
$env:IDF_TOOLS_PATH = "$root\.espressif\tools"
$env:PYTHON = "$root\.espressif\tools\python\python.exe"
$env:TZ = "UTC"
$env:PATH = "$root\.espressif\tools\python;$root\.espressif\tools\python\Scripts;$env:PATH"

. "$root\.espressif\esp-idf\export.ps1"

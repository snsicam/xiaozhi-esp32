#!/usr/bin/env bash
# XiaoZhi 固件便捷构建脚本：封装 scripts/build.py 与 idf.py，自动激活 ESP-IDF 环境。
# 用法见 ./build.sh --help
set -euo pipefail

# 定位项目根目录（脚本所在目录），并切到该目录
PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$PROJECT_ROOT"

################################################################################
# 默认配置（按需修改）
################################################################################
# ESP-IDF 安装路径（本项目使用 v6.1.1）
IDF_VERSION_EXPECTED="v6.1.1"
DEFAULT_IDF_PATH="${IDF_PATH:-$HOME/.espressif/${IDF_VERSION_EXPECTED}/esp-idf}"
IDF_TARGET="esp32p4"

# 默认 P4 板子（不传板子时使用）。当前目标硬件：
#   ESP32-P4-NANO-WIFI6-DB（微雪，板载 ESP32-C5-MINI-1U 无线模块，SDIO）
# 其它可选 P4 板子：
#   espressif/esp32-p4-function-ev-board   （C6 协处理器）
#   m5stack/corep4x                        （C6 协处理器）
#   m5stack/tab5
#   waveshare/esp32-p4-wifi6-touch-lcd
#   waveshare/esp32-p4-wifi6-touch-lcd-3.5
DEFAULT_BOARD="${XIAOZHI_DEFAULT_BOARD:-waveshare/esp32-p4-nano}"

# 默认变体名（留空则让 build.py 交互式选择）。
# P4 Nano 两个变体：
#   esp32-p4-nano-10.1-a     （P4 Rev1/Rev2，含 Rev<3 限制）
#   esp32-p4x-nano-10.1-a    （P4X Rev3，无 Rev<3 限制）← 当前默认
DEFAULT_VARIANT="${XIAOZHI_DEFAULT_VARIANT:-esp32-p4x-nano-10.1-a}"

# 默认固件语言（用户未显式传 --language 时使用）。
DEFAULT_LANGUAGE="${XIAOZHI_DEFAULT_LANGUAGE:-zh-CN}"

# 说明：P4-NANO-WIFI6-DB 板载 ESP32-C5-MINI-1U 无线模块（SDIO 从机）。
# 该 ESP-Hosted 从芯片配置（CONFIG_SLAVE_IDF_TARGET_ESP32C5=y 等）已写入
# main/boards/waveshare/esp32-p4-nano/config.json 的 sdkconfig_append，
# 脚本无需命令行透传；如需改动协处理器，直接编辑该 config.json。

################################################################################
# 激活 ESP-IDF 环境
################################################################################
check_idf_version() {
    local ver
    ver="$(idf.py --version 2>/dev/null | grep -oE 'v[0-9]+\.[0-9]+\.[0-9]+' || true)"
    [ "$ver" = "$IDF_VERSION_EXPECTED" ]
}

# 跨 IDF 版本切换时 CMake 生成器可能冲突，清理旧 build/ 缓存
check_generator_conflict() {
    local cache="build/CMakeCache.txt"
    [ -f "$cache" ] || return 0
    local cache_gen
    cache_gen="$(grep -i '^CMAKE_GENERATOR:' "$cache" 2>/dev/null | cut -d= -f2 || true)"
    if [ -n "$cache_gen" ] && [[ "$cache_gen" != *"Ninja"* ]]; then
        echo "[WARN] 检测到 CMake 生成器冲突: 缓存中为 '$cache_gen'，当前 IDF 使用 Ninja，自动清理 build/"
        rm -rf build
    fi
}

activate_idf() {
    # 已激活且版本匹配则直接返回
    if command -v idf.py >/dev/null 2>&1 && [ -n "${IDF_PATH:-}" ] && check_idf_version; then
        check_generator_conflict
        return 0
    fi

    local candidates=(
        "$HOME/.espressif/${IDF_VERSION_EXPECTED}/esp-idf"
        "${DEFAULT_IDF_PATH}"
        "${IDF_EXPORT:-}"
        "$HOME/esp-idf"
        "$HOME/esp/v6.1.1/esp-idf"
        "$HOME/esp/v6.1/esp-idf"
        "$HOME/esp/esp-idf"
        "/opt/esp-idf"
        "/esp/esp-idf"
    )

    for cand in "${candidates[@]}"; do
        [ -z "$cand" ] && continue
        if [ -f "$cand/export.sh" ]; then
            echo "[INFO] 激活 ESP-IDF: $cand"
            # shellcheck disable=SC1090
            source "$cand/export.sh" >/dev/null
            if check_idf_version; then
                check_generator_conflict
                return 0
            fi
            echo "[WARN] $cand 不是 $IDF_VERSION_EXPECTED，继续探测 ..."
        fi
    done

    cat >&2 <<EOF
[ERROR] 未找到 ESP-IDF $IDF_VERSION_EXPECTED 环境。请先安装 ESP-IDF，
并通过以下任一方式提供，然后重新运行本脚本：
  export IDF_PATH=/path/to/esp-idf
  或
  source /path/to/esp-idf/export.sh
EOF
    return 1
}

ensure_target() {
    if [ -f sdkconfig ] && grep -q "CONFIG_IDF_TARGET=\"$IDF_TARGET\"" sdkconfig; then
        return 0
    fi
    echo "[INFO] 设置目标芯片为 $IDF_TARGET ..."
    idf.py set-target "$IDF_TARGET"
}

################################################################################
# 调用标准构建入口
################################################################################
# 统一使用 python（与 idf.py 的 #!/usr/bin/env python 一致）：
# 若此处用 python3，CMakeCache.PYTHON 会写入 .../bin/python3，
# 随后 idf.py menuconfig 会因 sys.executable 为 .../bin/python 而报环境不一致。
run_build_py() {
    python scripts/build.py "$@"
}

################################################################################
# 帮助
################################################################################
usage() {
    cat <<'EOF'
XiaoZhi 固件便捷构建脚本（默认 ESP-IDF v6.1.1，默认板子：微雪 ESP32-P4-NANO-WIFI6-DB / 变体 esp32-p4x-nano-10.1-a，默认语言 zh-CN）

用法:
  ./build.sh [build] [board] [variant] [选项...]
                                           直接 ./build.sh 即构建默认板子；任意未知参数都会被当作 build 的参数
  ./build.sh list [--json]                 列出所有支持的板子与变体
  ./build.sh flash [monitor] [-p /dev/ttyUSBx]
                                           烧录到设备；带 monitor 则烧录后自动启动 espflash 监控
  ./build.sh erase-nvs [-p /dev/ttyUSBx]   擦除 NVS 分区（清除已保存 WiFi/RTSP 参数，按当前分区表定位）
  ./build.sh monitor [-p /dev/ttyUSBx]     串口监视（espflash）
  ./build.sh menuconfig                     图形化配置
  ./build.sh clean                         完全清理（idf.py fullclean）
  ./build.sh shell                         进入已激活 ESP-IDF 的子 shell

可透传给 scripts/build.py 的常用选项（用于 build 子命令）:
  --language zh-CN          固件语言，默认 zh-CN（可被 XIAOZHI_DEFAULT_LANGUAGE 覆盖）
  --wake-word nihaoxiaozhi | hiesp | disabled
  --wake-word-display-name "你好小智"
  --zip                     构建后打包 releases/v<版本>_<名称>.zip
  --build-options-json '{"key":true}'   语义化板级选项
  -c, --config config.json  指定配置文件名

示例:
  ./build.sh list
  ./build.sh build                                # 直接构建默认 P4 Nano (esp32-p4x-nano-10.1-a)
  ./build.sh build waveshare/esp32-p4-nano esp32-p4-nano-10.1-a --language zh-CN
  ./build.sh build espressif/esp32-p4-function-ev-board esp32-p4x-function-ev-board
  ./build.sh flash monitor
  ./build.sh clean
EOF
}

################################################################################
# 子命令分发
################################################################################
cmd="${1:-}"
# 已知子命令白名单；不在白名单（含空、或直接带选项）时默认走 build
KNOWN_CMDS="list build flash erase-nvs monitor menuconfig clean shell"
is_known=false
for k in $KNOWN_CMDS; do
    if [ "$cmd" = "$k" ]; then is_known=true; break; fi
done
if [ "$cmd" = "-h" ] || [ "$cmd" = "--help" ] || [ "$cmd" = "help" ]; then
    usage
    exit 0
fi
if ! $is_known; then
    # 第一个参数不是已知子命令，把它当作 build 的参数，默认执行 build
    set -- build "$@"
    cmd="build"
fi

case "$cmd" in
    -h | --help | help)
        usage
        exit 0
        ;;

    list)
        shift
        activate_idf
        run_build_py --list-boards "$@"
        ;;

    build)
        shift
        activate_idf
        board=""
        # 第一个位置参数若不以 '-' 开头，视为板子目录；否则回退默认板子
        if [ $# -gt 0 ] && [[ "$1" != -* ]]; then
            board="$1"
            shift
        fi
        if [ -z "$board" ]; then
            board="$DEFAULT_BOARD"
            echo "[INFO] 未指定板子，使用默认 P4 板子: $board"
        fi

        extra=()
        # 下一个位置参数若不以 '-' 开头，视为变体名（--name）
        if [ $# -gt 0 ] && [[ "$1" != -* ]]; then
            extra+=(--name "$1")
            shift
        elif [ -n "$DEFAULT_VARIANT" ]; then
            # 未显式指定变体时，回退到默认变体
            extra+=(--name "$DEFAULT_VARIANT")
        fi

        # 用户未显式传 --language 时，追加默认语言
        lang_set=false
        for a in "$@"; do
            case "$a" in
                --language|--language=*) lang_set=true ;;
            esac
        done
        if ! $lang_set; then
            extra+=(--language "$DEFAULT_LANGUAGE")
        fi

        run_build_py "$board" "${extra[@]}" "$@"
        ;;

    flash)
        shift
        activate_idf
        # 直接用 esptool 烧录已编译好的固件，绕过 idf.py 的 CMake/Python 环境一致性检查。
        # 这样即便 build/ 缓存与当前 Python 环境不一致，也能正常烧录。
        # 固件需先通过 ./build.sh（即 build.py）编译生成。
        if [ ! -f build/flash_args ]; then
            echo "[ERROR] 未找到 build/flash_args，请先执行一次 ./build.sh 编译固件" >&2
            exit 1
        fi
        # 自动探测串口：--port 指定优先，否则扫描 /dev/ttyACM* /dev/ttyUSB*
        port=""
        monitor_after=false
        # 逐参数解析，跳过 -p/--port 及其值
        while [ $# -gt 0 ]; do
            case "$1" in
                -p|--port) port="$2"; shift ;;
                --port=*) port="${1#--port=}" ;;
                monitor) monitor_after=true ;;
            esac
            shift
        done
        # 如果没显式指定 port，自动探测
        if [ -z "$port" ]; then
            for d in /dev/ttyACM0 /dev/ttyUSB0 /dev/ttyACM* /dev/ttyUSB*; do
                [ -e "$d" ] && port="$d" && break
            done
        fi
        if [ -z "$port" ]; then
            echo "[ERROR] 未发现串口设备 /dev/ttyACM* 或 /dev/ttyUSB*，请用 ./build.sh flash -p /dev/ttyUSBx 指定" >&2
            exit 1
        fi
        echo "[INFO] 烧录串口: $port"
        # flash_args 内的 bin 路径是相对 build/ 的，需切到 build 目录执行
        ( cd build && python -m esptool --chip esp32p4 -p "$port" -b 460800 \
            --before default-reset --after hard-reset \
            write-flash @flash_args )
        # 烧录完成后如果带了 monitor 参数，用 espflash 启动监控
        if $monitor_after; then
            echo "[INFO] 启动 espflash monitor ..."
            exec espflash monitor --port "$port" --baud 115200
        fi
        ;;

    erase-nvs)
        shift
        activate_idf
        # 自动探测串口
        port=""
        while [ $# -gt 0 ]; do
            case "$1" in
                -p|--port) port="$2"; shift ;;
                --port=*) port="${1#--port=}" ;;
            esac
            shift
        done
        if [ -z "$port" ]; then
            for d in /dev/ttyACM0 /dev/ttyUSB0 /dev/ttyACM* /dev/ttyUSB*; do
                [ -e "$d" ] && port="$d" && break
            done
        fi
        if [ -z "$port" ]; then
            echo "[ERROR] 未发现串口设备，请用 ./build.sh erase-nvs -p /dev/ttyUSBx 指定" >&2
            exit 1
        fi
        # 从当前 sdkconfig 指定的分区表解析 nvs 分区偏移与大小，避免不同容量分区表写错地址
        partition_csv="$(sed -n 's/^CONFIG_PARTITION_TABLE_CUSTOM_FILENAME="\(.*\)"$/\1/p' sdkconfig 2>/dev/null || true)"
        if [ -z "$partition_csv" ]; then
            partition_csv="$(sed -n 's/^CONFIG_PARTITION_TABLE_FILENAME="\(.*\)"$/\1/p' sdkconfig 2>/dev/null || true)"
        fi
        partition_csv="${partition_csv:-partitions/v2/16m.csv}"
        table_offset="$(sed -n 's/^CONFIG_PARTITION_TABLE_OFFSET=\(.*\)$/\1/p' sdkconfig 2>/dev/null || true)"
        table_offset="${table_offset:-0x8000}"
        if [ ! -f "$partition_csv" ]; then
            echo "[ERROR] 分区表文件不存在: $partition_csv" >&2
            exit 1
        fi
        read -r nvs_offset nvs_size < <(python3 - "$partition_csv" "$table_offset" <<'PY'
import re, sys

def parse_num(s, default=None):
    s = s.strip()
    if not s:
        return default
    m = re.fullmatch(r"0x([0-9a-fA-F]+)", s)
    if m:
        return int(m.group(1), 16)
    m = re.fullmatch(r"(\d+)([KM]?)", s, re.I)
    if m:
        return int(m.group(1)) * {"": 1, "K": 1024, "M": 1024 * 1024}[m.group(2).upper()]
    return None

prev_end = parse_num(sys.argv[2], 0x8000)
for raw in open(sys.argv[1], encoding="utf-8"):
    line = raw.split("#", 1)[0].strip()
    if not line:
        continue
    parts = [p.strip() for p in line.split(",")]
    if len(parts) < 5:
        continue
    name, ptype, subtype, offset, size = parts[:5]
    off = parse_num(offset, prev_end)
    sz = parse_num(size)
    if off is None or sz is None:
        continue
    prev_end = off + sz
    if name == "nvs" and ptype == "data" and subtype == "nvs":
        print(hex(off), hex(sz))
        break
PY
        )
        if [ -z "$nvs_offset" ] || [ -z "$nvs_size" ]; then
            echo "[ERROR] 分区表 $partition_csv 中未找到 nvs 分区" >&2
            exit 1
        fi
        echo "[INFO] 擦除 NVS 分区: offset=$nvs_offset size=$nvs_size, 串口: $port"
        python -m esptool --chip "$IDF_TARGET" -p "$port" -b 460800 \
            erase_region "$nvs_offset" "$nvs_size"
        ;;

    monitor)
        shift
        activate_idf
        # 自动探测串口
        port=""
        if [ $# -gt 0 ] && [[ "$1" == "-p" || "$1" == "--port" ]]; then
            port="$2"
            shift 2
        elif [ $# -gt 0 ] && [[ "$1" == --port=* ]]; then
            port="${1#--port=}"
            shift
        else
            for d in /dev/ttyACM0 /dev/ttyUSB0 /dev/ttyACM* /dev/ttyUSB*; do
                [ -e "$d" ] && port="$d" && break
            done
        fi
        if [ -z "$port" ]; then
            echo "[ERROR] 未发现串口设备，请用 ./build.sh monitor -p /dev/ttyUSBx 指定" >&2
            exit 1
        fi
        echo "[INFO] espflash monitor: $port"
        exec espflash monitor --port "$port" --baud 115200 "$@"
        ;;

    menuconfig)
        shift
        activate_idf
        ensure_target
        idf.py menuconfig "$@"
        ;;

    clean | fullclean)
        shift
        activate_idf
        idf.py fullclean "$@"
        ;;

    shell)
        shift
        activate_idf
        "${SHELL:-bash}" "$@"
        ;;

    *)
        echo "[ERROR] 未知子命令: $cmd" >&2
        usage
        exit 1
        ;;
esac

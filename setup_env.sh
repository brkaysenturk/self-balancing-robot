#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "$0")"

export PYTHONDONTWRITEBYTECODE=1
export RUFF_NO_CACHE=true
export PIP_NO_CACHE_DIR=1

if [ ! -f ".env" ] && [ -f ".env.example" ]; then
    cp ".env.example" ".env"
fi

echo "=============================================================="
echo "   SELF BALANCING ROBOT // OTOMATIK ORTAM KURULUMU (POSIX)"
echo "=============================================================="
echo

PY_CMD=""
for cand in python3.12 python3.11 python3.10 python3.13 python3.14 python3 python; do
    if command -v "$cand" >/dev/null 2>&1; then
        if "$cand" -c "import sys; raise SystemExit(0 if (3, 10) <= sys.version_info[:2] < (3, 15) else 1)" 2>/dev/null; then
            PY_CMD="$cand"
            break
        fi
    fi
done

if [ -z "$PY_CMD" ]; then
    echo "[HATA] Python 3.10 - 3.14 bulunamadi." >&2
    exit 1
fi

echo "[OK] Python bulundu: $("$PY_CMD" -c 'import sys; print(sys.version.split()[0], sys.executable)')"

VENV_PY="venv/bin/python"
if [ ! -x "$VENV_PY" ] || ! "$VENV_PY" -c "import sys; raise SystemExit(0 if (3, 10) <= sys.version_info[:2] < (3, 15) else 1)" 2>/dev/null; then
    echo "[1/3] Sanal ortam olusturuluyor (venv)..."
    rm -rf venv
    "$PY_CMD" -m venv venv
else
    echo "[INFO] Mevcut venv kullanilabilir."
fi

echo
echo "[2/3] pip guncelleniyor..."
"$VENV_PY" -B -m pip install --upgrade pip

echo
echo "[3/3] Proje ve tum analiz/test bagimliliklari kuruluyor (.[all])..."
"$VENV_PY" -B -m pip install -e ".[all]"

echo
echo "[Dogrulama] Proje ve ana bagimliliklar kontrol ediliyor..."
"$VENV_PY" -B -c "import matplotlib, numpy, optuna, platformio, pytest, self_balancing_robot; print('[OK] numpy', numpy.__version__, '| matplotlib', matplotlib.__version__, '| optuna', optuna.__version__, '| pytest', pytest.__version__, '| pio', platformio.__version__)"

if ! command -v g++ >/dev/null 2>&1; then
    echo "[UYARI] PATH uzerinde g++ derleyicisi bulunamadi; C++/Python eslik testleri atlanacaktir."
fi

echo
echo "[Webots] Webots kontrolculeri icin runtime.ini yapilandiriliyor..."
"$VENV_PY" -B -m self_balancing_robot.launcher --mode setup-webots

echo
echo "=============================================================="
echo " [TAMAMLANDI] Proje ortami venv icinde hazir."
echo " Baslatma: venv/bin/python -B robot_launcher.py"
echo " Testler:  venv/bin/python -B -m pytest tests/ -q"
echo " Lint:     venv/bin/python -B -m ruff check robot_launcher.py self_balancing_robot tests analysis webots docs/cad esp32/build_firmware.py"
echo "=============================================================="

set -e
apt-get update -qq && apt-get install -y -qq libosmesa6 libegl1 libgl1 libglib2.0-0 > /dev/null
cd /work && python -m venv /venv && /venv/bin/pip install -q -r requirements.txt
export MUJOCO_GL=osmesa PYOPENGL_PLATFORM=osmesa
/venv/bin/python -m pytest -q tests 2>&1 | tail -3
/venv/bin/python main.py --seed 402 --f1 --f2 --out /out/linux_demo_402

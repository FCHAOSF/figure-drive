#!/usr/bin/env bash
# 一键重建全部产物：音轨 -> 节拍图 -> 动作编译 -> 演示 bundle -> 交叉校验
# 依赖：python3 + numpy（演示本身零依赖，不需要 node，除非要跑交叉校验）
set -euo pipefail
cd "$(dirname "$0")/.."

echo "== 1/5 合成演示音轨 =="
python3 tools/synth_track.py

echo "== 2/5 离线节拍检测（与自建真值比对，FAIL 会退出） =="
python3 tools/beat_detect.py

echo "== 3/5 编译动作 + 限位/限速/力矩校验 =="
python3 tools/compile_motions.py

echo "== 4/5 打包演示数据 =="
python3 tools/build_demo_data.py

echo "== 5/5 交叉校验（Python 参考实现 vs 演示侧 JS） =="
python3 tools/crosscheck_interp.py
if command -v node >/dev/null 2>&1; then
  node tools/crosscheck_interp.mjs
else
  echo "跳过：未安装 node"
fi

echo
echo "完成。直接打开 demo/index.html 即可评审。"

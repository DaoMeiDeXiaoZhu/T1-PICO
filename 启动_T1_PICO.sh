#!/usr/bin/env bash
set -euo pipefail
umask 077
root=$(dirname -- "$(realpath -- "${BASH_SOURCE[0]}")")
cd "$root"
case "${1:-}" in
  --help|-h) echo '启动_T1_PICO.sh [--check | --legacy-clock]    T1 add56 · Pico 全身跟随 · 仅 MuJoCo 本机仿真'; exit 0 ;;
  --check|--legacy-clock|'') ;;
  *) echo '支持 --check 自检或 --legacy-clock 原时钟，直接运行进入 Pico 遥操。' >&2; exit 2 ;;
esac
if [[ ${1:-} != --check && ! -t 0 ]]; then
  exec gnome-terminal --title='T1 · add56 · Pico' -- "$root/启动_T1_PICO.sh" "$@"
fi
g="$root/src/sonic_add56"
c="$root/checkpoints/T1_l3/add56"
fail(){ echo "启动失败，$*" >&2; exit 1; }
echo 'T1_l3  |  SONIC add56  |  MuJoCo + Pico'
[[ -d "$root/runtime/official" && -x "$root/runtime/python" ]] || fail '请先按 README 运行 python3 tools/prepare.py'
(cd "$c" && sha256sum --quiet -c weights.sha256) || fail 'T1 部署文件缺失或校验不符'
sha256sum --quiet -c runtime.sha256 || fail '规划器、站姿或观测配置校验不符'
[[ -x /opt/apps/roboticsservice/RoboticsServiceProcess ]] || fail '未安装 Pico PC 服务'
(
 source "$g/env.sh"
 exe="$SONIC_ROOT/gear_sonic_deploy/target/release/g1_deploy_onnx_ref"
 [[ -x "$exe" && -s "$RUNTIME/planner/target_vel/V2/planner_sonic.onnx" ]] || fail '缺少控制器或步态规划器'
 deps=$(ldd "$exe")
 if grep -q 'not found' <<< "$deps";then grep 'not found' <<< "$deps";exit 1;fi
)
choose_ports(){
  local p
  for ((p=15566;p<15766;p+=2));do
    if ! listen "$p" && ! listen "$((p+1))";then
      export T1_POSE_PORT="$p" T1_FEEDBACK_PORT="$((p+1))"
      echo "本机 SONIC 端口  Pico → 控制器 $T1_POSE_PORT，控制器 → Pico $T1_FEEDBACK_PORT"
      return
    fi
  done
  fail '端口 15566–15765 未找到空闲端口对'
}
listen(){
  local rows
  rows=$(ss -H -ltn "sport = :$1") || fail "无法检查端口 $1"
  [[ -n "$rows" ]]
}
if [[ ${1:-} == --check ]]; then
  choose_ports
  source "$g/pythonenv.sh"
  "$T1_PYTHON" -Bu "$g/check.py"
  echo '自检通过，未启动实时遥操。'
  exit 0
fi
[[ -n ${DISPLAY:-} ]] || fail '请在本机图形桌面运行'
exec 9>"$g/launch.lock"
flock -n 9 || fail '本目录的 T1 遥操已在运行'
for unit in sonic-g1-sim sonic-g1-pico sonic-t1-deploy-sim sonic-t1-sim sonic-t1-deploy-pico;do
  if systemctl --user is-active --quiet "$unit";then
    fail "$unit 正在运行，请先关闭该仿真会话。"
  fi
done
if controller=$(pgrep -u "$UID" -af '(^|/)g1_deploy_onnx_ref lo ');then
  fail "检测到本机控制器 $controller"
fi
choose_ports
if ! listen 60061;then
 d=/opt/apps/roboticsservice
 if ! systemctl --user is-active --quiet pico-pc-service;then
  systemd-run --user --collect --unit=pico-pc-service --working-directory="$d" --setenv=LD_LIBRARY_PATH="$d:$d/lib:$d/SDK/x64" --setenv=DISPLAY="$DISPLAY" --setenv=XAUTHORITY="${XAUTHORITY:-$HOME/.Xauthority}" "$d/RoboticsServiceProcess"
 fi
 for i in {1..60};do if listen 60061;then break;fi;sleep .25;done
 listen 60061 || fail '请检查 XRoboToolkit PC Service'
fi
cd "$g"
mkdir -p logs
for file in sim.log policy.log pico.log startup.csv feet.csv;do
 if [[ -f logs/$file ]];then mv -f -- "logs/$file" "logs/$file.previous";fi
done
clock=fixed
if [[ ${1:-} == --legacy-clock ]];then
 clock=legacy
 echo '使用原始仿真计时'
else
 echo '实时时钟 1.00× | 物理步长 5 ms（200 Hz）| Pico 50 Hz'
fi
launch(){
 local key=$1
 local args=()
 if [[ $key == sim ]];then args+=("--setenv=T1_CLOCK=$clock");fi
 if [[ $key == pico ]];then args+=("--setenv=T1_POSE_PORT=$T1_POSE_PORT" "--setenv=T1_FEEDBACK_PORT=$T1_FEEDBACK_PORT" --property=BindsTo=sonic-t1-deploy-sim.service --property=After=sonic-t1-deploy-sim.service);fi
 systemd-run --user --collect --unit="sonic-t1-deploy-$key" --working-directory="$g" --setenv=DISPLAY="$DISPLAY" --setenv=XAUTHORITY="${XAUTHORITY:-$HOME/.Xauthority}" --setenv=PATH="$PATH" --property=LimitCORE=0 --property=UMask=0077 --property="StandardOutput=append:$g/logs/$key.log" --property=StandardError=inherit "${args[@]}" /bin/bash "$g/$key.sh"
}
launch sim
cleanup(){ systemctl --user stop sonic-t1-deploy-sim.service >/dev/null 2>&1 || true; }
trap cleanup EXIT
for i in {1..120};do
 if [[ -s logs/feet.csv ]];then break;fi
 systemctl --user is-active --quiet sonic-t1-deploy-sim || break
 sleep .25
done
[[ -s logs/feet.csv ]] || { tail -20 logs/sim.log;fail 'MuJoCo 未正常启动'; }
launch pico
echo '等待 Init Done 和 Pico 全身跟踪数据。自然站立，按 A+B+X+Y 接管，松开按键。'
echo '双脚贴地起步，自动平滑接管，无需按 9。站稳后按 A+X 进入全身跟随。'
echo '退出时在此终端按 Ctrl+C。'
bash "$g/policy.sh"

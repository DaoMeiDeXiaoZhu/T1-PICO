import tempfile
from pathlib import Path
import t1_scene
import xrobotoolkit_sdk
import gear_sonic.scripts.pico_manager_thread_server
with tempfile.TemporaryDirectory() as work:
    t1_scene.logs=Path(work)
    s=object.__new__(t1_scene.T1Env)
    s.config={'INTERFACE':'lo','FREE_BASE':False}
    s.onscreen=False
    s.sim_dt=.005
    s.init_scene()
    s.num_hand_dof=7
    assert len(s.prepare_obs()['body_q']) == 29
    assert s.mj_model.nu == 43
    import numpy as np
    import json
    meta=json.loads((t1_scene.robot/'robots/T1_l3/stance.json').read_text())
    for name,rest in zip(meta['names'],meta['rest'],strict=True):
        np.testing.assert_allclose(s.mj_data.joint(name).qpos,rest,atol=1e-9)
    z=(s.mj_data.geom_xpos[s.pads,2]-s.mj_model.geom_size[s.pads,0]).min(axis=1)
    np.testing.assert_allclose(z-s.mj_data.geom_xpos[s.floor,2],.001,atol=1e-5)
    assert not s.active and s.elastic_band is None
    s.mj_data.qpos[2]+=.10
    s.reset()
    np.testing.assert_allclose(s.mj_data.qpos,s.stance)
    assert not np.any(s.mj_data.qvel)
    s.log.close()
    s.ramp.close()
print('T1 add56 机身 29 关节，双手 14 驱动，Pico SDK 与管理器加载成功。')

# Check the manager's delayed imports and SMPL resources before opening the headset.
import torch
from gear_sonic.scripts import pico_manager_thread_server as pico
from gear_sonic.trl.utils.torch_transform import compute_human_joints

for name in ('is_body_data_available', 'get_body_joints_pose', 'get_time_stamp_ns',
             'get_A_button', 'get_B_button', 'get_X_button', 'get_Y_button'):
    if not callable(getattr(xrobotoolkit_sdk, name, None)):
        raise RuntimeError(f'XRoboToolkit SDK 缺少 {name}')
pico.ThreePointPose()
hands = pico.init_hand_ik_solvers()
assert len(hands) == 2 and all(hand is not None for hand in hands)
joints = compute_human_joints(torch.zeros(1, 63), torch.zeros(1, 3))
assert torch.isfinite(joints).all()
packet = pico.build_command_message(start=False, stop=False, planner=False)
assert packet.startswith(b'command')
print('Pico 身体跟踪和按键 API、三点参考、双手 IK、SMPL 前向运动学和 ZMQ 命令编码通过。')

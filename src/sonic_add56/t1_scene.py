"""T1 scene adapter for NVIDIA SONIC Release. Only the simulated robot boundary changes."""
import sys,os,time,runpy,json,hashlib
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
import mujoco as mj
import mujoco.viewer
from gear_sonic.utils.mujoco_sim import base_sim as sim
base=Path(__file__).resolve().parent
robot=base.parents[1]
sys.path.append(str(robot/'src'))
from t1_sim_hands import add_finger_actuators
trial=os.environ.get('T1_HEADLESS_TEST')=='1'
logs=base/'logs'
fixed_clock = not trial and os.environ.get('T1_CLOCK', 'fixed') == 'fixed'
if fixed_clock:
    from t1_clock import Display, run_desktop
    sim.BaseSimulator.start = run_desktop

class T1Env(sim.DefaultEnv):
    def init_scene(self):
        assert self.config['INTERFACE']=='lo' and self.sim_dt==.005 and not self.config['FREE_BASE']
        c=json.loads((robot/'checkpoints/T1_l3/add56/codec.json').read_text())
        params=np.loadtxt(robot/'checkpoints/T1_l3/add56/params.txt')
        hw=params[:,0].astype(int)
        for i,name in enumerate(['g1_default','g1_scale'],1):
            np.testing.assert_allclose(params[:,i],np.array(c[name])[hw],atol=1e-6)
        self.F=np.array(c['forward_matrix'])[np.ix_(hw,hw)]
        self.inv=np.linalg.inv(self.F)
        self.bias=np.array(c['forward_bias'])[hw]
        self.nominal=params[:,1]@self.F+self.bias
        folder=robot/'robots/T1_l3'
        path=folder/'mjcf/T1_l3_hand.xml'
        assert hashlib.sha256(path.read_bytes()).hexdigest()==c['source_hashes']['t1_mjcf']
        xml=ET.parse(path).getroot()
        xml.find('compiler').set('meshdir',str(folder/'meshes'))
        xml.find(".//body[@name='torso_pitch_link']").set('name','torso_link')
        ET.SubElement(xml.find('worldbody'),'light',pos='0 -2 4',dir='0 0 -1')
        fingers,_=add_finger_actuators(xml)
        # The official sim applies PD from LowCmd in software. Use torque actuators
        # in joint order to avoid applying a second set of position servos.
        act=xml.find('actuator')
        actuators={a.get('joint'):a for a in act}
        act.clear()
        order=mj.MjModel.from_xml_string(ET.tostring(xml,encoding='unicode').split('<keyframe>')[0].split('<actuator')[0]+'</mujoco>')
        for j in sorted(xml.find('worldbody').iter('joint'),key=lambda j:order.joint(j.get('name')).id):
            if j.get('type')=='free':continue
            a=actuators[j.get('name')]
            ET.SubElement(act,'motor',**{k:v for k,v in a.attrib.items() if k not in ('kp','kv','ctrllimited')})
        self.mj_model=m=mj.MjModel.from_xml_string(ET.tostring(xml,encoding='unicode'))
        m.opt.timestep=self.sim_dt
        self.mj_data=d=mj.MjData(m)
        mj.mj_forward(m,d)
        self.torque_limit=m.actuator_forcerange[:,1].copy()
        assert np.array_equal(m.actuator_trnid[:,0],np.arange(1,44)),m.actuator_trnid[:,0]
        self.root_body='base_link'
        self.root_body_id=self.band_attached_link=m.body('base_link').id
        self.torso_index=m.body('torso_link').id
        self.qpos_offset,self.qvel_offset=7,6
        self.use_floating_root_link=True
        self.use_constrained_root_link=False
        self.body_joint_index=np.array([m.joint(c['t1_names'][i]).id for i in hw])
        self.left_hand_index,self.right_hand_index=[np.array([m.joint(n+'_joint').id for n in hand]) for hand in fingers]
        self.floor=m.geom('floor').id
        self.pads=np.stack([np.flatnonzero((m.geom_bodyid==m.body('leg_'+s+'_ankle_roll_link').id)&
                   (m.geom_type==mj.mjtGeom.mjGEOM_SPHERE)&(m.geom_contype!=0)) for s in ('left','right')])
        # Use the original T1 rest angles, keyed by joint name.
        self.elastic_band=None
        meta=json.loads((robot/'robots/T1_l3/stance.json').read_text())
        rest=dict(zip(meta['names'],meta['rest'],strict=True))
        assert set(rest)=={m.joint(i).name for i in range(1,m.njnt)}
        self.stance=m.qpos0.copy()
        for name,angle in rest.items():
            self.stance[m.joint(name).qposadr[0]]=angle
        d.qpos[:]=self.stance
        mj.mj_forward(m,d)
        clearance=d.geom_xpos[self.pads,2]-m.geom_size[self.pads,0]-d.geom_xpos[self.floor,2]
        self.stance[2]+=.001-clearance.min()
        self.rest=self.stance[self.body_joint_index+6]
        self.ready_log=logs/'policy.log'
        self.log_offset=self.ready_log.stat().st_size if self.ready_log.exists() else 0
        self.ready=False
        self.ready_cmd=None
        self.reset()

        self.viewer=None
        if self.onscreen and not trial:
            launch_viewer = Display if fixed_clock else mj.viewer.launch_passive
            self.viewer=launch_viewer(m,d,show_left_ui=False,show_right_ui=False)
            self.viewer.cam.lookat[:]=[0,0,.75]
            self.viewer.cam.distance=2.95
            self.viewer.cam.azimuth=135
            self.viewer.cam.elevation=-12
        self.log=open(logs/'feet.csv','w')
        self.log.write('monotonic_s,sim_s,hoist,root_z_m,up,left_cm,right_cm,floor_contacts\n')
        self.ramp=open(logs/'startup.csv','w',buffering=1)
        self.ramp.write('monotonic_s,sim_s,hoist,kp_max,pose_error_max_rad,target_error_max_rad,max_effort_Nm,blend\n')
        self.kp_max=self.target_error=0.
        self.frames=0
        print('T1 standing on both feet. Waiting for ABXY and planner readiness; no hoist.',flush=True)
    def reset(self):
        super().reset()
        self.mj_data.qpos[:]=self.stance
        self.mj_data.time=getattr(self,'frames',0)*self.sim_dt
        self.active=False
        self.steps=0
        self.mix=0.
        mj.mj_forward(self.mj_model,self.mj_data)
        self.mj_data.qacc[:]=0.
        self.mj_data.qacc_warmstart[:]=0.

    def can_start(self):
        u=self.unitree_bridge
        if not self.ready:
            if trial:
                self.ready=(logs/'release').exists()
            elif self.frames%3==0 and self.ready_log.is_file():
                # Only complete log lines written by the current controller.
                with self.ready_log.open('rb') as stream:
                    stream.seek(self.log_offset)
                    for line in stream:
                        if not line.endswith(b'\n'):break
                        self.log_offset+=len(line)
                        if b'Planner initialized successfully' in line or b'motion name is planner_motion' in line:
                            self.ready=True
                            break
            if not self.ready:return False
            self.ready_cmd=u.low_cmd
        with u.low_cmd_lock:
            return (u.low_cmd_received and u.low_cmd is not self.ready_cmd
                    and max(j.kp for j in u.low_cmd.motor_cmd[:29])>1.)

    def compute_hand_torques(self):
        return self.mix*super().compute_hand_torques()

    def prepare_obs(self):
        obs=super().prepare_obs()
        obs['body_q']=(obs['body_q']-self.bias)@self.inv
        for key in ['body_dq','body_ddq']:obs[key]=obs[key]@self.inv
        obs['body_tau_est']=obs['body_tau_est']@self.F.T
        return obs
    def compute_body_torques(self):
        u=self.unitree_bridge
        if u is None or not u.low_cmd_received:return np.zeros(29)
        with u.low_cmd_lock:
            cmd=u.low_cmd.motor_cmd[:29]
        q,v,kp,kd,tau=np.array([(a.q,a.dq,a.kp,a.kd,a.tau) for a in cmd]).T
        target=q@self.F+self.bias
        idx=self.body_joint_index
        d=self.mj_data
        self.kp_max=kp.max()
        self.target_error=np.max(np.abs(target-self.nominal))
        f=self.mix
        desired=self.rest+f*(target-self.rest) if f<1. else target
        return f*(tau@self.inv.T) + kp*(desired-d.qpos[idx+6]) + kd*(f*(v@self.F)-d.qvel[idx+5])
    def sim_step(self):
        if not self.active and self.can_start():
            self.active=True
            print('T1 planner ready. Smooth handover.',flush=True)
        if self.active:
            self.steps+=1
            f=min(self.steps/60.,1.)
            self.mix=f*f*(3.-2.*f)
            super().sim_step()
        else:
            # Keep DDS ticks moving throughout boot without falling under gravity.
            self.obs=self.prepare_obs()
            self.unitree_bridge.PublishLowState(self.obs)
            if self.unitree_bridge.joystick:self.unitree_bridge.PublishWirelessController()
            self.mj_data.time+=self.sim_dt
        m,d=self.mj_model,self.mj_data
        h=0
        z=((d.geom_xpos[self.pads,2]-m.geom_size[self.pads,0]).min(axis=1)-d.geom_xpos[self.floor,2])*100
        n=np.count_nonzero(d.contact.geom==self.floor)
        now=time.monotonic()
        self.log.write(f'{now:.6f},{d.time:.4f},{h},{d.qpos[2]:.5f},{d.xmat[self.root_body_id,8]:.5f},{z[0]:.4f},{z[1]:.4f},{n}\n')
        if self.frames%10==0:
            self.log.flush()
            err=np.max(abs(d.qpos[self.body_joint_index+6]-self.rest))
            self.ramp.write(f'{now:.5f},{d.time:.4f},{h},{self.kp_max:.3f},{err:.6f},{self.target_error:.6f},{abs(d.actuator_force[self.body_joint_index-1]).max():.5f},{self.mix:.6f}\n')
        self.frames+=1
sim.DefaultEnv=T1Env
if __name__=='__main__':runpy.run_path('gear_sonic/scripts/run_sim_loop.py',run_name='__main__')

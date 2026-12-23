"""Local T1 MuJoCo only. Pace the original 5 ms steps against the host monotonic clock."""
import time
import pickle

# Keep the simulation on the same time base as the live 50 Hz Pico stream.
SIM_RATE = 1.00

def run_desktop(self):
    env = self.sim_env
    assert self.sim_dt == 0.005 and self.config['INTERFACE'] == 'lo'
    period = self.sim_dt / SIM_RATE
    view_every = max(1, int(self.viewer_dt / self.sim_dt))
    reward_every = max(1, int(self.reward_dt / self.sim_dt))
    image_every = max(1, int(self.image_dt / self.sim_dt))
    tick = rebases = 0
    next_step = last_head = report = time.monotonic()
    earliest = next_step
    print(f'T1 MuJoCo: {SIM_RATE:.2f}x physics, {1/period:.0f} steps per host second, Pico 50 Hz', flush=True)
    try:
        while self._running and (env.viewer is None or env.viewer.is_running()):
            now = time.monotonic()
            wake = max(next_step, earliest)
            if wake > now:
                time.sleep(wake - now)
                now = time.monotonic()
            # Recover short viewer stalls, never accumulate debt across a long pause.
            if now - next_step > 3 * period:
                next_step = now
                rebases += 1
            next_step += period
            earliest = now + 0.002
            env.sim_step()
            if self.redis_client is not None and now - last_head >= 0.1:
                pose = env.get_head_pose()
                self.redis_client.set('head_pos', pickle.dumps(pose[:3]))
                self.redis_client.set('head_quat', pickle.dumps(pose[3:]))
                last_head = now
            if tick % view_every == 0:
                env.update_viewer()
            if tick % reward_every == 0:
                env.update_reward()
            if tick % image_every == 0:
                env.update_render_caches()
            tick += 1
            if tick % 700 == 0:
                end = time.monotonic()
                print(f'T1 clock: {700*self.sim_dt/(end-report):.3f}x; long stalls={rebases}',flush=True)
                report, rebases = end, 0
    except KeyboardInterrupt:
        print('Simulator interrupted by user.')
    finally:
        self.close()

import copy
import threading
import numpy as np
import mujoco as mj
import mujoco.viewer

class Display:
    """The viewer owns its own model and data. Never wait on vsync in physics."""
    def __init__(self, model, data, **kwargs):
        self._src = (model, data)
        self._model = copy.copy(model)
        self._data = mj.MjData(self._model)
        self._kind = mj.mjtState.mjSTATE_INTEGRATION
        self._size = mj.mj_stateSize(model, self._kind)
        # Copy the actual neutral stance before the first visible frame.
        initial = np.empty(self._size)
        mj.mj_getState(model, data, initial, self._kind)
        mj.mj_setState(self._model, self._data, initial, self._kind)
        mj.mj_forward(self._model, self._data)
        self._viewer = mujoco.viewer.launch_passive(self._model, self._data, **kwargs)
        self.cam = self._viewer.cam
        self._pending = None
        self._ready = threading.Condition()
        self._stop = False
        self._worker = threading.Thread(target=self._display_loop, name='t1-viewer', daemon=True)
        self._worker.start()

    def sync(self):
        state = np.empty(self._size)
        mj.mj_getState(*self._src, state, self._kind)
        with self._ready:
            self._pending = state
            self._ready.notify()

    def _display_loop(self):
        while True:
            with self._ready:
                self._ready.wait_for(lambda: self._stop or self._pending is not None)
                if self._stop:
                    return
                state, self._pending = self._pending, None
            if not self._viewer.is_running():
                return
            mj.mj_setState(self._model, self._data, state, self._kind)
            mj.mj_forward(self._model, self._data)
            self._viewer.sync()

    def is_running(self):
        return self._worker.is_alive() and self._viewer.is_running()

    def close(self):
        if self._stop:
            return
        with self._ready:
            self._stop = True
            self._ready.notify()
        self._worker.join(timeout=1)
        self._viewer.close()

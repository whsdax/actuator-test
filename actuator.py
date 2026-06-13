#!/usr/bin/env python3
import sys
import threading
import time
import struct
import json
import socket
import numpy as np
from typing import List, Tuple, Callable
# from bode import *
from itertools import chain
import struct 

from ktest import *
from kcan import *
# from evaluator import *


motor = None

np.set_printoptions(linewidth=1000, precision=3)

class Actuator:
    def __init__(self, actuator_type = None) -> None:
        self.idx = 0
        self.driver_data: list[dict[str, int | float]] = [{} for _ in range(7)]
        self.current_data: list[dict[str, int | float]] = [{} for _ in range(7)]
        self.target_data: list[dict[str, int | float]] = [{} for _ in range(7)]
        self.data_list: list[dict] = [{} for _ in range(7)]

        self.b_record = True
        self.period = 0.002   
        self.stop = True

        self.actuator_type = actuator_type
        
        self.SetConfig(actuator_type)

        self.default_kd = 50
        self._last_err = 0

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

        bus.add_cbk(self.OnRecvPDO)

    def __del__(self):
        self.SetFTLoopControlCmd(0, 0.0, self.Get('default_kd', int), 0.0, 0.0)

        self.SetUpload(0)

        print("test stop!")
        try:
            bus.shutdown()
        except:
            pass
    
    def SetConfig(self, type: str):
        if type:
            print(f"config {type}")
            self.config = Config(type)

    def Init(self, enable = True):
        self.SetRecord(True)
        self.SetHeartbeat(0)
        self.EnableStandBy()
        self.SetControlLoop(2)
        if enable:
            self.Enable(1)  #
            self.EnablePVT() # default mode
        else:
            self.Enable(0)
        self.SetUpload(1)
        self.stop = False

    def Exit(self):
        self.SetRecord(False)
        self.Enable(0)
        self.stop = True

    def SetRecord(self, enabled = True):
        self.b_record = enabled

    def SetHeartbeat(self, enabled: int=0):
        T = 1000 if enabled == 1 else 0 # ms
        bus.sdo_write(0x1017, 0, T)

    def SetUpload(self, enabled: int=0):
        bus.sdo_write(0x1803, 0x05, 2 if enabled == 1 else 1000, 2)

    def EnableStandBy(self):
        bus.sdo_write(0x2011, 0x01, 0x2000)

    def SetPureCurrentLoopTest(self):
        bus.sdo_write(0x2020, 0x01, 0)

     # 0: position loop; 1: current loop; 2: thrust loop#
    def SetControlLoop(self, mode=2): 
        if mode == 0: 
            bus.sdo_write(0x2020, 0x00, 0)  #current
            bus.sdo_write(0x2011, 0x01, 0x4400)
        elif mode == 1: 
            self.SetPureCurrentLoopTest(1)
            bus.sdo_write(0x2020, 0x00, 0)
        elif mode == 2: 
            bus.sdo_write(0x2020, 0x00, 0x1)  
        else:
            print('[Actuator] Invalid control loop mode!')
            return

        time.sleep(0.1)

    def Enable(self, enabled=0):
        self.idx = 0
        if enabled == 0:  # disable the motor
            bus.sdo_write(0x2011, 0x01, 0x4F00)
            print('[Actuator] Actuator disabled!')
        else:  # enable the motor
            bus.sdo_write(0x2011, 0x01, 0x3500) # clear error
            time.sleep(1)
            bus.sdo_write(0x2011, 0x01, 0x4C00)
            bus.sdo_write(0x2020, 0x00, 0x0001)

            # for i in range(5):
            #     bus.sdo_write(0x2011, 0x01, 0x4000)  #open loop retry 5 times
            #     time.sleep(0.002)

            bus.sdo_write(0x2011, 0x01, 0x4000)

            # time.sleep(2)
            print('[Actuator] Actuator enabled!')
            self.EnablePVT(True)


    def EnablePVT(self, enabled = True):
        print(f"[Actuator] EnablePVT: {enabled}")
        if enabled:
            # enable the PVT mode
            bus.sdo_write(0x2011, 0x01, 0x4100)
            start = time.perf_counter()
            while time.perf_counter() - start < 3:
                self.SetPVTControlCmd(0x4100, 0.0, 0.0, 0, 0, self.default_kd)
                time.sleep(0.01)

    def OnRecvPDO(self, id: int = 0, msg: bytes = {}):
        if self.stop:
            return
        
        ts = time.perf_counter()
        UNPACK_FORMAT = '<HhhhHbbbbhhhhhhhbbH'
        FIELD_NAMES = [
            'status', 'pos', 'vel', 'ft', 'err',
            'ia', 'ib', 'ic', 'u_dc', 'i_dc', 'id', 'iq',
            'id_ref', 'iq_ref', 'is_limit', 'ft_ref',
            'max_mos_temp', 'max_motor_temp', 'index'
        ]
        pos = vel = iq = ft = drv_target_iq = 0.0
        err = status = -1
        idx = 0
        ia = ib = ic = id_ref = 0
        try:
            vals = struct.unpack(UNPACK_FORMAT, msg)
            drv = dict(zip(FIELD_NAMES, vals))
            self.driver_data[id].update(drv) 
            self.SetCurrent(drv['pos'], drv['vel'], drv['ft'], drv['iq'], drv['iq_ref'])
            pos = float(self.GetCurrent('pos'))
            vel = float(self.GetCurrent('vel'))
            iq = float(self.GetCurrent('iq'))
            ft = float(self.GetCurrent('ft'))
            drv_target_iq = float(self.GetCurrent('iq_ref'))
            status = int(drv['status'])
            err = int(drv['err'])
            if err != 0 and err != self._last_err:
                print(f"[Actuator] Joint {id} fault err=0x{err:04X}")
                self._last_err = err
            elif err == 0:
                self._last_err = 0
            idx = int(drv['index'])
            ia = int(drv['ia'])
            ib = int(drv['ib'])
            ic = int(drv['ic'])
            id_ref = int(drv['id_ref'])

        except Exception as e:
            if bus.debug:
                print(f"[Actuator] Failed to parse PDO for joint {id}: {e}")
            
        try:
            kp = int(self.GetTarget('kp'))
            kd = int(self.GetTarget('kd'))
            target_pos = float(self.GetTarget('pos'))
            target_vel = float(self.GetTarget('vel'))
            target_ft = float(self.GetTarget('ft'))
            target_iq = float(self.GetTarget('iq'))
            index = float(self.GetTarget('index'))
            resultant_ft = target_ft - kp * (pos - target_pos) - kd * (vel - target_vel)
        except Exception as e:
            kp = kd = 0
            target_pos = target_vel = target_ft = target_iq = resultant_ft = 0.0
            index = -1
            print(e)
        
        output_data = {
            f'joint_{id}': {
                'ts': ts,  
                'status': status,
                'pos': round(pos, 6), 
                'vel': round(vel, 6),
                'ftt': ft, #round(ft, 6),
                'iq': round(iq, 6),
                'iq_ref': round(drv_target_iq, 6),
                'kp': kp,
                'target_pos': round(target_pos, 6),
                'kd': kd,
                'target_vel': round(target_vel, 6),
                'target_ft': round(target_ft, 6),
                'resultant_ft': round(resultant_ft, 6),
                'target_iq': round(target_iq, 6),
                'err': err,
                'index': index,
                'idx': idx,
                'ia':round(ia,6),
                'ib':round(ib,6),
                'ic':round(ic,6),
                'id_ref':round(id_ref,6)
                # 'ft_ref': ft_ref
            }
        }

        json_data = json.dumps(output_data, separators=(',', ':')) + '\n'
        self.sock.sendto(json_data.encode('utf-8'), ('127.0.0.1', 9870))

    def Get(self, key, type: type = float):
        return self.config.Value(key, type)
    
    def GetCurrent(self, key: str) -> float:
        try:
            return self.current_data[bus.id()][key]
        except:
            return 0.0
        
    def SetCurrent(self, pos, vel, ft, iq, iq_ref):
        dat = self.current_data[bus.id()]
        dat['pos'] = float(pos * self.Get('coef_pos'))
        dat['vel'] = float(vel * self.Get('coef_vel'))
        dat['ft'] = float(ft * self.Get('coef_ft'))
        dat['iq'] = float(iq * self.Get('coef_iq'))
        dat['iq_ref'] = float(iq_ref * self.Get('coef_iq'))

    def GetTarget(self, key: str):
        try: 
            return self.target_data[bus.id()][key]
        except:
            if self.idx > 0 and (self.idx % 100) == 0:
                print(f"invalid {key}")
            return 0
        
    def SetTarget(self, idx, kp, pos, kd, vel, ft, iq = 0.0):
        dat = self.target_data[bus.id()]
        dat['kp'] = kp
        dat['kd'] = kd
        dat['pos'] = pos 
        dat['vel'] = vel 
        dat['ft'] = ft
        dat['iq'] = iq 
        dat['index'] = idx


    def SetPVTControlCmd(self, ctl: int, pos: float = 0, vel: float = 0, ft: float = 0, kp: int = 0, kd: int = 0):
        b_ctl = kai_bytes(ctl, 1.0)     
        b_kp  = kai_bytes(int(kp),  1/self.Get('coef_kp'), 2, False)
        b_pos = kai_bytes(float(pos), 1/self.Get('coef_pos'))  # (0.00001m, 0.001rad)
        b_kd  = kai_bytes(int(kd),  1/self.Get('coef_kd'), 2, signed=False)
        b_vel = kai_bytes(float(vel), 1/self.Get('coef_vel'))  # (0.0001m/s, 0.001rad/s)
        b_tau = kai_bytes(float(ft), 1/self.Get('coef_ft'))  # (N, 0.01Nm)
        b_idx = kai_bytes(self.idx, 1.0, 2, signed=False)


        #bus.pdo_write(bytes(b_ctl + b_pos + b_vel + b_tau + b_kp + b_kd + b_idx))
        bus.pdo_write(bytes(b_ctl + b_kp + b_pos + b_kd + b_vel + b_tau + b_idx))

        self.SetTarget(self.idx, kp, pos, kd, vel, ft)
        self.idx += 1

    def SetPosLoopControlCmd(self, pos, t = 0):
        self.SetPVTControlCmd(0x4400, pos)
        if t != 0:
            self.Wait(t)

    def SetCurrentLoopControlCmd(self, iq, t = 0, dt = 0):
        self.SetTarget(self.idx, 0, 0, 0, 0, 0, iq)
        # self.SetPVTControlCmd(0x4100, 0, 0, iq)
        bus.sdo_write(0x2037, 0x8, int(iq / self.Get('coef_iq')))
        if t > 0:
            self.Wait(t, dt)

    def SetFTLoopControlCmd(self, kp, pos, kd, vel = 0, tau = 0, t = 0, ctrl = 0x4100):
        self.SetPVTControlCmd(ctrl, pos, vel, tau, kp, kd)
        if t != 0:
            self.Wait(t) 

    def Wait(self, start, dt = 0):
        while time.perf_counter() - start < (self.period if dt == 0 else dt):
            time.sleep(0.0000000001)

    def RunConstantVelLow(self, start, end, kp, kd, T):
        def _ramp(a, b, n):                      # 统一斜坡
            for i in range(n + 1):
                t = time.perf_counter()
                self.SetFTLoopControlCmd(kp, LowPassFilter(a, b, i / n), kd, 0.0, 0.0, t)

        _ramp(self.id['pos'], start, int(2.0 / self.period))   # 过渡段
        _ramp(start, end, int(T / self.period))                # 匀速段
        self.SetFTLoopControlCmd(0, 0.0, self.Get('default_kd', int), 0.0, 0.0)  # 关闭

    def RunStepCurrent(self, max_iq, num_step, step_time, sleep_time):
        bus.sdo_write(0x1803, 0x5, 2, 1)
        bus.sdo_write(0x2020, 0x0, 0)
        bus.sdo_write(0x2011, 0x1, 0x2000)
        bus.sdo_write(0x2011, 0x1, 0x4000)
        self.SetUpload(1)

        step_height = max_iq / float(num_step)  #revised 

        for i in range(num_step + 1):
            iq= float(i) * step_height
            for sign in (1, -1):
                print(f"time.perf_counter(): {time.perf_counter()}")
                self.SetCurrentLoopControlCmd(sign * iq , time.perf_counter(), step_time)

                self.SetCurrentLoopControlCmd(0.0, time.perf_counter(), sleep_time)

        self.SetCurrentLoopControlCmd(0.0)

    
    def RunContiStepCurrent(self, max_iq, num_step , step_time, num_traj):
        bus.sdo_write(0x1803, 0x5, 2, 1)
        bus.sdo_write(0x2020, 0x0, 0)
        bus.sdo_write(0x2011, 0x1, 0x2000)
        bus.sdo_write(0x2011, 0x1, 0x4000)
        self.SetUpload(1)

        step = max_iq / float(num_step)
        current = float(0.0)  # (A)

        for i in range(4):
            for _ in range(num_step):
                if i == 0 or i == 3:
                    current += step  # (A)
                elif i == 1 or i == 2:
                    current -= step  # (A)
                self.SetCurrentLoopControlCmd(current, time.perf_counter(), step_time)

        self.SetCurrentLoopControlCmd(0.0)

    
    def RunSinCurrent(self, start_iq, end_iq, freq, num_traj):
        dt = self.period
        amp = (end_iq - start_iq) / 2.0
        offset = 0.0  # (A)
        T = 1.0 / float(freq)
        count = int(num_traj * T / dt)
        x = np.linspace(0, count, (count + 1)) * dt
        y = amp * np.sin((2.0 * np.pi / T) * x) + offset

        for i in range(count + 1):
            self.SetCurrentLoopControlCmd(y[i], time.perf_counter(), dt)
        self.SetCurrentLoopControlCmd(0.0)

    # --------------- 公共底层 ---------------
    def _send_tau_and_wait(self, tau, dt = 0):
        hold = self.period if dt == 0 else dt
        t_end = time.perf_counter() + hold
        kd = self.Get('default_kd', int)
        while time.perf_counter() < t_end:
            t = time.perf_counter()
            self.SetFTLoopControlCmd(0, 0.0, kd, 0.0, tau)
            self.Wait(t, self.period)

    def _pulse(self, thrust, base, t_on, t_off):
        """正负或单程脉冲：先发 thrust 持续 t_on，再发 base 持续 t_off"""
        for cmd, dt in ((thrust, t_on), (base, t_off)):
            self._send_tau_and_wait(cmd, dt)

    def _ramp(self, dx, n_step, dt, sign=1, base=0.0):
        """阶梯斜坡：0→n_step*dx*sign，每步 dt"""
        for i in range(int(n_step) + 1):
            self._send_tau_and_wait(base + sign * i * dx, dt)

    # --------------- 4 条高层轨迹 ---------------
    def RunStepFT(self, init, max_ft, n_step, t_on, t_off):
        step = max_ft / n_step
        for i in range(n_step + 1):
            for s in (1, -1):  # 正→负
                self._pulse(i * step * s, init, t_on, t_off)
        self._send_tau_and_wait(0.0)

    def RunContiStepFT(self, max_ft, n, dt, *_):
        # 0→max 上升 → max→0 下降 → 0→-max → -max→0
        self._ramp(max_ft / n, n, dt, sign=1,  base=0.0)   # 0→max
        self._ramp(max_ft / n, n, dt, sign=-1, base=max_ft)  # max→0
        self._ramp(max_ft / n, n, dt, sign=-1, base=0.0)   # 0→-max
        self._ramp(max_ft / n, n, dt, sign=1,  base=-max_ft)  # -max→0
        self._send_tau_and_wait(0.0)

    def RunSinFT(self, start, end, offset, freq, num_traj=1):
        amp, T = (end - start) / 2.0, 1.0 / freq
        dt = self.period
        for i in range(int(num_traj * T / dt)):
            self._send_tau_and_wait(amp * np.sin(2 * np.pi * freq * i * dt) + offset, dt)
        self._send_tau_and_wait(0.0)

    def RunSweepFT(self, start, end, offset, f0, f1, T_sweep, *_):
        dt = self.period
        N = int(T_sweep / dt)
        amp = (end - start) / 2.0
        for i in range(N):
            s = i / N  # 0→1 线性扫频
            freq = f0 + s * (f1 - f0)
            ft = amp * np.sin(2 * np.pi * freq * i * dt) + offset
            self._send_tau_and_wait(ft, dt)
        self._send_tau_and_wait(0.0)

    # PVT
    def RunDampingHigh(self, kd_high, kp, kd, target_vel):
        while True:
            t = time.perf_counter()
            target_ft = -kd_high * (self.GetCurrent('vel')  - target_vel)
            self.SetFTLoopControlCmd(kp, self.GetCurrent('pos'), kd, target_vel, target_ft, t)
    
    def RunSmoothSetPoint_LowPD(self, kp, target_pos, kd):
        init_pos = self.GetCurrent('pos') 
        print(f"start move from {init_pos} to {target_pos}")
        count = int(2.0 / self.period)
        for i in range(count + 1):
            t = time.perf_counter()
            pos = LowPassFilter(init_pos, target_pos, float(i / count)) 
            self.SetFTLoopControlCmd(kp, pos, kd, 0.0, 0.0, t)



        while True:
            t = time.perf_counter()
            #pos = self.GetCurrent('pos')
            self.SetFTLoopControlCmd(kp, target_pos, kd, 0.0, 0.0, t)
            print(self.GetCurrent('pos'))
            if abs(self.GetCurrent('pos') - target_pos) < 0.1:  #lly revised
                break 
    
    def RunSmoothSetPoint_HighPD(self, kp_high, kd_high, kp, target_pos, kd):  
        init_pos = self.GetCurrent('pos')
        count = int(2.0 / self.period)

        def _set_command(dst):
            t = time.perf_counter()
            current_pos = self.GetCurrent('pos')
            current_vel = self.GetCurrent('vel') 
            target_ft = -kp_high * (current_pos - dst) - kd_high * (current_vel - 0.0) 
            self.SetFTLoopControlCmd(kp, current_pos, kd, 0.0, target_ft, t)
            
        for i in range(count + 1):
            _set_command(LowPassFilter(init_pos, target_pos, float(i / count)))

        while True:
            _set_command(target_pos)
    
    def RunStepResponse_LowPD(self, recovery_pos, kp, target_pos, kd):
        self.RunSmoothSetPoint_LowPD(kp, recovery_pos, kd)
        print("finished recovery")
        time.sleep(2.0)
        while True:
            t = time.perf_counter()
            self.SetFTLoopControlCmd(kp, target_pos, kd, 0.0, 0.0, t)
            if abs(self.GetCurrent('pos') - target_pos) < 0.01:  #lly revised
                break

        print(f"Stepped to {target_pos}")
        time.sleep(3.0)


        self.SetFTLoopControlCmd(0, 0.0, self.Get('default_kd'), 0.0, 0.0)
        print("Returned to free mode")

    def RunStepResponsePos_HPLD(self, recovery_pos, kp_high, target_pos, kd):
        dt = self.period
        init_pos = self.GetCurrent('pos')

        seg = chain(
            # 斜坡段 0→2 s
            ((LowPassFilter(init_pos, recovery_pos, i/(2.0/dt)), 2.0) for i in range(int(2.0/dt)+1)),
            # 稳态段 2→4 s
            ((recovery_pos, 2.0),),
            # 稳态段 4→7 s
            ((target_pos, 3.0),)
        )

        for tgt, duration in seg:
            end = time.perf_counter() + duration
            while time.perf_counter() < end:
                t   = time.perf_counter()
                pos = self.GetCurrent('pos')
                ft  = -kp_high * (pos - tgt)
                self.SetFTLoopControlCmd(0, tgt, kd, 0.0, ft, t)

        self.RunFreeOrFixed(1, self.Get('default_kd', int))

    
    def RunStepResponsePosHigh(self, recovery_pos, kp_high, kd_high, kp, target_pos, kd):
        """
        阶跃响应三段式：
            1. 0-2 s  从 init→recovery，低通滤波过渡
            2. 2-4 s  保持 recovery
            3. 4-7 s  从 recovery→target，低通滤波过渡
        """
        init_pos = self.GetCurrent('pos')
        dt = self.period
        # ---- 1. 准备阶段配置： (时长, 目标位置, 是否用滤波) ----
        stages: List[Tuple[float, Tuple[float, ...], bool]] = [
            (2.0, recovery_pos, True),   # 阶段 1
            (2.0, recovery_pos, False),  # 阶段 2
            (3.0, target_pos,   True),   # 阶段 3
        ]
        # ---- 2. 通用“采样-计算-下发”闭包 ----
        def send_once(dst_pos: Tuple[float, ...]) -> None:
            t = time.perf_counter()
            cur_pos = self.GetCurrent('pos')
            cur_vel = self.GetCurrent('vel')
            target_ft = -kp_high * (cur_pos - dst_pos) - kd_high * cur_vel
            self.SetFTLoopControlCmd(kp, cur_pos, kd, 0.0, target_ft, t)
        # ---- 3. 一个循环跑完所有阶段 ----
        for duration, dst_pos, use_filter in stages:
            steps = int(duration / dt) + 1
            for i in range(steps):
                pos = (LowPassFilter(init_pos, dst_pos, i / steps)
                            if use_filter else dst_pos)
                send_once(pos)

        self.SetFTLoopControlCmd(0, 0.0, self.Get('default_kd'), 0.0, 0.0)

    # ------------------------------------------------------------------
    # 通用“定时下发”循环
    # ------------------------------------------------------------------
    def _run_traj_loop(self,
                    steps: int,
                    calc: Callable[[int], Tuple[float, float, float]],
                    kp: int,
                    kd: int) -> None:
        """calc 返回 (pos, vel, tau) 三元组"""
        for i in range(steps + 1):
            t = time.perf_counter()
            pos, vel, ft = calc(i)
            self.SetFTLoopControlCmd(kp, pos, kd, vel, ft, t)
            # self.SetFTLoopControlCmd(kp, pos, kd, 2, 2, t)

    # ------------------------------------------------------------------
    # 轨迹计算回调
    # ------------------------------------------------------------------
    @staticmethod
    def _make_cos(start_pos: Tuple[float, ...],
                    end_pos: Tuple[float, ...],
                    freq: float,
                    dt: float,
                    num_traj: float) -> Tuple[int, Callable[[int], float]]:
        """返回 (总步数, 位置查询函数)"""
        amp = (end_pos - start_pos) / 2.0
        offset = start_pos + amp
        T = 1.0 / freq
        steps = int(num_traj * T / dt)
        x = np.linspace(0, steps, steps + 1) * dt
        y = amp * np.cos(2 * np.pi / T * x) + offset
        return steps, lambda i: y[i]

    def RunCosPosLow(self, start_pos: float, end_pos: float, kp: int, kd: int, freq: int, num_traj: int):
        """纯位置开环 + 低通滤波过渡"""
        init_pos = float(self.GetCurrent('pos'))
        dt = self.period
        # ---- 1. ramp 阶段 ----

        ramp_steps = int(2.0 / dt)
        ramp_calc = lambda i: (LowPassFilter(init_pos, end_pos, i / ramp_steps), 0.0, 0.0)
        self._run_traj_loop(ramp_steps, ramp_calc, kp, kd)
        # ---- 2. cos 轨迹阶段 ----
        steps, pos_fn = self._make_cos(start_pos, end_pos, freq, dt, num_traj)
        cos_calc = lambda i: (pos_fn(i), 0, 0)
        self._run_traj_loop(steps, cos_calc, kp, kd)
        # ---- 3. 安全收尾 ----
        self.SetFTLoopControlCmd(0, 0.0, self.Get('default_kd', int), 0.0, 0.0)


    def RunCosPosHybrid(self, start_pos: float, end_pos: float, kp_high: int, kd_high: int, kp: int, kd: int, freq: float, num_traj: float):
        """高增益闭环力矩跟踪"""
        print(f"RunCosPosHybrid from {start_pos} to {end_pos} at {freq}Hz for {num_traj} cycles")
        init_pos = self.GetCurrent('pos')
        
        dt = self.period
        # ---- 1. ramp 阶段 ----
        ramp_steps = int(2.0 / dt)
        print("after ramp_steps")
        def ramp_calc(i):
            target_pos = float(LowPassFilter(init_pos, end_pos, i / ramp_steps))
            try:
                tau = 0.0-float(kp_high) * (float(self.GetCurrent('pos')) - target_pos) - float(kd_high) * float(self.GetCurrent('vel'))
            except Exception as e:
                tau = 0.0

            # print(f"target_pos={target_pos},CurrentPos={self.GetCurrent('pos')},DeltaPos={target_pos-self.GetCurrent('pos')},target_torq={tau}")  #test point

            return target_pos, 0.0, tau
        self._run_traj_loop(ramp_steps, ramp_calc, kp, kd)
        # ---- 2. cos 轨迹阶段 ----
        steps, pos_fn = self._make_cos(start_pos, end_pos, freq, dt, num_traj)
        def cos_calc(i):
            target_pos = pos_fn(i)
            cur_pos = self.GetCurrent('pos')
            cur_vel = self.GetCurrent('vel')
            ft = -float(kp_high) * (cur_pos - target_pos) - float(kd_high) * cur_vel #kd??

            #print(f"target_pos: {target_pos}, cur_pos: {cur_pos}, cur_vel: {cur_vel}, ft: {ft}")
            # print(f"target_pos={target_pos},CurrentPos={self.GetCurrent('pos')},DeltaPos={target_pos-self.GetCurrent('pos')},target_torq={ft}")  #test point
            return target_pos, 0.0, ft
        self._run_traj_loop(steps, cos_calc, kp, kd)  # kp = 0
        # ---- 3. 安全收尾 ----
        self.SetFTLoopControlCmd(0, 0.0, self.Get('default_kd', int), 0.0, 0.0)
    
    def RunFreeOrFixed(self, win = -1, kd = 0, flag = True):
        if flag:
            self.Init(kd == 0)   # revised
        else:
            self.Init(kd != 0)

        start = time.perf_counter()
        while win < 0 or time.perf_counter() - start < win:
            self.SetFTLoopControlCmd(0, 0.0, kd, 0.0, 0.0, time.perf_counter())

    def _RunLowPDTracking(self, kp, kd, hz):
        self.Init()

        start_pos = self.Get(f'cos_{hz}_start') 
        end_pos = self.Get(f'cos_{hz}_end') 
        num_traj = self.Get('cos_num', int)
        self.RunCosPosLow(start_pos, end_pos, kp, kd, 1, num_traj)

        self.Exit()

        # self.DataPostProcess(f'low_pd_traj_{hz}', PlotPVT)
        # EvaluatePos(self.config)(self.data_list, start_pos, end_pos)

    def DataPostProcess(self, path: str, Draw: Callable):
        # Save(path, self.data_list)
        Draw(path, self.data_list)


@kai_testcase(name='disable', info='下使能')
def Testcase_DisabledActuator():
    motor.Init(False)

    while True:
        motor.SetFTLoopControlCmd(0, 0.0, 0, 0.0, 0.0, time.perf_counter(), 0x2000)

@kai_testcase(name='demo_test', info='协议demo')
def Testcase_Demo():
    motor.Init(False)

    while True:
        t = time.perf_counter()
        ft = float(20.0)
        kp = int(40)
        pos = float(0.2) 
        kd = int(20)
        vel = float(0.2) 
        motor.SetFTLoopControlCmd(kp, pos, kd, vel, ft, t)

@kai_testcase(name='passive', info='纯阻尼状态')
def Testcase_PassiveActuator():
    motor.Init(False)
    while True:
        motor.RunFreeOrFixed(time.perf_counter(), motor.Get('default_kd', int))

@kai_testcase(name='goto', info='位置环移动到指定位置(m)')
def Testcase_PosControl():
    motor.Init(False)

    while True:
        cmd_list = kai_inputs('target_position(Unit is m!!!): ')
        cmd_len = len(cmd_list)

        enabled = False
        if cmd_len == 1:
            if not enabled:
                init_pos = motor.GetCurrent('pos')
                print(f"the current pos is {motor.GetCurrent('pos')}")
                motor.Enable(1)
                enabled = True
                # motor.SetFTLoopControlCmd(0, init_pos, 50)
                # print(f"Motor moved to initial position {init_pos}!")
            motor.SetControlLoop(0)

            target_pos = float(cmd_list[0]) 
            init_pos = motor.GetCurrent('pos')
            count = int(2.0 / motor.period)
            for i in range(count + 1):
                t = time.perf_counter()
                pos = LowPassFilter(init_pos, target_pos, float(i / count))
                if i%50==0: 
                    print(f"Moving to target position: {pos}")
                motor.SetPosLoopControlCmd(pos, t)
        else:
            kai_error('Wrong input format!')

        if kai_continue() is False:
            break

@kai_testcase(name='encoder', info='编码器零位/位置/速度方向')
def Testcase_EncoderPosVelDirection():
    motor.Enable(1)
    motor.RunFreeOrFixed()

@kai_testcase(name='sensor', info='力传感器零位/方向')
def Testcase_FTSensorZeroing():
    motor.Enable(1)
    motor.RunFreeOrFixed()

@kai_testcase(name='max_travel', info='最大行程')
def Testcase_MaxTravel():
    motor.Enable(1)
    while True:
        motor.SetFTLoopControlCmd(0, 0.0, motor.Get('default_kd', int), 0.0, 0.0, time.perf_counter())

        if kai_continue() is False:
            break

@kai_testcase(name='disabled_static_noise', info='静态噪声（上电不使能）')
def Testcase_DisabledStaticNoise(duration):
    motor.Init(False)

    ts = time.perf_counter()
    while time.perf_counter() - ts <= duration:
        motor.SetFTLoopControlCmd(0, 0.0, 0, 0.0, 0.0, time.perf_counter(), 0x2000)
    # motor.DataPostProcess('disabled_static_noise', PlotFeedback)
    # NoiseEvaluator(motor.config)(motor.data_list, motor.actuator_type, 'disabled_static')

@kai_testcase(name='enabled_static_noise', info='静态噪声（上电使能）')
def Testcase_EnabledStaticNoise(duration):
    motor.Enable(1)
    motor.RunFreeOrFixed(duration, motor.Get('default_kd', int))
    # motor.DataPostProcess('enabled_static_noise', PlotFeedback)
    # NoiseEvaluator(motor.config)(motor.data_list, motor.actuator_type, 'enabled_static')

@kai_testcase(name='disabled_dynamic_noise', info='动态噪声（上电不使能）')
def Testcase_DisabledDynamicNoise(duration):
    motor.Enable(1)
    motor.RunFreeOrFixed(duration)
    # motor.DataPostProcess('disabled_dynamic_noise', PlotFeedback)
    # NoiseEvaluator(motor.config)(motor.data_list, motor.actuator_type, 'disabled_dynamic')

@kai_testcase(name='enabled_dynamic_noise', info='动态噪声（上电使能）')
def Testcase_EnabledDynamicNoise():
    motor.Enable(1)
    cmd_list = kai_inputs('kd_low')
    if len(cmd_list) != 1:
        return kai_error('Wrong input format!')
    
    motor.RunFreeOrFixed(-1, int(cmd_list[0]))

@kai_testcase(name='repeatability', info='重复定位精度')
def Testcase_Repeatability(kp_low, kd_low):
    motor.Init(False)

    while True:
        cmd_list = kai_inputs('target_position')
        cmd_len = len(cmd_list)

        enabled = False
        if cmd_len == 1:
            if not enabled:
                motor.Enable(1)
                enabled = True

            target_pos = max(motor.Get('target_pos_lb'), float(cmd_list[0]))
            target_pos = min(motor.Get('target_pos_ub'), target_pos)
            motor.RunSmoothSetPoint_LowPD(kp_low, target_pos, kd_low)
        else:
            kai_error('invalid input!')

        if kai_continue() is False:
            break

@kai_testcase(name='FI_step', info='F-I_电流阶跃')
def Testcase_FIStepResp():
    motor.Enable(1)
    max_iq = motor.Get('current_step_max')  # (A)
    print(f"max_iq: {max_iq}")
    num_step = motor.Get('current_step_iter', int)
    print(f"num_step: {num_step}")
    step_time = motor.Get('current_step_time')  # (s)
    print(f"step_time: {step_time}")
    sleep_time = motor.Get('current_step_duration')  # (s)
    print(f"sleep_time: {sleep_time}")
    motor.RunStepCurrent(max_iq, num_step, step_time, sleep_time)
    # motor.DataPostProcess('FI_TI_step', PlotFI)

@kai_testcase(name='FI_conti_step', info='F-I_电流台阶')
def Testcase_FIContiStepResp():
    motor.Enable(1)
    max_iq = motor.Get('current_conti_step_max')  # (A)
    num_step_per_direction = motor.Get('current_conti_step_iter', int)
    step_time = motor.Get('current_conti_step_time')  # (s)
    num_traj = motor.Get('current_conti_step_trajs', int)
    motor.RunContiStepCurrent(max_iq, num_step_per_direction, step_time, num_traj)
    # motor.DataPostProcess('FI_conti_step', PlotFI)

@kai_testcase(name='FI_traj_tracking', info='F-I_电流轨迹跟随')
def Testcase_FITICurrentTracking():
    motor.Enable(1)
    start_iq = motor.Get('current_sin_start')  # (A)
    end_iq = motor.Get('current_sin_end')  # (A)
    freq = motor.Get('current_sin_freq')  # (Hz)
    num_traj = motor.Get('current_sin_num', int)
    motor.RunSinCurrent(start_iq, end_iq, freq, num_traj)
    # motor.DataPostProcess('FI_traj_tracking', PlotFI)

@kai_testcase(name='ft_step', info='力阶跃')
def Testcase_ForceStepResp():
    motor.Enable(1)
    motor.RunStepFT(
        motor.Get('ft_step_init'),
        motor.Get('ft_step_max'),
        motor.Get('ft_step_num', int),
        motor.Get('ft_step_time'),
        motor.Get('ft_step_duration'),
    )
    # motor.DataPostProcess('force_step', PlotFI)

@kai_testcase(name='ft_conti_step', info='力台阶')
def Testcase_ForceContiStepResp():
    motor.Enable(1)
    motor.RunContiStepFT(
        motor.Get('ft_conti_step_max'),
        motor.Get('ft_conti_step_iter'),
        motor.Get('ft_conti_step_time'),
        motor.Get('ft_conti_step_trajs'),
        # 100,
        # 5,
        # 5,
        # 1
    )
    # motor.DataPostProcess('ft_conti_step', PlotForceBandwidth)

@kai_testcase(
    name='ft_bandwidth_ft_positive_sweep', info='力正向扫频'
)
def Testcase_TrackingForceTorquePositiveSweep():
    motor.Enable(1)
    print("1 Testcase_TrackingForceTorquePositiveSweep")
    motor.RunSweepFT(
        motor.Get('ft_positive_sweep_start'),
        motor.Get('ft_positive_sweep_end'),
        motor.Get('ft_positive_sweep_offset'),
        motor.Get('ft_sweep_start_freq'),
        motor.Get('ft_sweep_end_freq'),
        motor.Get('ft_sweep_duration'),
        motor.Get('ft_sweep_traj_num', int),
    )
    print("2 Testcase_TrackingForceTorquePositiveSweep")
    # motor.DataPostProcess('ft_bandwidth_positive_sweep', PlotForceBandwidth)

    # PlotBode(file_path)

    # PlotForceBandwidth(file_name, self.data_list)


@kai_testcase(name='ft_bandwidth_negative_sweep', info='力负向扫频')
def Testcase_TrackingForceTorqueNegativeSweep():
    motor.Enable(1)
    motor.RunSweepFT(
        motor.Get('ft_negative_sweep_start'),
        motor.Get('ft_negative_sweep_end'),
        motor.Get('ft_negative_sweep_offset'),
        motor.Get('ft_sweep_start_freq'),
        motor.Get('ft_sweep_end_freq'),
        motor.Get('ft_sweep_duration'),
        motor.Get('ft_sweep_traj_num', int),
    )
    # motor.DataPostProcess('ft_bandwidth_ft_negative_sweep', PlotForceBandwidth)

@kai_testcase(name='ft_bandwidth_full_sweep', info='力全向扫频')
def Testcase_TrackingForceTorqueFullSweep(motor):
    motor.Enable(1)
    motor.RunSweepFT(
        motor.Get('ft_full_sweep_start'),
        motor.Get('ft_full_sweep_end'),
        motor.Get('ft_full_sweep_offset'),
        motor.Get('ft_sweep_start_freq'),
        motor.Get('ft_sweep_end_freq'),
        motor.Get('ft_sweep_duration'),
        motor.Get('ft_sweep_traj_num', int),
    )
    # motor.DataPostProcess('ft_bandwidth_full_sweep', PlotForceBandwidth)

@kai_testcase(name='zero_force_torque', info='零力模式')
def Testcase_ZeroForceTorque():
    motor.Enable(1)
    motor.RunFreeOrFixed()

@kai_testcase(name='max_low_d', info='最大底层D')
def Testcase_MaxLowD():
    motor.Enable(1)

    while True:               
        enabled = False
        cmd_list = kai_inputs('kd_low')
        cmd_len = len(cmd_list)
        if cmd_len == 1:
            if not enabled:
                motor.Enable(1)
                enabled = True

            kd = int(cmd_list[0])
            motor.default_kd = kd
            motor.RunFreeOrFixed(-1, kd, flag=False)
        else:
            kai_error('Wrong input format!')

        if kai_continue() is False:
            break


@kai_testcase(name='max_low_pd', info='最大底层PD')
def Testcase_MaxLowPD():
    motor.Enable(1)

    while True:
        enabled = False
        cmd_list = kai_inputs('kp_low | kd_low')
        cmd_len = len(cmd_list)
        if cmd_len == 2:
            if not enabled:
                motor.Enable(1)
                motor.EnablePVT()
                enabled = True

            kp = int(cmd_list[0])
            target_pos = motor.Get('target_pos_pd') 
            kd = int(cmd_list[1])
            motor.RunSmoothSetPoint_LowPD(kp, target_pos, kd)
        else:
            kai_error('Wrong input format!')

        if kai_continue() is False:
            break

@kai_testcase(name='low_pd_step', info='底层PD_位置阶跃')
def Testcase_LowPDStepResp(kp_low, kd_low):
    motor.Enable(1)
    motor.RunStepResponse_LowPD(motor.Get('init_pos'), kp_low, motor.Get('target_pos_step') , kd_low)

    # motor.DataPostProcess('low_pd_step', PlotPVT)
    # EvaluateStepResponsePos(motor.config).eval(motor.data_list, init_pos, target_pos)

@kai_testcase(name='cos_1hz_low_pd', info='底层PD_轨迹跟随（1Hz）')
def Testcase_LowPDTracking1Hz(kp, kd):
    motor.Enable(1)
    motor._RunLowPDTracking(kp, kd, '1hz')

@kai_testcase(name='cos_2hz_low_pd', info='底层PD_轨迹跟随_2Hz')
def Testcase_LowPDTracking2Hz(kp, kd):
    motor.Enable(1)
    motor._RunLowPDTracking(kp, kd, '2hz')

@kai_testcase(name='max_high_p_low_d', info='最大上P下D')
def Testcase_MaxHighPLowD():
    motor.Init(False)

    target_pos = motor.Get('target_pos_pd') 

    while True:
        cmd_list = kai_inputs('kp_high | kd_low')
        cmd_len = len(cmd_list)

        enabled = False
        if cmd_len == 2:
            if not enabled:
                motor.Enable(1)
                enabled = True

            kp_high = float(cmd_list[0])
            kd_low = int(cmd_list[1])
            motor.RunSmoothSetPoint_HighPD(kp_high=kp_high, target_pos=target_pos, kd_low=kd_low) #revised?
        else:
            kai_error('Wrong input format!')

        if kai_continue() is False:
            break

@kai_testcase(name='high_p_low_d_step', info='上P下D_位置阶跃')
def Testcase_HighPLowDStepResp(kp_high, kd_low):
    motor.Enable(1)
    # init_pos = motor.Get('init_pos') 
    target_pos = motor.Get('target_pos_step') 
    motor.RunStepResponsePos_HPLD(motor.Get('init_pos'), kp_high, target_pos, kd_low)
    # motor.DataPostProcess('high_p_low_d_step', PlotPVT)
    # EvaluateStepResponsePos(motor.config)(motor.data_list, init_pos, target_pos)

@kai_testcase(name='high_p_low_d_traj_1hz', info='上P下D_轨迹跟随_1Hz')
def Testcase_HighPLowDTracking1Hz(kp_high, kd_low):
    motor.Enable(1)
    start_pos = motor.Get('cos_1hz_start') 
    print(f'start_pos: {start_pos}')
    end_pos = motor.Get('cos_1hz_end') 
    print(f'end_pos: {end_pos}')
    num_traj = motor.Get('cos_num', int)
    print(f'num_traj: {num_traj}')
    motor.RunCosPosHybrid(start_pos=start_pos, end_pos=end_pos, kp_high=kp_high, kd_high=0, kp=0, kd=kd_low, freq=1, num_traj=num_traj)
    print("Finished RunCosPosHybrid")
    # motor.DataPostProcess('high_p_low_d_traj_1hz', PlotPVT)
    # EvaluatePos(motor.config)(motor.data_list, start_pos, end_pos)



@kai_testcase(name='repeat_traj_1hz', info='重复1Hz轨迹n次')
def Testcase_repeat1HzTraj_SimpleFix():
    n=100
    for i in range(n):
        print(f"=== Cycle {i+1}/{n} ===")
        Testcase_HighPLowDTracking1Hz(kp_high=400, kd_low=30)            
        print("Disabling motor...")
        motor.Enable(0)
        time.sleep(1.0) 
    print("All cycles done.")
    motor.Enable(0) 
      

#add 0.5Hz
@kai_testcase(name='high_p_low_d_traj_0.5hz', info='上P下D_轨迹跟随_0.5Hz')
def Testcase_HighPLowDTracking05Hz(kp_high, kd_low):
    motor.Enable(1)
    start_pos = motor.Get('cos_1hz_start') 
    print(f'start_pos: {start_pos}')
    end_pos = motor.Get('cos_1hz_end') 
    print(f'end_pos: {end_pos}')
    num_traj = motor.Get('cos_num', int)
    print(f'num_traj: {num_traj}')
    motor.RunCosPosHybrid(start_pos, end_pos, kp_high, 0.0, 0, kd_low, 0.5, num_traj)
    print("Finished RunCosPosHybrid")
    # motor.DataPostProcess('high_p_low_d_traj_1hz', PlotPVT)
    # EvaluatePos(motor.config)(motor.data_list, start_pos, end_pos)
#add 0.5Hz end


@kai_testcase(name='high_p_low_d_traj_1.5hz', info='上P下D_轨迹跟随_1.5Hz')
def Testcase_HighPLowDTracking05Hz(kp_high, kd_low):
    motor.Enable(1)
    start_pos = motor.Get('cos_1hz_start') 
    print(f'start_pos: {start_pos}')
    end_pos = motor.Get('cos_1hz_end') 
    print(f'end_pos: {end_pos}')
    num_traj = motor.Get('cos_num', int)
    print(f'num_traj: {num_traj}')
    motor.RunCosPosHybrid(start_pos, end_pos, kp_high, 0.0, 0, kd_low, 1.5, num_traj)
    print("Finished RunCosPosHybrid")
    # motor.DataPostProcess('high_p_low_d_traj_1hz', PlotPVT)
    # EvaluatePos(motor.config)(motor.data_list, start_pos, end_pos)
#add 0.5Hz end


@kai_testcase(name='high_p_low_d_traj_2hz', info='上P下D_轨迹跟随_2Hz')
def Testcase_HighPLowDTracking2Hz(kp_high, kd_low):
    motor.Enable(1)
    start_pos = motor.Get('cos_2hz_start') 
    end_pos = motor.Get('cos_2hz_end') 
    num_traj = motor.Get('cos_num', int)
    motor.RunCosPosHybrid(start_pos, end_pos, kp_high, 0, 0, kd_low, 2, num_traj)
    # motor.DataPostProcess('high_p_low_d_traj_tracking_2hz', PlotPVT)
    # EvaluatePos(motor.config)(motor.data_list, start_pos, end_pos)

@kai_testcase(name='max_high_d', info='最大上层D')
def Testcase_MaxHighD():
    motor.Enable(0)

    while True:
        cmd_list = kai_inputs('kd_high')
        cmd_len = len(cmd_list)

        enabled = False
        if cmd_len == 1:
            if not enabled:
                motor.Enable(1)
                enabled = True

            kd_high = float(cmd_list[0])
            motor.RunDampingHigh(kd_high, 0, 0, 0.0)
        else:
            kai_error('Wrong input format!')

        if kai_continue() is False:
            break

@kai_testcase(name='max_high_pd', info='最大上层PD')
def Testcase_MaxHighPD():
    motor.Enable(0)

    while True:
        cmd_list = kai_inputs('kp_high | kd_high')
        cmd_len = len(cmd_list)

        enabled = False
        if cmd_len == 2:
            if not enabled:
                motor.Enable(1)
                enabled = True

            kp_high = float(cmd_list[0])
            kd_high = float(cmd_list[1])
            target_pos = motor.Get('target_pos_pd') 
            motor.RunSmoothSetPoint_HighPD(kp_high, kd_high, 0, target_pos, 0)
        else:
            kai_error('Wrong input format!')

        if kai_continue() is False:
            break


@kai_testcase(name='high_pd_step', info='上层PD_位置阶跃')
def Testcase_HighPDStepResp(kp_high, kd_high):
    motor.Enable(1)
    recovery_pos = motor.Get('init_pos') 
    kp_high = float(kp_high)
    kd_high = float(kd_high)
    target_pos = motor.Get('target_pos_step') 
    motor.RunStepResponsePosHigh(recovery_pos, kp_high, kd_high, 0, target_pos, 0)
    # motor.DataPostProcess('high_pd_step', PlotPVT)
    # EvaluateStepResponsePos(motor.config)(motor.data_list, recovery_pos, target_pos)

@kai_testcase(name='high_pd_traj_1hz', info='上层PD_轨迹跟随（1Hz）')
def Testcase_HighPDTracking1Hz(kp_high, kd_high):
    motor.Enable(1)
    start_pos = motor.Get('cos_1hz_start') 
    end_pos = motor.Get('cos_1hz_end') 
    freq = motor.Get('freq_pos_cos_1hz')  # (Hz)
    num_traj = motor.Get('cos_num', int)
    motor.RunCosPosHybrid(start_pos, end_pos, kp_high, kd_high, 0, 0, freq, num_traj)
    # motor.DataPostProcess('high_pd_traj_1hz', PlotPVT)
    # EvaluatePos(motor.config)(motor.data_list, start_pos, end_pos)

@kai_testcase(name='high_pd_traj_tracking_2hz', info='上层PD_轨迹跟随_2Hz')
def Testcase_HighPDTracking2Hz(kp_high, kd_high):
    motor.Enable(1)
    start_pos = motor.Get('cos_2hz_start') 
    end_pos = motor.Get('cos_2hz_end') 
    num_traj = motor.Get('cos_num', int)
    motor.RunCosPosHybrid(start_pos, end_pos, kp_high, kd_high, 0, 0, 2, num_traj)
    # motor.DataPostProcess('high_pd_traj_tracking_2hz', PlotPVT)
    # EvaluatePos(motor.config)(motor.data_list, start_pos, end_pos)

@kai_testcase(name='temp_rise_const', info='力控温升_持续')
def Testcase_TempRiseConstantForceTorque():
    motor.Enable(1)
    while True:
        tau = motor.Get('ft_temp_rise_const')
        motor.SetFTLoopControlCmd(0, 0.0, 0, 0.0, tau)

        if kai_continue() is False:
            break

@kai_testcase(name='temp_rise_periodic', info='力控温升_周期')
def Testcase_TempRisePeriodicForceTorque():
    motor.Enable(1)
    motor.RunSinFT(
        motor.Get('ft_temp_rise_start'),
        motor.Get('ft_temp_rise_end'),
        motor.Get('ft_temp_rise_offset'),
        motor.Get('ft_temp_rise_freq'),
    )


@kai_testcase(name='aging', info='老化')
def Testcase_Aging(kp_low, kd_low, aging_time):
    motor.SetRecord(0)
    motor.Enable(1)

    start_pos = motor.Get('cos_1hz_start') 
    end_pos = motor.Get('cos_1hz_end') 
    num_traj = int(aging_time) * 3600
    motor.RunCosPosLow(start_pos, end_pos, kp_low, kd_low, 1, num_traj)
    # motor.DataPostProcess('aging', PlotPVT)
    # EvaluatePos(motor.config)(motor.data_list, start_pos, end_pos)

@kai_testcase(name='endurance', info='耐久')
def Testcase_Endurance(kp_low, kd_low, period):
    motor.SetRecord(0)

    start_pos = motor.Get('cos_1hz_start') 
    end_pos = motor.Get('cos_1hz_end') 
    num_traj = int(period * 3600)
    motor.RunCosPosLow(start_pos, end_pos, kp_low, kd_low, 1, num_traj)
    # motor.DataPostProcess('endurance', PlotPVT)
    # EvaluatePos(self.config)(self.data_list, start_pos, end_pos)

@kai_testcase(name = "current_loop_ctrl", info = "")
def Testcase_CurrentLoop():
    # bus.sdo_write(0x1803, 0x5, 2, 1)
    # bus.sdo_write(0x2020, 0x0, 0)
    # bus.sdo_write(0x2011, 0x1, 0x2000)
    bus.sdo_write(0x2011, 0x1, 0x4000)

    i = 0
    while True:
        start = time.perf_counter()
        i = (i + 1) % 100
        q = 3 * np.sin(2 * np.pi * float(i) / 100)
        bus.sdo_write(0x2037, 0x8, int(q * 100))
        data = {
            'ts': start,
            'ft': q
        }
        json_data = json.dumps(data) + '\n'
        motor.sock.sendto(json_data.encode(), ('127.0.0.1', 9870))
        # time.sleep(0.002)

@kai_testcase(name = 'select', info = "select motor")
def Testcase_SelectMotor(id: int):
    motor.stop = True
    motor.Enable(0)
    motor.SetUpload(0)
    type = input("please input actuator type (default HP20):")
    if type == "":
        type = "HP20"
    print(f"========= select actuator: {id}, type: {type} ===========")
    bus.set_id(id)
    motor.SetConfig(type)
    motor.SetHeartbeat(0)
    motor.EnableStandBy()
    motor.SetUpload(1)
    motor.stop = False
    # motor.SetControlLoop(2)
    # motor.Enable(1)
    # motor.EnablePVT()

@kai_testcase(name = 'enable', info = "enable motor")
def Testcase_Enable(v: int):
    motor.Enable(v)
@kai_testcase(name = 'pvt', info = "run pvt")
def Testcase_PVT():
    motor.EnablePVT(1)
@kai_testcase(name = 'heartbeat', info = "turn on/off heartbeat")
def Testcase_Heartbeat(v: int):
    motor.SetHeartbeat(v)
@kai_testcase(name = 'upload', info = "turn on/off upload")
def Testcase_Upload(v: int):
    motor.SetUpload(v)
@kai_testcase(name = 'step', info = "step")
def Testcase_Step(offset: float):
    while True:
        v = kai_inputs(f"input step(default {offset}): ")
        if v:
            offset = v

        target_pos = max(motor.Get('target_pos_lb'), motor.GetCurrent("pos") + offset)
        target_pos = min(motor.Get('target_pos_ub'), target_pos)
        print(f"go to {target_pos}, kp = 100, kd = 20")
        motor.RunSmoothSetPoint_LowPD(100, target_pos, 20)

@kai_testcase(name = 'debug', info = "print pdo")
def Testcase_Debug(v: int):
    bus.debug = v != 0

@kai_testcase(name = 'plot', info = "plotjuggler")
def Testcase_Plot(v: int):
    motor.stop = True if v == 0 else False

@kai_init
def _init():
    if motor:
        motor.Init(False)
@kai_exit
def _exit():
    if motor:
        motor.Exit()

if __name__ == '__main__':

    args = sys.argv[1:]

    motor_type = "LA5000"
    if not args[1:]:
        motor_type = input("please input actuator type:")

    motor = Actuator(motor_type)

    # bus.add_cbk(lambda self, id, pdo: motor.OnRecvPDO(id, pdo))

    time.sleep(1)

    try:
        kaibot()
        # while True:
        #     target.SetHeartbeat(0)
        #     time.sleep(1)

        # bus.sdo_write(0x2020, 0, 0x0004)
        # bus.sdo_write(0x2035, 8, 0x3ECCCCCD, 4)
        # motor.Enable(1)
        # motor.TestCurrentLoop()
        # motor.TestAging("HP20", 100, 20, 1)
        # motor.TestTrackingForceTorquePositiveSweep("HP20")
        # motor.TestFITICurrentStepResp("HP20")
        # motor.TestFITICurrentContiStepResp("HP20")
        # motor.TestTrackingForceTorqueStepResp("HP20")
        # motor.TestZeroForceTorque("HP20")
        # motor.TestMaxLowD("HP20")
        # motor.TestMaxLowPD("HP20")
        # motor.TestLowPDStepResp('HP20', 100, 20)
        # motor.TestLowPDTracking1Hz("HP20", 100, 20)
        # motor.TestLowPDTracking2Hz("HP20", 100, 20)
        # motor.TestMaxHighPLowD("HP20")
        # motor.TestDisabledDynamicNoise("HP20", 5)
        # motor.TestEnabledDynamicNoise("HP20")
        # motor.TestHighPLowDStepResp("HP20", 100, 20)
        # motor.TestHighPLowDTracking1Hz('HP20', 100, 20)
        # motor.TestHighPLowDTracking2Hz('HP20', 100, 20)
        motor.Testcase_ForceContiStepResp()

        # motor.DryTest()
        pass
    except Exception as e:
        kai_error(e)
    except KeyboardInterrupt:
        kai_error('KeyboardInterrupt!')    

    motor.Enable(0)

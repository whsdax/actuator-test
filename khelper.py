import os
import ctypes
import sys

def set_process_priority():
    try:
        # Windows
        if os.name == 'nt':
            import psutil

            p = psutil.Process()
            p.nice(psutil.HIGH_PRIORITY_CLASS)
        # Linux/Unix
        else:
            os.nice(-20)  # 设置最高优先级
    except Exception as e:
        print(f"Warning: Could not set process priority: {e}")



def set_thread_priority():
    try:
        # Windows
        if os.name == 'nt':
            thread_handle = ctypes.windll.kernel32.GetCurrentThread()
            ctypes.windll.kernel32.SetThreadPriority(thread_handle, ctypes.c_int(threading.THREAD_PRIORITY_HIGHEST))
        # Linux/Unix
        else:
            thread_id = ctypes.CDLL('libc.so.6').syscall(186)
            os.sched_setscheduler(thread_id, os.SCHED_FIFO, os.sched_param(os.sched_get_priority_max(os.SCHED_FIFO)))
    except Exception as e:
        print(f"Warning: Could not set thread priority: {e}")

def kai_error(*args, **kw):
    """将所有位置参数先 str()，用空格连接，然后输出红色。"""
    text = " ".join(str(a) for a in args)
    sys.stdout.write(f"\033[1;31m{text}\033[0m\n")
    sys.stdout.flush()

def kai_bytes(value: int, coef: float, num = 2, signed = True) -> bytes:
    bits = 8 * num
    if signed:
        v = 1 << (bits - 1)
        max_val = v - 1 
        min_val = -v
    else:
        max_val = (1 << bits) - 1
        min_val = 0

    v = int(min(max_val, max(min_val, value)) * coef)

    return v.to_bytes(num, byteorder = 'little', signed = signed)

import yaml

class Config:
    def __init__(self, actuator_type):
        with open('actuator_config.yaml', 'r') as file:
            all_configs = yaml.safe_load(file)
        
            if actuator_type in all_configs:
                self.config = all_configs[actuator_type]
            else:
                raise ValueError(f"Unsupported actuator type: {actuator_type}")
            if not actuator_type:                      # None、'' 都算空
                avail = list(all_configs.keys())
                print('可用的执行器型号：')
                for idx, name in enumerate(avail, 1):
                    print(f'  {idx}. {name}')

                while True:
                    try:
                        sel = input('请输入编号或型号名称：').strip()
                        if sel.isdigit() and 1 <= int(sel) <= len(avail):
                            actuator_type = avail[int(sel) - 1]
                            break
                        if sel in all_configs:
                            actuator_type = sel
                            break
                        print('输入有误，请重新选择！')
                    except (ValueError, IndexError):
                        print('输入有误，请重新选择！')

            if actuator_type not in all_configs:
                raise ValueError(f"Unsupported actuator type: {actuator_type}")
            
            self.config = all_configs[actuator_type]
    
    def Value(self, key, type: type = float):
        return type(self.config[key])
    
def FindClosestValue(list, target):
    return min(list, key=lambda x: abs(x - target))

def LowPassFilter(start: float, end: float, alpha: float):
    return (1 - alpha) * start + alpha * end
# 1. 加载驱动（安全重复执行）
sudo modprobe peak_usb

# 2. 启动 CAN 接口（常用 500kbps，按需修改）
sudo ip link set can0 type can bitrate 5000000
sudo ip link set up can0

# 3. 验证
ip -br link show can0   # 应显示 UP
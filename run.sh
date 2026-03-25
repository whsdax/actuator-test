sudo ip link set can0 down

sudo ip link set can0 type can bitrate 1000000 dbitrate 5000000 fd on

sudo ip link set can0 type can restart-ms 100 

sudo ip link set can0 up

sudo -E env PATH="$PATH" VIRTUAL_ENV="$VIRTUAL_ENV" chrt -r 90 python3 actuator.py

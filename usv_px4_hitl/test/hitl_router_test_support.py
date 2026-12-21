"""Test-only config helpers for a real mavlink-routerd on loopback UDP."""
import os
from pathlib import Path
import shutil
import socket


def free_udp_port():
    lease = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    lease.bind(('127.0.0.1', 0))
    port = lease.getsockname()[1]
    lease.close()
    return port


def router_executable():
    env_exe = os.environ.get('USV_MAVLINK_ROUTERD')
    candidates = [Path(env_exe)] if env_exe else []
    workspace = Path(__file__).resolve().parents[4]
    candidates.extend([
        workspace / 'install/mavlink-router/bin/mavlink-routerd',
        Path.cwd() / 'install/mavlink-router/bin/mavlink-routerd',
    ])
    for candidate in candidates:
        if candidate.is_file() and os.access(candidate, os.X_OK):
            return str(candidate)
    on_path = shutil.which('mavlink-routerd')
    if on_path:
        return on_path
    raise RuntimeError('mavlink-routerd is required for HITL offline tests')


MONITOR_TELEMETRY_IDS = '0,1,2,24,30,31,32,33,49,105,230,245'


def write_router_config(path, hitl_port, fcu_port, monitor_port=None):
    monitor = ''
    if monitor_port is not None:
        fcu_inbound = '0,1,2,24,30,31,32,33,49,93,105,230,245'
        monitor = f'''
[UdpEndpoint monitor]
Mode = Normal
Address = 127.0.0.1
Port = {monitor_port}
DenyAllIn = true
AllowMsgIdOut = {MONITOR_TELEMETRY_IDS}
AllowSrcSysOut = 1
AllowSrcCompOut = 1
'''
    else:
        fcu_inbound = '0,93'
    Path(path).write_text(f'''[General]
TcpServerPort = 0
DebugLogLevel = info

[UdpEndpoint hitl]
Mode = Server
Address = 127.0.0.1
Port = {hitl_port}
AllowMsgIdIn = 107,113
AllowSrcSysIn = 42
AllowSrcCompIn = 190
AllowMsgIdOut = 0,93
AllowSrcSysOut = 1
AllowSrcCompOut = 1

[UdpEndpoint offline_fcu]
Mode = Normal
Address = 127.0.0.1
Port = {fcu_port}
AllowMsgIdIn = {fcu_inbound}
AllowSrcSysIn = 1
AllowSrcCompIn = 1
AllowMsgIdOut = 107,113
AllowSrcSysOut = 42
AllowSrcCompOut = 190
{monitor}''')

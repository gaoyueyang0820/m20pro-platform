"""Read station RSSI on the robot's AOS, through the paired connection."""


def wifi_status(status, rssi_dbm=None):
    return dict(source='robot_aos', status=status, rssi_dbm=rssi_dbm)


# This read-only program runs on AOS, including on robots with no platform agent.
AOS_WIFI_PROBE = r"""
import json
import os
import re
import subprocess

env = dict(os.environ, LC_ALL='C')
env['PATH'] = env.get('PATH', '/usr/bin:/bin') + ':/usr/sbin:/sbin'

def read(*args):
    try:
        return subprocess.check_output(args, env=env, stderr=subprocess.DEVNULL,
                                       text=True, errors='replace', timeout=0.7).strip()
    except (OSError, subprocess.SubprocessError):
        return None

def preferred(names):
    # When multiple radios are associated, prefer the one receiving this AOS
    # connection, then the M20 external Wi-Fi interface.
    local = os.environ.get('SSH_CONNECTION', '').split()
    addresses = read('ip', '-o', '-4', 'addr', 'show') if len(names) > 1 and len(local) == 4 else None
    current = next((row[1] for row in (line.split() for line in (addresses or '').splitlines())
                    if len(row) > 3 and row[2] == 'inet' and row[3].split('/')[0] == local[2]), None)
    return sorted(names, key=lambda name: (name != current, name != 'p2p0', name != 'wlan0', name))

def signal(text, pattern):
    match = re.search(pattern, text, re.MULTILINE)
    dbm = int(match[1]) if match else None
    return ('wifi', dbm) if dbm is not None and -127 <= dbm < 0 else ('unavailable', None)

def legacy(iface=None):
    output = read('iwconfig', iface) if iface else read('iwconfig')
    if output is None:
        return 'unavailable', None
    clients = {}
    for block in re.split(r'\n(?=\S)', output):
        if not re.search(r'\bMode:Managed\b', block):
            continue
        ap = re.search(r'Access Point:\s*((?:[0-9A-Fa-f]{2}:){5}[0-9A-Fa-f]{2})', block)
        if ap and ap[1] != '00:00:00:00:00:00':
            clients[block.split()[0]] = block
    for name in preferred(clients):
        return signal(clients[name], r'Signal level[=:]\s*(-\d{1,3})\s+dBm\b')
    return 'disconnected', None

def station():
    devices = read('iw', 'dev')
    if devices is None:
        return legacy()
    names = []
    name = None
    for line in devices.splitlines():
        parts = line.split()
        if not parts:
            continue
        if parts[0] == 'Interface' and len(parts) == 2:
            name = parts[1]
        elif parts[0] == 'type':
            if name and parts == ['type', 'managed']:
                names.append(name)
            name = None
        elif parts[0].startswith(('phy#', 'Unnamed/')):
            name = None
    status = 'disconnected'
    for name in preferred(names):
        link = read('iw', 'dev', name, 'link')
        if link and link.startswith('Connected to '):
            result = signal(link, r'^\s*signal:\s*(-\d{1,3})\s+dBm\b')
            if result[0] == 'wifi':
                return result
            fallback = legacy(name)
            return fallback if fallback[0] == 'wifi' else result
        if link != 'Not connected.':
            status = 'unavailable'
    return status, None

status, dbm = station()
print(json.dumps(dict(status=status, rssi_dbm=dbm)))
"""

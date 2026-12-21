"""Start the original platform with per-user data; never stop an existing server."""
from pathlib import Path
import json,os,socket,sys,threading,time,webbrowser
from urllib.request import urlopen
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))

def existing_platform(port):
    try:
        with urlopen('http://127.0.0.1:%d/api/platform'%port,timeout=2) as response:value=json.load(response)
        if value.get('mode') in ('demo','live') and isinstance(value.get('nav'),dict) and isinstance(value.get('joints'),list):return value
    except Exception:pass
    return None

def launch_settings(mode):
    if mode not in ['start','demo','share']:raise SystemExit('Unknown launcher mode')
    portable=os.environ.get('M20_PORTABLE')=='1'
    port=int(os.environ.get('M20_HTTP_PORT','8081' if mode=='demo' else '8080'))
    if portable:
        data=ROOT/('userdata-demo' if mode=='demo' else 'userdata')
    else:
        local=Path(os.environ.get('LOCALAPPDATA',str(Path.home()/'AppData/Local')))
        data=local/('M20ProPlatform-Demo' if mode=='demo' else 'M20ProPlatform')
    return port,data

def main():
    if os.name!='nt':raise SystemExit('Use the existing launcher for your operating system.')
    mode=sys.argv[1] if len(sys.argv)>1 else 'start'
    port,data=launch_settings(mode)
    url='http://127.0.0.1:%d/'%port
    existing=existing_platform(port)
    if existing:
        if mode=='share':raise SystemExit('A platform is already running. Close it after tasks finish before starting shared mode.')
        if not matching_workspace(existing,mode):
            raise SystemExit('Another workspace is using this port. Choose a different M20_HTTP_PORT. No process was stopped.')
        print('Opening the existing platform: '+url);webbrowser.open(url);return
    try:
        with socket.create_connection(('127.0.0.1',port),timeout=.5):raise SystemExit('Port %d is used by another service. No process was stopped.'%port)
    except OSError:pass
    args=['m20_platform.py','--http',str(port),'--data-dir',str(data)]
    if mode=='demo':args+=['--demo']
    if mode=='share':
        subnet=os.environ.get('M20_SHARE_SUBNET') or input('Private IPv4 subnet/CIDR (example 172.20.10.0/28): ').strip()
        if not subnet:raise SystemExit('No subnet provided; shared mode was not started.')
        args+=['--share',subnet]
    def open_when_ready():
        for _ in range(80):
            if matching_workspace(existing_platform(port),mode):webbrowser.open(url);return
            time.sleep(.25)
    threading.Thread(target=open_when_ready,daemon=True).start()
    os.chdir(ROOT);sys.argv=args
    import m20_platform
    print('User data: '+str(data)+'\nPlatform: '+url+'\nKeep this console open while using the platform.')
    m20_platform.main()

def matching_workspace(existing,mode):
    if not existing:return False
    if mode=='demo':
        return existing.get('demo_workspace') is True and existing['mode']=='demo'
    return existing.get('demo_workspace') is False or ('demo_workspace' not in existing and existing['mode']=='live')

if __name__=='__main__':main()

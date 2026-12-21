"""Console coordination for passive observations; this module never drives."""
import base64,copy,json,math,time,threading
from contextlib import contextmanager
from m20.localization_runtime import OperationCancelled
from m20.platform_core import age_of

class MapLearning:
    def __init__(self,app):
        self.app=app;self.lock=threading.RLock();self.enabled=False;self.demo_agent=None;self.target=None
        self.row=dict(protocol=1,enabled=False,state='off',frames=0,revisions=[],message='开启后，在行走中积累观测；新版本由你点击启用')
        self.pending_disable=False
        # This per-connection queue serializes device commands only. State
        # readers, stop and reset never acquire it or wait for a reply.
        self._requests=[]
        saved=app.hub.demo_maps.data/'refinement/state.json'
        if saved.exists():
            self.row=json.loads(saved.read_text());self.row.update(enabled=False,state='off',message='已保留上次观测与新版本');self.target='demo'

    def context(self):
        a=self.app
        return dict(connected=a.demo or bool(a.link and age_of(a.link.record(1002,6))<2),localized=a.demo or bool(a.link and age_of(a.link.record(1007,2))<2 and a.pose.get('Location')==0),
                    mapping=a.mapping,sdk=a.sdk.get('armed') or a.sdk.get('vendor_running') or a.hub.sdk_mode.get('state') in ['sdk','awaiting_handset_exit'])

    def _check(self, ticket):
        context, queue=ticket
        if queue is not self._requests or not self.app.hub.same_context(context):
            raise OperationCancelled('连接已变化，未采用旧地图优化操作')

    def call(self,request,ticket):
        context,_=ticket
        with self.app.lock, self.lock:
            self._check(ticket)
            agent=self.demo_agent
        if not context[0]:
            return self.app.hub.proxy('nos','/maps/refinement',request,timeout=3,context=context)
        if agent is None:
            from bridge.map_refinement_agent import RefinementAgent
            agent=RefinementAgent(self.app.hub.demo_maps,lambda:self)
            with self.app.lock, self.lock:
                self._check(ticket)
                self.demo_agent=agent
        return agent.control(request)

    def observation(self):
        """Explicit offline fixture, using demo pose only; never used in live mode."""
        import numpy as np
        x,y,z=self.app.pose['PosX'],self.app.pose['PosY'],.55;angle=self.app.pose['Yaw']
        axis=np.arange(-3,3,.12);xx,yy=np.meshgrid(axis,axis);pts=np.column_stack([xx.ravel()+x,yy.ravel()+y,np.zeros(xx.size)])
        # Stable demonstration pillar, present in the generated observations.
        a,b=np.meshgrid(np.arange(-.15,.16,.06),np.arange(.15,1.1,.1));wall=np.column_stack([np.full(a.size,1.),a.ravel(),b.ravel()]);pts=np.vstack([pts,wall])
        return dict(ok=True,protocol=1,demo=True,frame_id='map',age=0,stamp=time.time(),quality=[.03,.97],pose=[x,y,z,0,0,math.sin(angle/2),math.cos(angle/2)],points=base64.b64encode(pts.astype('<f4').tobytes()).decode())

    @contextmanager
    def _operation(self,poll=False):
        # Commands keep issue order without holding a mutex during RPC.
        # Polls skip a busy channel. A reset releases stale queued callers
        # immediately, even while the first request is still in the network.
        with self.app.lock, self.lock:
            queue=self._requests
            previous=queue[-1] if queue else None
            ticket=None if poll and previous else (self.app.hub.context(),queue)
            if ticket:
                done=threading.Event()
                queue.append(done)
        try:
            if ticket and previous:previous.wait()
            yield ticket
        finally:
            if ticket:
                with self.lock:
                    queue.remove(done)
                    done.set()

    def _target(self):
        return 'demo' if self.app.demo else self.app.link.ip if self.app.link else None

    def control(self,req):
        action=req.get('action')
        if action not in ['enable','disable','generate']:raise ValueError('未知地图优化操作')
        with self._operation() as ticket:
            with self.app.lock:
                self._check(ticket)
                target=self._target()
                if action=='enable':
                    self.app.hub.normal_mode()
                    if self.app.mapping:raise ValueError('请先结束专门的建图采集，再开启日常行走优化')
                    self.app.live_ready();ctx=self.context()
                    if not ctx['localized']:raise ValueError('先在活动地图上完成定位，再开启行走优化')
                    active=next((m for m in self.app.maps() if m.get('verified_for_robot')),None)
                    req=dict(req,grid_id=(active or {}).get('grid_id',0),context=ctx)
                if action=='disable':
                    with self.lock:
                        self.enabled=False;self.pending_disable=True;self.target=target
            try:
                row=self.call(req,ticket)
                if row.get('enabled') and action!='disable':
                    with self.app.lock:
                        self._check(ticket)
                        lease=dict(action='lease',context=self.context())
                    row=self.call(lease,ticket)
            except Exception:
                with self.app.lock, self.lock:
                    self._check(ticket)
                    if action!='disable':raise
                    self.row=dict(self.row,enabled=False,state='waiting',message='已停止本机采集续约，等待设备确认关闭；失联时设备端会自动暂停')
                    return dict(self.row,ok=True,demo=self.app.demo)
            with self.app.lock, self.lock:
                self._check(ticket)
                self.pending_disable=False;self.enabled=bool(row.get('enabled'));self.target=target
                self.row=row
                return dict(row,demo=self.app.demo)

    def poll(self):
        try:
            with self._operation(poll=True) as ticket:
                if ticket is None:return
                with self.app.lock, self.lock:
                    self._check(ticket)
                    target=self._target()
                    if self.target is None:
                        if self.app.demo or not self.context()['connected']:return
                        request=dict(action='status')
                    elif target!=self.target:
                        self.reset();return
                    elif self.pending_disable:request=dict(action='disable')
                    elif self.enabled:request=dict(action='lease',context=self.context())
                    else:request=dict(action='status')
                try:row=self.call(request,ticket)
                except Exception as exc:
                    with self.app.lock, self.lock:
                        self._check(ticket)
                        self.row=dict(self.row,state='waiting',message='等待地图优化服务：'+str(exc))
                    return
                with self.app.lock, self.lock:
                    self._check(ticket)
                    self.row=row;self.target=target;self.enabled=bool(row.get('enabled'))
                    self.pending_disable=False
        except OperationCancelled:
            return

    def snapshot(self):
        # Called from the app state lock: never wait for network or the polling lock.
        return dict(copy.deepcopy(self.row),demo=self.app.demo)

    def reset(self):
        with self.lock:
            for done in self._requests:done.set()
            self._requests=[]
            if self.demo_agent:self.demo_agent.close();self.demo_agent=None
            self.enabled=False;self.pending_disable=False;self.target=None
            self.row=dict(protocol=1,enabled=False,state='off',frames=0,revisions=[],message='连接已切换，等待当前地图；开启后积累行走观测')

    def close(self):
        self.reset()

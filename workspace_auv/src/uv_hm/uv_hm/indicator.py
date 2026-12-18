"""Hardware-owned indicator arbitration. Protocol: off=0 red=1 green=2 yellow=3."""


SCHEDULES={
    'off':[(1.,0)],'preparing':[(1.,3)],'hardware_fault':[(1.,1)],'working':[(1.,2)],
    'transit':[(.5,3),(.5,2)],'searching':[(.5,3),(.5,0)],
    'aligning':[(.5,2),(.5,0)],'thinking':[(.15,3),(.15,0),(.15,3),(1.55,0)],
    'success':[(.15,2),(.15,0),(.15,2),(1.55,0)],'failure':[(.1,1),(.1,0)],
    'recovery':[(.5,1),(.5,3)]}
LABELS={'off':'未运行','legacy':'任务灯光','preparing':'启动准备','hardware_fault':'硬件告警',
        'working':'正在执行','transit':'正在转移','searching':'搜索目标','aligning':'目标对准',
        'thinking':'模型思考中','success':'任务完成','failure':'异常停止','recovery':'恢复中'}
PATTERNS={'off':'灭','legacy':'旧任务输出','preparing':'黄常亮','hardware_fault':'红常亮',
          'working':'绿常亮','transit':'黄绿交替','searching':'黄慢闪','aligning':'绿慢闪',
          'thinking':'黄双闪','success':'绿双闪','failure':'红快闪','recovery':'红黄交替'}


def pattern(state,elapsed):
    schedule=SCHEDULES.get(state,[(1.,0)])
    phase=(elapsed+1e-9)%sum(s[0] for s in schedule)
    for duration,color in schedule:
        if phase<duration:return color
        phase-=duration
    return schedule[-1][1]


class Indicator:
    def __init__(self):
        self.agent={};self.agent_at=None;self.heartbeat_at=None
        self.task_busy=False;self.legacy=0;self.state='off';self.since=0.
        self.owner='hardware';self.reason='idle';self.supervisor_fault=''

    def agent_status(self,payload,now):
        if isinstance(payload,dict):self.agent=payload;self.agent_at=now

    def heartbeat(self,now):self.heartbeat_at=now

    def choose(self,now,hardware_fault=''):
        p=self.agent;m=p.get('mission') or {};g=p.get('mission_guard') or {}
        running=m.get('running',p.get('running',False)) is True
        if hardware_fault:return 'hardware_fault','hardware',hardware_fault
        if self.supervisor_fault:return 'failure','hardware',self.supervisor_fault
        if running:
            if self.heartbeat_at is None and self.agent_at is not None and now-self.agent_at<3.:
                return 'preparing','agent','waiting for first heartbeat'
            if (self.agent_at is None or now-self.agent_at>3.
                    or self.heartbeat_at is None or now-self.heartbeat_at>3.):
                return 'failure','hardware','agent heartbeat/status lost'
            if g.get('recovery_hold') or g.get('recovery_strategy'):
                return 'recovery','agent','bounded recovery'
            if m.get('phase')=='preparing':return 'preparing','agent','preparing'
            if m.get('phase') in ('thinking','reviewing'):
                return 'thinking','agent','waiting for model decision'
            active=(m.get('active_skill') or {}).get('name')
            phase=g.get('phase')
            if active=='align_to_class' or phase=='align':return 'aligning','agent','target alignment'
            if phase in ('cross','verify','complete'):return 'working','agent',str(phase)
            if phase=='blue_hover':
                return ('aligning' if g.get('alignment_available') else 'searching'),'agent','blue drum'
            if phase=='acquire':return 'searching','agent','gate acquisition'
            return 'transit','agent',str(phase or active or 'executing')
        if self.task_busy:return 'legacy','task','legacy task owns indicator'
        result=m.get('status')
        if result=='success':return 'success','agent','mission complete'
        if result in ('failure','failed','error','timeout','safe_hold','aborted'):
            return 'failure','agent',str(m.get('report') or result)
        return 'legacy','task','idle/legacy light request'

    def tick(self,now,hardware_fault=''):
        state,owner,reason=self.choose(now,hardware_fault)
        if state!=self.state or owner!=self.owner:self.since=now
        self.state,self.owner,self.reason=state,owner,reason
        color=self.legacy if state=='legacy' else pattern(state,now-self.since)
        return dict(state=state,owner=owner,reason=reason,color=color,label=LABELS[state],
                    pattern=PATTERNS[state],segments=SCHEDULES.get(state,[(1.,self.legacy)]),
                    phase_elapsed_s=round(now-self.since,4))

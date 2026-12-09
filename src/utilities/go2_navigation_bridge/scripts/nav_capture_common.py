## @file nav_capture_common.py
# @brief Capture bounded launch resource and navigation diagnostic records.
import heapq
import json
import math
import os
from pathlib import Path
import time

## @brief Find the editable source recording profile before falling back to the installed package
#   profile.
# @return Depending on the accepted/rejected branch: `candidate`,
#   `Path(get_package_share_directory('go2_navigation_bridge')) / 'config/real_navigation.yaml'`.
def default_recording_profile():
    # Source and installed scripts share the workspace ancestor. Read the same
    # editable source YAML as the normal NAV launch, without rebuilding for edits.
    for parent in Path(__file__).resolve().parents:
        candidate=parent/'repos/autonomy_nav_go2/src/utilities/go2_navigation_bridge/config/real_navigation.yaml'
        if candidate.is_file():return candidate
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('go2_navigation_bridge'))/'config/real_navigation.yaml'

## @brief Validate bounded recording duration, capacity, stationary windows and diagnostic sampling
#   periods.
# @param path Input/output filesystem path used by the operation.
# @return `config`.
# @throws ValueError Raised with `key`.
# @throws ValueError Raised with `'Recording duration/capacity outside existing bounds'`.
# @throws ValueError Raised with `'Inconsistent stationary windows'`.
# @throws ValueError Raised with `'Output prefix must be one filename component'`.
# @throws ValueError Raised with `'point_lio_timing_topic'`.
# @throws ValueError Raised with `'resource_period_s must be 1..10 seconds'`.
# @throws ValueError Raised with `'status_period_s must be positive'`.
def recording_config(path):
    import yaml
    config=yaml.safe_load(Path(path).read_text())['recording']
    config=dict(config,status_period_s=config.get('status_period_s',0.5))
    for key in ('duration_s','max_duration_s','pose_capacity'):
        if type(config[key]) is not int or config[key]<=0:raise ValueError(key)
    if not 10<=config['duration_s']<=config['max_duration_s']<=540 or config['pose_capacity']>300000:
        raise ValueError('Recording duration/capacity outside existing bounds')
    for key in ('spin_timeout_s','stationary_window_s','stationary_max_radius_m','stationary_max_yaw_range_deg','minimum_stationary_s','closure_average_s','shutdown_timeout_s'):
        value=config[key]
        if type(value) not in (int,float) or not math.isfinite(value) or value<=0:raise ValueError(key)
    if config['stationary_window_s']<config['minimum_stationary_s'] or config['closure_average_s']>config['stationary_window_s']:
        raise ValueError('Inconsistent stationary windows')
    for key in ('enabled','interactive_marks','auto_bookends','analyze_on_finish'):
        if type(config[key]) is not bool:raise ValueError(key)
    if not config['output_prefix'] or Path(config['output_prefix']).name!=config['output_prefix']:
        raise ValueError('Output prefix must be one filename component')
    if not isinstance(config['point_lio_timing_topic'],str) or not config['point_lio_timing_topic'].startswith('/'):raise ValueError('point_lio_timing_topic')
    period=config.get('resource_period_s')
    if type(period) not in (int,float) or not math.isfinite(period) or not 1 <= period <= 10:
        raise ValueError('resource_period_s must be 1..10 seconds')
    period=config['status_period_s']
    if type(period) not in (int,float) or not math.isfinite(period) or period<=0:
        raise ValueError('status_period_s must be positive')
    return config


## @brief Read-only CPU, memory and scheduling evidence for the ROS launch.
class LaunchResourceSampler:
    """Read-only CPU, memory and scheduling evidence for the ROS launch."""
    ## @brief Prepare launch-tree procfs sampling with PID-start-time and CPU-tick baselines.
    # @param root_pid Root launch PID whose owned process tree is sampled.
    # @param proc Procfs root used for process/resource observation; injectable for offline
    #   fixtures.
    def __init__(self, root_pid=None, proc=Path('/proc')):
        self.root_pid=os.getppid() if root_pid is None else root_pid
        self.proc=Path(proc)
        self.previous={}
        self.ticks=os.sysconf('SC_CLK_TCK')
        self.page_kib=os.sysconf('SC_PAGE_SIZE')/1024

    ## @brief Sample launch-tree and background process CPU/memory evidence using PID start times
    #   against reuse.
    # @return Mapping containing `mono_ns`, `root_pid`, `root_seen`, `processes`,
    #   `background_processes`, `cpu_ticks_per_core`, `cpu_cgroups`, `memory`, `paging_counters`.
    # @details Updates stored `previous`.
    def sample(self):
        now=time.monotonic_ns()
        records={};children={};current={}
        try:
            entries=self.proc.iterdir()
        except OSError:
            entries=()
        for base in entries:
            if not base.name.isdigit():continue
            try:
                stat=(base/'stat').read_text()
                fields=stat[stat.rindex(')')+2:].split()
                pid=int(base.name);ppid=int(fields[1])
                key=(pid,int(fields[19])) # start ticks prevent PID reuse errors
                cpu_ticks=int(fields[11])+int(fields[12])
                prior=self.previous.get(key)
                cpu_percent=None if prior is None or now<=prior[0] else max(0.,100*(cpu_ticks-prior[1])*1e9/(self.ticks*(now-prior[0])))
                current[key]=(now,cpu_ticks)
                records[pid]=(stat,fields,cpu_percent)
                children.setdefault(ppid,[]).append(pid)
            except (OSError,ValueError,IndexError):
                continue
        pending=[self.root_pid];seen=set();processes=[]
        while pending:
            pid=pending.pop()
            if pid in seen:continue
            seen.add(pid);pending.extend(children.get(pid,()))
            if pid not in records:continue
            try:
                stat,fields,cpu_percent=records[pid]
                name=stat[stat.index('(')+1:stat.rindex(')')]
                try:
                    argv=(self.proc/str(pid)/'cmdline').read_bytes().split(b'\0')
                    args=[part.decode('utf-8','replace') for part in argv if part]
                    executable=Path(args[0]).name if args else name
                    label=Path(next((arg for arg in args[1:] if arg.endswith('.py')),args[0])).name if executable.startswith('python') and args else executable
                except OSError:
                    label=name
                try:
                    leader_cpus_allowed = sorted(os.sched_getaffinity(pid)) if self.proc == Path('/proc') else None
                except OSError:
                    leader_cpus_allowed = None
                processes.append(dict(pid=pid,ppid=int(fields[1]),name=name,label=label,
                    cpu_percent=cpu_percent,rss_kib=int(fields[21])*self.page_kib,threads=int(fields[17]),
                    leader_cpus_allowed=leader_cpus_allowed, leader_last_cpu=int(fields[36]),
                    leader_nice=int(fields[16]), leader_scheduler=int(fields[38])))
            except (ValueError,IndexError):
                continue
        self.previous=current
        background = heapq.nlargest(8, (
            dict(pid=pid, name=stat[stat.index('(')+1:stat.rindex(')')],
                 cpu_percent=cpu_percent)
            for pid, (stat, _, cpu_percent) in records.items()
            if pid not in seen and cpu_percent), key=lambda row: row['cpu_percent'])
        # user/nice already include guest ticks. Keep the eight disjoint fields.
        cpu_ticks_per_core = {}
        try:
            for line in (self.proc/'stat').read_text().splitlines():
                key, *ticks = line.split()
                if key.startswith('cpu') and key[3:].isdigit():
                    cpu_ticks_per_core[key] = [int(value) for value in ticks[:8]]
        except (OSError, ValueError):
            pass
        memory={}
        try:
            for line in (self.proc/'meminfo').read_text().splitlines():
                key=line.partition(':')[0]
                if key in ('MemAvailable','SwapFree','SwapTotal'):
                    memory[key+'_kib']=int(line.split()[1])
        except (OSError,ValueError,IndexError):pass
        paging={}
        try:
            for line in (self.proc/'vmstat').read_text().splitlines():
                key,value=line.split()
                if key in ('pswpin','pswpout','pgmajfault'):paging[key]=int(value)
        except (OSError,ValueError):pass
        return dict(mono_ns=now,root_pid=self.root_pid,root_seen=self.root_pid in records,
                    processes=sorted(processes,key=lambda row:row['cpu_percent'] or 0,reverse=True),
                    background_processes=background, cpu_ticks_per_core=cpu_ticks_per_core,
                    cpu_cgroups=self.cpu_cgroups(), memory=memory, paging_counters=paging)

    ## @brief Capture quota and throttle counters for the launch and its ancestors.
    # @return Depending on the accepted/rejected branch: `[]`, `result`.
    def cpu_cgroups(self):
        """Capture quota and throttle counters for the launch and its ancestors."""
        if self.proc != Path('/proc'):
            return []
        try:
            groups = (self.proc / str(self.root_pid) / 'cgroup').read_text().splitlines()
        except OSError:
            return []
        for line in groups:
            if line.startswith('0::/'):
                group_path = Path(line.removeprefix('0::/'))
                break
        else:
            return []
        result = []
        for relative in (group_path, *group_path.parents):
            row = {'path': '/' + ('' if relative == Path('.') else relative.as_posix())}
            base = Path('/sys/fs/cgroup') / relative
            for name in ('cpu.max', 'cpu.weight', 'cpuset.cpus.effective'):
                try:
                    row[name] = (base / name).read_text().strip()
                except OSError:
                    pass
            try:
                row['cpu.stat'] = {key: int(value) for key, value in
                                   (line.split() for line in (base/'cpu.stat').read_text().splitlines())}
            except (OSError, ValueError):
                pass
            result.append(row)
        return result

## @brief Write a complete diagnostic/configuration output using atomic replacement.
# @param path Input/output filesystem path used by the operation.
# @param value JSON-serializable diagnostic value written through a temporary file before atomic
#   replacement.
# @details Invokes `temp.write_text` on the owned/configured resources.
def atomic(path, value):
    path=Path(path);temp=path.with_suffix(path.suffix+'.tmp')
    temp.write_text(json.dumps(value,indent=2,ensure_ascii=False)+'\n');temp.replace(path)


## @brief ROS byte fields are one-byte bytes objects in Jazzy, not JSON ints.
# @param message Original DiagnosticArray whose statuses are normalized into recorded key/value
#   mappings.
# @return `rows`.
# @throws ValueError Raised with `'DiagnosticStatus.level must contain one byte'`.
# @throws ValueError Raised with `'Invalid DiagnosticStatus.level'`.
def diagnostic_statuses(message):
    """ROS byte fields are one-byte bytes objects in Jazzy, not JSON ints."""
    rows=[]
    for status in message.status:
        level=status.level
        if isinstance(level,bytes):
            if len(level)!=1:
                raise ValueError('DiagnosticStatus.level must contain one byte')
            level=level[0]
        if type(level) is not int or not 0<=level<=255:
            raise ValueError('Invalid DiagnosticStatus.level')
        rows.append(dict(name=status.name,level=level,message=status.message,
                         values={value.key:value.value for value in status.values}))
    return rows

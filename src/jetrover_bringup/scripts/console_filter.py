#!/usr/bin/env python3
"""Console-only rate limiting. Full child output is retained unfiltered on disk."""
import argparse, datetime, os, queue, re, signal, subprocess, sys, threading, time, json
from collections import deque
from pathlib import Path
ANSI = re.compile(r'\x1b\[[0-9;]*m')


def explain(line):
    """Descriptions are interpretations, never a replacement for the raw evidence."""
    rules = [
        ('Controller patience exceeded', '컨트롤러의 연속 제어 실패', 'Nav2 컨트롤러가 허용 시간 동안 유효한 제어 명령을 생성하지 못해 경로 추종을 실패 처리했습니다.',
         '바로 앞에 detected collision ahead가 반복되면 예측 주행 궤적의 충돌 때문에 명령이 거부된 것입니다. HOME 도착이나 팔 실패와 구분해야 합니다.',
         ['충돌 예상 로그와 경로·차체 외곽 확인', '로컬 초기화 후 전역 재계획까지 실행됐는지 확인', 'navigation_evidence의 실행 중 파라미터 확인']),
        ('detected collision ahead', '예측 주행 궤적 충돌', 'RPP가 앞으로 실행할 궤적에서 차체 충돌을 예상하여 속도 명령을 거부했습니다.',
         '벽 끝에 가까운 전역 경로 또는 곡선 추종 궤적일 수 있습니다. 실제로 벽에 접촉했다는 확정 판정은 아닙니다.',
         ['전역 경로와 로컬 추종 궤적을 함께 확인', '전역 장애물 비용과 경로 재계획 설정 확인']),
        ('Start occupied', '로봇 시작 자세가 충돌 상태로 판정됨', 'Nav2가 현재 시작 위치 또는 그 방향의 차체 영역을 유효하지 않다고 판단하여 경로 생성 전에 중단했습니다.',
         '실제 장애물, 차체 안의 잘못된 장애물 반사, 미관측 셀, 지도·TF 불일치를 구분해야 합니다. 목표를 바꾸는 것만으로는 해결되지 않습니다.',
         ['capture_navigation으로 map·global/local costmap·로봇 TF 저장', '시작 위치의 셀 비용과 차체 외곽의 장애물·미관측 셀 확인', '충돌 검사를 끄거나 allow_unknown을 무조건 켜지 않음']),
        ('inflation radius (', '팽창 반경과 차체 외접 반경 불일치', 'Smac의 빠른 다각형 충돌 검사에 필요한 비용장이 차체 외접 반경까지 형성되지 않았습니다.',
         '충돌 검사가 완전히 꺼지는 것은 아닙니다. 더 느린 전체 차체 검사로 진행할 수 있으며 Start occupied의 직접 원인으로 단정할 수 없습니다.',
         ['inflation_radius와 메시지의 circumscribed radius 비교', 'Start occupied와 실제 코스트맵을 따로 확인']),
        ('Inflation layer either not found', 'Smac 충돌 검사 최적화 조건 불충족', '충돌 검사 최적화용 팽창 비용장을 얻지 못했습니다.',
         '팽창 레이어 누락 또는 반경 부족이 가능하며 이 실행에서는 앞선 반경 불일치 로그를 함께 확인합니다.',
         ['앞선 inflation radius 로그 확인', '실행 중 global costmap 팽창 설정 확인']),
        ('MOTION_NO_PROGRESS', '명령 대비 실제 이동 없음', '최종 속도 명령이 있었지만 5초 구간의 odom 이동·회전이 거의 없었습니다.',
         '구동 미응답·물리적 걸림·odom 갱신 문제 등이 가능합니다. 이 진단은 주행을 중단하지 않습니다.',
         ['메시지의 commanded와 odom 수치 비교', '구동 노드와 실제 바퀴 동작 확인', 'odom이 실제 움직임을 반영하는지 확인']),
        ('DUPLICATE_CONTROL', '제어 연결 중복', '제어 토픽에 여러 발행자가 있거나 같은 제어 노드 이름이 여러 개 발견됐습니다.',
         '이전 launch나 개별 실행이 남아 있을 수 있습니다. 발행자가 있다는 사실만으로 동시 명령 전송까지 확정하지는 않습니다.',
         ['메시지의 topic 및 publishers 목록 확인', '현재 전체 launch 외의 이전 제어 프로세스 확인']),
        ('carry failed', '차체 복귀 전 팔 HOME 실패', '팔 HOME 복귀 프로세스가 완료되지 않아 차체 HOME 복귀를 시작하지 않았습니다.',
         'carry 로그의 관절 추종·입력·바닥 검사 등 앞선 오류를 확인해야 합니다.',
         ['현재 팔 관절과 carry HOME 목표 비교', '보고서 앞선 오류와 carry.jsonl 확인']),
        ('HOME_FAILED', '차체 HOME 복귀 실패', 'Nav2 HOME 목표가 실패하거나 제한 시간 초과로 취소됐습니다.',
         '직전 경로·추종·시간 초과 로그를 함께 봐야 하며 집기 실패를 뜻하지는 않습니다.',
         ['Nav2 직전 목표 결과와 경로 확인', '차체 위치와 HOME 위치 비교']),
        ('no valid path found', '경로 생성 실패', 'Nav2가 현재 지도·차체 형상·설정에서 목표까지 유효한 경로를 찾지 못했습니다.',
         '지도 단절, 목표가 미탐색 경계에 걸침, 차체가 들어갈 공간 부족 등이 가능하며 이 문구만으로 하나를 확정할 수 없습니다.',
         ['목표 좌표와 현재 로봇 위치를 확인', '전역 코스트맵과 footprint를 함께 확인', 'capture_navigation으로 지도·TF 스냅샷 수집']),
        ('Failed to make progress', '주행 진전 부족', 'Nav2가 설정 시간 동안 필요한 이동·회전 진전을 확인하지 못해 현재 추종을 중단했습니다.',
         '속도 명령 부족, 실제 구동 미응답, 장애물, 위치 추정 문제를 구분해야 합니다.',
         ['check_navigation으로 원시·최종 속도와 odom 비교', '차체가 물리적으로 걸렸는지 확인']),
        ('Control loop missed', '제어 주기 경고', '제어 루프가 기대 주기를 지키지 못했다고 보고했습니다.',
         '느린 시뮬레이션·시계와 실제 시간 차이·연산 지연이 관련될 수 있습니다. Current loop rate 숫자만으로 CPU/GPU 부족이나 정지 원인을 확정할 수 없습니다.',
         ['다른 오류와 실제 주행 상태를 함께 확인', '시뮬레이션 시간 대비 실제 시간 측정']),
        ('Action server is inactive', 'Nav2 비활성 상태', '목표를 받는 Nav2 액션 서버가 active가 아니어서 목표를 거절했습니다.',
         '앞선 lifecycle 활성화 실패가 원인일 수 있습니다.',
         ['ros2 lifecycle get /bt_navigator', '보고서의 앞선 활성화 오류 확인']),
        ('Action server backup not available', '후진 복구 서버 연결 실패', '행동 트리에 필요한 backup 액션 서버가 없습니다.',
         '행동 트리와 활성화한 behavior 플러그인 구성이 맞지 않을 가능성이 있습니다.',
         ['실행 중 BT XML 및 behavior_plugins 확인']),
        ('Failed to bring up', 'Nav2 시작 실패', '필요한 노드 활성화를 끝내지 못했습니다.',
         '이 문구 이전에 나온 최초 오류가 실제 원인을 설명할 수 있습니다.',
         ['앞선 ERROR 원문 확인', 'planner/controller/bt_navigator lifecycle 상태 확인']),
        ('Simulation view object is invalidated', '물리 좌표 연결 무효', '물리 씬을 읽던 tensor 객체가 더 이상 유효하지 않습니다.',
         'Stop/Reset·씬 재구성 이후 이전 객체를 다시 사용했을 수 있습니다.',
         ['현재 구성에서 사용하지 않는 이전 모니터가 실행 중인지 확인', 'Isaac 재시작 후 불필요한 모니터를 실행하지 않음']),
        ('No connected known-space viewpoint', '추가 프론티어 검사에서 목표 제외', '별도 viewpoint 검사가 적합한 후보를 찾지 못했습니다.',
         '최신 단순화 구성에서는 이 검사를 제거했습니다. 이 로그가 나오면 이전 코드가 실행 중일 수 있습니다.',
         ['서버 소스 복사·빌드·install setup 적용 여부 확인']),
        ('temporarily suppressed', '프론티어 후보 임시 제외', '현재 후보들이 실패 이력 때문에 일시적으로 선택에서 제외됐습니다.',
         '탐색 완료를 뜻하지 않습니다. 이전 경로 실패가 반복되는지 확인해야 합니다.',
         ['직전 목표 실패 원인 확인', '시뮬레이션 기준 제외 시간 확인']),
        ('No depth image within timestamp tolerance', 'RGB·Depth 조합 실패', 'RGB 시각에 맞는 Depth 영상을 찾지 못했습니다.',
         'Depth 미발행이나 주기·타임스탬프 차이일 수 있으며 YOLO 모델 실패와는 구분해야 합니다.',
         ['RGB/Depth 토픽과 시각 확인', 'detector의 sync_slop_sec 확인']),
        ('Arm tracking', '팔 관절 추종 이상', '실제 관절과 마지막 명령 간 차이가 허용 조건을 넘었습니다.',
         '접촉·기계적 제한·구동 설정·관절 대응 문제 등이 가능하며 원문 관절값이 필요합니다.',
         ['해당 관절 actual/command 비교', '차체·바닥·물체와의 접촉 확인']),
        ('Placement arm tracking', '놓기 관절 추종 이상', '놓기 중 실제 팔이 명령을 충분히 따라가지 못했습니다.',
         '물리 접촉이나 관절 구동 문제를 확인해야 합니다.', ['place 로그의 actual/target 확인']),
        ('Floor guard', '바닥 침범 명령 차단', '팔의 예상 이동에서 바닥 여유 조건을 만족하지 못했습니다.',
         '기하학 모델·바닥 높이·실제 자세를 확인해야 하며 조건을 통과했다고 실제 무충돌까지 보장하지는 않습니다.',
         ['위반 링크와 clearance 수치 확인', '바닥 높이 및 시작 팔 자세 확인']),
        ('Input did not recover', '입력 복구 시간 초과', '필요한 영상·관절·시계 입력이 제한 시간 안에 복구되지 않았습니다.',
         '어떤 입력이 빠졌는지는 뒤에 붙은 원인 문구와 센서 토픽을 확인해야 합니다.', ['Isaac Play 및 RGB/joint_states/clock 수신 확인']),
        ('Failed to get result for follow_path in node halt', '경로 취소 중 결과 수신 실패', '행동 트리를 멈추는 과정에서 FollowPath 결과를 받지 못했습니다.',
         '탐색→접근 전환으로 목표를 취소할 때 나타날 수 있습니다. 뒤에 Cancellation was successful이 있으면 취소 완료 여부와 구분해서 봅니다.',
         ['전후 목표 취소·정지 로그 확인']),
        ('ModuleNotFoundError', 'Python 모듈 로딩 실패', '실행 Python에서 필요한 모듈 또는 확장 라이브러리를 불러오지 못했습니다.',
         '설치 누락 또는 Python 버전/환경 불일치일 수 있습니다.', ['Traceback의 모듈 이름과 실행 Python 경로 확인']),
        ('Address already in use', '포트 중복', '새 서버가 사용하려는 포트를 다른 프로세스가 이미 사용 중입니다.',
         '이전 모델 서버 또는 다른 실행이 남아 있을 수 있습니다.', ['해당 포트의 기존 서버와 체크포인트 확인']),
    ]
    for pattern, title, meaning, cause, checks in rules:
        if pattern in line:
            return dict(title=title, meaning=meaning, possible_cause=cause, check_next=checks,
                        certainty='설명은 로그 해석이며 실제 원인 확정이 아님')
    return dict(title='추가 분석이 필요한 메시지', meaning='아래 원문과 전후 로그로 확인해야 합니다.',
                possible_cause='자동 분류 규칙에 없는 메시지입니다. 원인을 추측하지 않았습니다.',
                check_next=['원본 로그와 traceback 확인'])


class Report:
    def __init__(self, folder, command, raw_path):
        self.folder = folder
        self.path = folder / 'report.json'
        self.latest = folder.parent / 'latest_report.json'
        self.context = deque(maxlen=25)
        self.events = []
        self.groups = {}
        self.last_write = 0.
        self.data = dict(format_version=2, started_at=self.now(), status='running', command=command,
                         raw_log=str(raw_path), report_path=str(self.path), scope='This launch and its child output only; Isaac console in a separate process is not included.',
                         errors=0, warnings=0, issue_groups=[], recent_context=[], dropped_distinct_groups=0,
                         current_stage=None, mission_outcome='not_finished', stage_history=[], diagnostics=[], tracebacks=[], run_config=None)
        self.trace = None
        self.flush(force=True)

    @staticmethod
    def now(): return datetime.datetime.now(datetime.timezone.utc).isoformat()

    def feed(self, line):
        line = ANSI.sub('', line).rstrip()
        when = self.now()
        self.context.append(dict(time=when, line=line))
        stage = re.search(
            r'\[(WAIT_READY|SETTING_APPROACH_POSE|STARTING_EXPLORATION|EXPLORING|STOPPING_NAVIGATION|'
            r'NAVIGATING_OBJECT|APPROACHING|WAIT_POLICY|GRASPING|RESETTING_GRASP|'
            r'SETTING_CARRY_POSE|CARRYING_HOME|NAVIGATING_BIN|ALIGNING_BIN|DROPPING_IN_BIN|'
            r'REQUESTING_HOME|RETURNING_HOME|DONE|FAILED|RECOVERY_REQUIRED|IDLE)\] '
            r'(?:TRANSITION|INIT|START):', line)
        if stage:
            self.data['current_stage'] = stage[1]
            self.data['stage_history'].append(dict(time=when, stage=stage[1], message=line))
            self.data['stage_history'] = self.data['stage_history'][-200:]
            if stage[1] in ('DONE', 'FAILED'):
                self.data['mission_outcome'] = 'completed' if stage[1] == 'DONE' else 'failed'
            elif stage[1] == 'RECOVERY_REQUIRED':
                self.data['mission_outcome'] = 'recovery_required'
        run = re.search(r'Mission logs: (.*?) \| environment=', line)
        if run:
            config = Path(run[1]) / 'config' / 'mission.yaml'
            try:
                import yaml
                self.data['run_config'] = yaml.safe_load(config.read_text(encoding='utf-8'))
            except Exception as exc:
                self.data['run_config'] = dict(path=str(config), loaded=False, error=str(exc))
        diagnostic = re.search(r'\[(MOTION_NO_PROGRESS|DUPLICATE_CONTROL)\] (\{.*\})', line)
        if diagnostic:
            try:
                evidence = json.loads(diagnostic[2])
            except ValueError:
                evidence = dict(raw=diagnostic[2])
            self.data['diagnostics'].append(
                dict(time=when, kind=diagnostic[1], stage=self.data['current_stage'], evidence=evidence))
            self.data['diagnostics'] = self.data['diagnostics'][-100:]
        if 'Traceback (most recent call last):' in line:
            self.trace = dict(time=when, stage=self.data['current_stage'], lines=[])
            self.data['tracebacks'].append(self.trace)
            self.data['tracebacks'] = self.data['tracebacks'][-10:]
        if self.trace is not None:
            if len(self.trace['lines']) < 80:
                self.trace['lines'].append(line)
            if re.search(r'\b\w*(?:Error|Exception):', line):
                self.trace = None
        level = ('ERROR' if re.search(r'\[(ERROR|FATAL)\]|Traceback|\b\w*(?:Error|Exception):|\[FAILED\]|Goal failed|GRASP_UNCONFIRMED|\bHOME_FAILED\b', line)
                 else 'WARN' if re.search(r'\[(WARN|WARNING)\]|temporarily suppressed', line) else None)
        if level:
            self.data['errors' if level == 'ERROR' else 'warnings'] += 1
            key = re.sub(r'\[\d+\.\d+\]', '[time]', line)
            key = re.sub(r'(?<=-)[0-9]+(?=\])', 'pid', key)
            if diagnostic:
                key = diagnostic[1]
            if key not in self.groups:
                if len(self.groups) >= 200:
                    self.data['dropped_distinct_groups'] += 1
                    return
                self.groups[key] = dict(severity=level, count=0, first_seen=when, last_seen=when, stage=self.data['current_stage'],
                                        first_message=line, last_message=line, explanation=explain(line), context_before=list(self.context), context_after=[])
                self.events.append(self.groups[key])
            item = self.groups[key]
            item['count'] += 1
            item['last_seen'] = when
            item['last_message'] = line
        for item in self.events[-10:]:
            if len(item['context_after']) < 10 and item['last_message'] != line:
                item['context_after'].append(dict(time=when, line=line))

    def flush(self, force=False, exit_code=None):
        if not force and time.monotonic() - self.last_write < 5:
            return
        self.last_write = time.monotonic()
        self.data['updated_at'] = self.now()
        config = self.data.get('run_config') or {}
        if config.get('run_dir'):
            evidence = Path(config['run_dir']) / 'navigation_evidence.json'
            try:
                self.data['navigation_evidence'] = json.loads(evidence.read_text(encoding='utf-8'))
            except (OSError, ValueError):
                pass
            target = Path(config['run_dir']) / 'target_handover_evidence.json'
            try:
                self.data['target_handover_evidence'] = json.loads(
                    target.read_text(encoding='utf-8'))
            except (OSError, ValueError):
                pass
        if exit_code is not None:
            self.data.update(status='finished', exit_code=exit_code, ended_at=self.now())
        self.data['issue_groups'] = self.events
        self.data['recent_context'] = list(self.context)
        payload = json.dumps(self.data, ensure_ascii=False, indent=2)
        for path in (self.path, self.latest):
            tmp = path.with_suffix('.tmp')
            tmp.write_text(payload, encoding='utf-8')
            os.replace(tmp, path)


class Filter:
    def __init__(self, interval=30.):
        self.interval = interval
        self.seen = {}
        self.clock_messages = set()

    def key(self, line):
        clean = ANSI.sub('', line).strip()
        if not re.search(r'\[(WARN|WARNING|ERROR|FATAL)\]', clean):
            return None
        clean = re.sub(r'\[\d+\.\d+\]', '', clean)
        return re.sub(r'(?<![A-Za-z_])-?\d+(?:\.\d+)?', '<n>', clean)

    def accept(self, line, now):
        if ('/clock' in line or 'WAITING_MAP_CLOCK' in line or 'advancing clock' in line) and not re.search(
                r'\[(ERROR|FATAL)\]|Traceback|RuntimeError', line):
            key = self.key(line) or re.sub(r'\d+', '', line.strip())
            if key in self.clock_messages:
                return []
            self.clock_messages.add(key)
            return [line.rstrip('\n')]
        if '[INFO]' in line and ('Passing new path to controller.' in line or 'StaticLayer: Resizing costmap' in line or 'StaticLayer: Resizing static layer' in line):
            return []
        key = self.key(line)
        if key is None:
            return [line.rstrip('\n')]
        if key not in self.seen:
            self.seen[key] = [now, 0, line.strip()]
            return [line.rstrip('\n')]
        self.seen[key][1] += 1
        self.seen[key][2] = line.strip()
        return []

    def summaries(self, now, force=False):
        result = []
        for key, item in self.seen.items():
            last, count, line = item
            if count and (force or now - last >= self.interval):
                result.append(f'[반복 로그 요약] 같은 경고/오류 {count}회: {line}')
                item[0] = now
                item[1] = 0
        return result


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--raw-dir', default='logs/diagnostics')
    p.add_argument('--passthrough', action='store_true')
    p.add_argument('command', nargs=argparse.REMAINDER)
    a = p.parse_args()
    command = a.command[1:] if a.command[:1] == ['--'] else a.command
    if not command:
        p.error('command required')
    root = Path(a.raw_dir).expanduser().resolve()
    folder = root / datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    folder.mkdir(parents=True, exist_ok=False)
    path = folder / 'console.log'
    report = Report(folder, command, path)
    print(f'[원본 전체 로그] {path}', flush=True)
    print(f'[문제 보고서 — 올릴 파일] {report.path}', flush=True)
    print(f'[최신 보고서] {report.latest}', flush=True)
    try:
        child = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                 text=True, encoding='utf-8', errors='replace', start_new_session=True, bufsize=1)
    except OSError as exc:
        report.feed('LaunchError: ' + str(exc))
        report.flush(force=True, exit_code=127)
        raise
    pending = queue.Queue()
    ended = object()
    gate = Filter()

    def read():
        for line in child.stdout:
            pending.put(line)
        pending.put(ended)
    worker = threading.Thread(target=read, daemon=True)
    worker.start()

    def stop(signum, frame):
        if child.poll() is None:
            os.killpg(child.pid, signum)
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    with path.open('w', encoding='utf-8') as raw:
        while True:
            try:
                line = pending.get(timeout=.2)
            except queue.Empty:
                line = None
            if line is ended:
                break
            if line is not None:
                raw.write(line)
                raw.flush()
                report.feed(line)
                for output in ([line.rstrip('\n')] if a.passthrough else gate.accept(line, time.monotonic())):
                    print(output, flush=True)
            report.flush()
            for output in gate.summaries(time.monotonic()):
                print(output, flush=True)
        for output in gate.summaries(time.monotonic(), True):
            print(output, flush=True)
    code = child.wait()
    report.flush(force=True, exit_code=code)
    print(f'[문제 보고서 저장 완료] {report.path}', flush=True)
    sys.exit(code if code >= 0 else 128 - code)


if __name__ == '__main__':
    main()

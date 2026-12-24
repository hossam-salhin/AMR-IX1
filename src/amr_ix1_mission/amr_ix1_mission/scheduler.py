"""YAML mission scheduler with persistence, validation, and missed-schedule policy."""
import copy
import datetime
import os
import yaml

VALID_DAYS = ('mon', 'tue', 'wed', 'thu', 'fri', 'sat', 'sun')
VALID_POLICIES = ('skip', 'run_late')


def validate_schedule_data(data, valid_stations=None):
    """Validate a schedule dict. Returns (clean_dict, error_message)."""
    if not isinstance(data, dict):
        return None, 'Schedule payload must be a JSON/YAML object'

    policy = str(data.get('missed_schedule_policy', 'skip')).strip().lower()
    if policy not in VALID_POLICIES:
        return None, f"missed_schedule_policy must be one of {VALID_POLICIES}, got '{policy}'"

    raw_rounds = data.get('rounds', [])
    if not isinstance(raw_rounds, list):
        return None, "'rounds' must be a list"

    seen = set()
    clean_rounds = []
    for i, r in enumerate(raw_rounds):
        if not isinstance(r, dict):
            return None, f'rounds[{i}] must be an object'
        name = str(r.get('name', '')).strip()
        if not name:
            return None, f'rounds[{i}] missing non-empty name'
        if name in seen:
            return None, f"duplicate round name '{name}'"
        seen.add(name)

        stations = r.get('stations', [])
        if not isinstance(stations, list) or not all(isinstance(s, str) for s in stations):
            return None, f"round '{name}' stations must be a list of strings"
        if valid_stations is not None:
            unknown = [s for s in stations if s not in valid_stations]
            if unknown:
                return None, f"round '{name}' has unknown stations: {unknown}"

        try:
            priority = int(r.get('priority', 1))
        except (TypeError, ValueError):
            return None, f"round '{name}' priority must be an integer"

        enabled = bool(r.get('enabled', False))
        entry = {
            'name': name,
            'stations': list(stations),
            'priority': priority,
            'enabled': enabled,
        }

        has_interval = 'interval_sec' in r and r['interval_sec'] is not None
        has_tod = 'time_of_day' in r and r['time_of_day'] not in (None, '')
        if not has_interval and not has_tod:
            return None, f"round '{name}' needs either interval_sec or time_of_day"

        if has_interval:
            try:
                interval = float(r['interval_sec'])
            except (TypeError, ValueError):
                return None, f"round '{name}' interval_sec must be numeric"
            if interval < 10.0:
                return None, f"round '{name}' interval_sec must be >= 10.0"
            entry['interval_sec'] = interval

        if has_tod:
            tod = str(r['time_of_day']).strip()
            parts = tod.split(':')
            if len(parts) != 2 or not (parts[0].isdigit() and parts[1].isdigit()):
                return None, f"round '{name}' time_of_day must be HH:MM"
            hh, mm = int(parts[0]), int(parts[1])
            if not (0 <= hh <= 23 and 0 <= mm <= 59):
                return None, f"round '{name}' time_of_day out of range"
            entry['time_of_day'] = f'{hh:02d}:{mm:02d}'

            days = r.get('days', list(VALID_DAYS))
            if not isinstance(days, list) or not days:
                return None, f"round '{name}' days must be a non-empty list"
            norm_days = [str(d).strip().lower()[:3] for d in days]
            bad_days = [d for d in norm_days if d not in VALID_DAYS]
            if bad_days:
                return None, f"round '{name}' invalid days: {bad_days}"
            entry['days'] = norm_days

        clean_rounds.append(entry)

    return {'missed_schedule_policy': policy, 'rounds': clean_rounds}, ''


class MissionScheduler:
    """Tracks scheduled rounds, persistence, and next_run timestamps."""

    def __init__(self, default_yaml_path, persist_path, valid_stations=None, policy_override=None):
        self.default_yaml_path = os.path.expanduser(default_yaml_path)
        self.persist_path = os.path.expanduser(persist_path)
        self.valid_stations = set(valid_stations) if valid_stations else None
        self.policy_override = policy_override
        self.data = {'missed_schedule_policy': 'skip', 'rounds': []}
        self.last_run_wall = {}   # round_name -> unix ts
        self.load()

    def load(self):
        path = self.persist_path if os.path.exists(self.persist_path) else self.default_yaml_path
        if not os.path.exists(path):
            return
        with open(path, 'r', encoding='utf-8') as f:
            raw = yaml.safe_load(f) or {}
        if isinstance(raw, dict) and 'last_run_wall' in raw:
            self.last_run_wall = {
                str(k): float(v) for k, v in (raw.get('last_run_wall') or {}).items()
            }
        clean, err = validate_schedule_data(raw, valid_stations=self.valid_stations)
        if clean is not None:
            if self.policy_override in VALID_POLICIES:
                clean['missed_schedule_policy'] = self.policy_override
            self.data = clean
        else:
            raise ValueError(f'Invalid schedule file {path}: {err}')

    def save(self):
        os.makedirs(os.path.dirname(self.persist_path) or '.', exist_ok=True)
        out = copy.deepcopy(self.data)
        out['last_run_wall'] = dict(self.last_run_wall)
        tmp = self.persist_path + '.tmp'
        with open(tmp, 'w', encoding='utf-8') as f:
            yaml.safe_dump(out, f, sort_keys=False)
        os.replace(tmp, self.persist_path)

    def apply_update(self, payload):
        clean, err = validate_schedule_data(payload, valid_stations=self.valid_stations)
        if clean is None:
            return False, err
        self.data = clean
        self.save()
        return True, ''

    def mark_started(self, round_name, now_dt=None):
        now_dt = now_dt or datetime.datetime.now()
        self.last_run_wall[round_name] = now_dt.timestamp()
        self.save()

    def _next_tod(self, r, now_dt):
        hh, mm = map(int, r['time_of_day'].split(':'))
        allowed = set(r.get('days', VALID_DAYS))
        for offset in range(0, 8):
            cand = (now_dt + datetime.timedelta(days=offset)).replace(
                hour=hh, minute=mm, second=0, microsecond=0
            )
            day_key = VALID_DAYS[cand.weekday()]
            if day_key in allowed and cand >= now_dt:
                return cand
        return None

    def next_run_info(self, now_dt=None):
        now_dt = now_dt or datetime.datetime.now()
        best = None
        for r in self.data['rounds']:
            if not r.get('enabled'):
                continue
            cand = None
            if 'interval_sec' in r:
                last = self.last_run_wall.get(r['name'])
                if last is None:
                    cand = now_dt
                else:
                    cand = datetime.datetime.fromtimestamp(last + float(r['interval_sec']))
                    if cand < now_dt:
                        cand = now_dt
            elif 'time_of_day' in r:
                cand = self._next_tod(r, now_dt)
            if cand is not None:
                item = (cand, -int(r.get('priority', 1)), r['name'])
                if best is None or item < best:
                    best = item
        if best is None:
            return None
        return best[0].strftime('%Y-%m-%dT%H:%M:%S')

    def due_round(self, now_dt=None):
        now_dt = now_dt or datetime.datetime.now()
        now_ts = now_dt.timestamp()
        policy = self.data.get('missed_schedule_policy', 'skip')
        candidates = []

        for r in self.data['rounds']:
            if not r.get('enabled'):
                continue
            name = r['name']
            last = self.last_run_wall.get(name)
            if 'interval_sec' in r:
                interval = float(r['interval_sec'])
                if last is None or (now_ts - last) >= interval:
                    candidates.append((int(r.get('priority', 1)), r))
            elif 'time_of_day' in r:
                hh, mm = map(int, r['time_of_day'].split(':'))
                day_key = VALID_DAYS[now_dt.weekday()]
                if day_key not in r.get('days', VALID_DAYS):
                    continue
                target = now_dt.replace(hour=hh, minute=mm, second=0, microsecond=0)
                if last is not None and last >= target.timestamp():
                    continue
                late_sec = (now_dt - target).total_seconds()
                if 0.0 <= late_sec <= 60.0:
                    candidates.append((int(r.get('priority', 1)), r))
                elif late_sec > 60.0 and policy == 'run_late':
                    candidates.append((int(r.get('priority', 1)), r))

        if not candidates:
            return None
        candidates.sort(key=lambda x: x[0], reverse=True)
        return candidates[0][1]

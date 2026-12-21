from pathlib import Path

CHANNEL_COUNT = 16
INITIAL_CHANNELS = [1500, 1500, 1000, 1500] + [1000] * 12
CHANNEL_NAMES = {"roll": 0, "pitch": 1, "thr": 2, "yaw": 3, "arm": 4, "angle": 5}
CHANNEL_NAMES.update({f"aux{i}": 3 + i for i in range(1, 13)})
CHANNEL_NAMES.update({f"ch{i}": i - 1 for i in range(1, CHANNEL_COUNT + 1)})
VALUE_NAMES = {"lo": 1000, "mid": 1500, "hi": 2000}


class ScenarioError(ValueError):
    pass


def _smoothstep(x):
    return x * x * (3 - 2 * x)


def _linear(x):
    return x


TRANSITIONS = {"lin": _linear, "smooth": _smoothstep}


class Stage:
    def __init__(self, start, duration, changes):
        self.start = start
        self.duration = duration
        self.changes = (
            changes  # channel index -> (target, shape function, transition time)
        )


class Scenario:
    """Stages of RC channel changes, a channel not listed in a stage keeps its value."""

    def __init__(self, stages):
        self.stages = stages
        self.duration = stages[-1].start + stages[-1].duration if stages else 0.0
        self._before = []
        state = list(INITIAL_CHANNELS)
        for stage in stages:
            self._before.append(list(state))
            for ch, (target, _, _) in stage.changes.items():
                state[ch] = target

    def channels(self, t):
        index = len(self.stages) - 1
        for i, stage in enumerate(self.stages):
            if t < stage.start + stage.duration:
                index = i
                break
        stage = self.stages[index]
        ch = list(self._before[index])
        elapsed = t - stage.start
        for i, (target, shape, span) in stage.changes.items():
            if span <= 0 or elapsed >= span:
                ch[i] = target
            elif elapsed > 0:
                ch[i] = round(ch[i] + (target - ch[i]) * shape(elapsed / span))
        return ch


def _parse_value(text):
    if text in VALUE_NAMES:
        return VALUE_NAMES[text]
    try:
        value = int(text)
    except ValueError:
        raise ScenarioError(f"invalid value '{text}'") from None
    if not 1000 <= value <= 2000:
        raise ScenarioError(f"value {value} out of range 1000..2000")
    return value


def _parse_transition(text):
    mode, _, span = text.rpartition(":")
    mode = mode or "lin"
    if mode not in TRANSITIONS:
        raise ScenarioError(
            f"unknown transition '{mode}', expected one of: {', '.join(TRANSITIONS)}"
        )
    try:
        seconds = float(span)
    except ValueError:
        raise ScenarioError(f"invalid transition time '{span}'") from None
    if seconds <= 0:
        raise ScenarioError("transition time must be positive")
    return TRANSITIONS[mode], seconds


def parse_scenario(text):
    stages = []
    start = 0.0
    for number, raw in enumerate(text.splitlines(), 1):
        line = raw.split("#", 1)[0].split()
        if not line:
            continue
        try:
            try:
                duration = float(line[0])
            except ValueError:
                raise ScenarioError(f"invalid duration '{line[0]}'") from None
            if duration <= 0:
                raise ScenarioError("duration must be positive")
            changes = {}
            for item in line[1:]:
                name, sep, rest = item.partition("=")
                if not sep or name not in CHANNEL_NAMES:
                    raise ScenarioError(f"invalid channel assignment '{item}'")
                ch = CHANNEL_NAMES[name]
                if ch in changes:
                    raise ScenarioError(f"channel '{name}' set twice")
                value, _, transition = rest.partition("~")
                shape, span = (
                    _parse_transition(transition) if transition else (_linear, 0.0)
                )
                if span > duration:
                    raise ScenarioError(
                        f"transition of '{name}' is longer than the stage"
                    )
                changes[ch] = (_parse_value(value), shape, span)
        except ScenarioError as e:
            raise ScenarioError(f"line {number}: {e}") from None
        stages.append(Stage(start, duration, changes))
        start += duration
    if not stages:
        raise ScenarioError("scenario is empty")
    return Scenario(stages)


def load_scenario(path):
    try:
        return parse_scenario(Path(path).read_text())
    except OSError as e:
        raise ScenarioError(str(e)) from None
    except ScenarioError as e:
        raise ScenarioError(f"{path}: {e}") from None

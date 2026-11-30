"""btt: Booster Tournament Toolkit command line. Run `btt COMPONENT COMMAND -h` for a command's flags."""
import importlib
import sys

# (component, command): (module, help, pass the command name on as the first argument)
COMMANDS = {
    ('replay', 'list'): ('btt.replay.api', 'finished public matches from the Booster API', True),
    ('replay', 'fetch'): ('btt.replay.api', 'download one replay by match id (or latest)', True),
    ('replay', 'events'): ('btt.replay.events', 'touches, kicks, passes, restarts, goals, shots, keeper and support review', False),
    ('replay', 'heatmap'): ('btt.replay.heatmap', 'field-robot positions while defending', False),
    ('replay', 'clip'): ('btt.replay.clip', 'top-down mp4 clips with caption cards', False),
    ('replay', 'frames'): ('btt.replay.frames', 'positions as text inside clock windows', False),
    ('replay', 'restarts'): ('btt.replay.restarts', 'restart styles table from events JSON files', False),
    ('replay', 'synth'): ('btt.replay.synth', 'write a small scripted demo replay', False),
    ('injector', 'setup'): ('btt.injector.setup', 'patch your own sim install for scene injection', False),
    ('injector', 'scenes'): ('btt.injector.scenes', 'scene files from real replay moments', False),
    ('injector', 'run'): ('btt.injector.queue', 'run scene files through your match command', False),
    ('injector', 'grade'): ('btt.injector.grade', 'one JSON row per trial from gym.jsonl logs', False),
    ('injector', 'table'): ('btt.injector.table', 'outcome rates per scene and variant', False),
    ('surrogate', 'run'): ('btt.surrogate.run', 'full 2D surrogate matches between two teams', False),
    ('surrogate', 'calibrate'): ('btt.surrogate.calibrate', 'measure walk, roll and kick constants from replays', False),
    ('behaviour', 'labels'): ('btt.behaviour.labels', 'per-robot decision labels of an agent on real frames (open loop)', False),
    ('behaviour', 'review'): ('btt.behaviour.review', 'rubric detectors over one game, with or without labels', False),
    ('behaviour', 'cases'): ('btt.behaviour.cases', 'case suite of real moments with the expected behaviour', False),
    ('behaviour', 'check'): ('btt.behaviour.check', 'grade agents open loop on every case', False),
    ('behaviour', 'audit'): ('btt.behaviour.audit', 'per-robot state errors from labels', False),
}


def usage():
    lines = [__doc__, '', 'commands:']
    for (c, n), (_, h, _) in COMMANDS.items():
        lines.append(f'  btt {c} {n:10s} {h}')
    lines.append('  btt selfcheck           run every component self-check')
    return '\n'.join(lines)


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if not argv or argv[0] in ('-h', '--help'):
        print(usage())
        return 0
    if argv[0] == 'selfcheck':
        from .selfcheck import main as run
        return run(argv[1:])
    if len(argv) < 2 or (argv[0], argv[1]) not in COMMANDS:
        print(usage(), file=sys.stderr)
        return 2
    mod, _, keep = COMMANDS[argv[0], argv[1]]
    rc = importlib.import_module(mod).main(argv[1:] if keep else argv[2:])
    return rc or 0


if __name__ == '__main__':
    sys.exit(main())

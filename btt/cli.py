"""btt: Booster Tournament Toolkit command line. Run `btt COMPONENT COMMAND -h` for a command's flags."""
import importlib
import sys

# (component, command): (module, help, pass the command name on as the first argument)
COMMANDS = {
    ('lens', 'list'): ('btt.lens.api', 'finished public matches from the Booster API', True),
    ('lens', 'fetch'): ('btt.lens.api', 'download one replay by match id (or latest)', True),
    ('lens', 'events'): ('btt.lens.events', 'touches, kicks, passes, restarts, goals, shots, keeper and support review', False),
    ('lens', 'heatmap'): ('btt.lens.heatmap', 'field-robot positions while defending', False),
    ('lens', 'clip'): ('btt.lens.clip', 'top-down mp4 clips with caption cards', False),
    ('lens', 'frames'): ('btt.lens.frames', 'positions as text inside clock windows', False),
    ('lens', 'restarts'): ('btt.lens.restarts', 'restart styles table from events JSON files', False),
    ('lens', 'synth'): ('btt.lens.synth', 'write a small scripted demo replay', False),
    ('rewind', 'setup'): ('btt.rewind.setup', 'patch your own sim install for scene injection', False),
    ('rewind', 'scenes'): ('btt.rewind.scenes', 'scene files from real replay moments', False),
    ('rewind', 'run'): ('btt.rewind.queue', 'run scene files through your match command', False),
    ('rewind', 'grade'): ('btt.rewind.grade', 'one JSON row per trial from gym.jsonl logs', False),
    ('rewind', 'table'): ('btt.rewind.table', 'outcome rates per scene and variant', False),
    ('pitch', 'run'): ('btt.pitch.run', 'full 2D surrogate matches between two teams', False),
    ('pitch', 'calibrate'): ('btt.pitch.calibrate', 'measure walk, roll and kick constants from replays', False),
    ('grill', 'labels'): ('btt.grill.labels', 'per-robot decision labels of an agent on real frames (open loop)', False),
    ('grill', 'review'): ('btt.grill.review', 'rubric detectors over one game, with or without labels', False),
    ('grill', 'cases'): ('btt.grill.cases', 'case suite of real moments with the expected behaviour', False),
    ('grill', 'check'): ('btt.grill.check', 'grade agents open loop on every case', False),
    ('grill', 'audit'): ('btt.grill.audit', 'per-robot state errors from labels', False),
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

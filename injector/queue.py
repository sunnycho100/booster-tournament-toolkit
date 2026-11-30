"""Run every scene chunk through your own match command, a few at a time.

  btt injector run CHUNK_DIR --cmd 'bash my_match.sh {scene} {name}' [--parallel 1] [--dry-run]

Each chunk_NN.json in CHUNK_DIR is run once: {scene} becomes the chunk file's absolute path, {name} its name without
.json, {patch} the --patch folder. Your command starts the sim with the three mounts that btt injector setup printed
(the scene file at /gym/scene.json) and both teams, and returns when the sim's result folder has gym_done. A finished
chunk is renamed done_NN.json, so a stopped queue resumes where it was. Output and exit codes go to CHUNK_DIR/run.log."""
import argparse
import glob
import os
import subprocess
import time


def main(argv=None):
    ap = argparse.ArgumentParser(prog="btt injector run", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("chunks")
    ap.add_argument("--cmd", required=True)
    ap.add_argument("--patch", default="")
    ap.add_argument("--parallel", type=int, default=1)
    ap.add_argument("--dry-run", action="store_true")
    o = ap.parse_args(argv)
    todo = sorted(glob.glob(os.path.join(o.chunks, "chunk_*.json")))
    log = open(os.path.join(o.chunks, "run.log"), "a")
    running = []
    for f in todo:
        name = os.path.basename(f)[:-5]
        cmd = o.cmd.format(scene=os.path.abspath(f), name=name, patch=os.path.abspath(o.patch) if o.patch else "")
        if o.dry_run:
            print(cmd)
            continue
        while len(running) >= o.parallel:
            running = [(p, g, n) for p, g, n in running if not _finish(p, g, n, log)]
            time.sleep(0.5)
        log.write(f"{time.strftime('%H:%M:%S')} start {name}: {cmd}\n"); log.flush()
        running.append((subprocess.Popen(cmd, shell=True, stdout=log, stderr=subprocess.STDOUT), f, name))
    while running:
        running = [(p, g, n) for p, g, n in running if not _finish(p, g, n, log)]
        time.sleep(0.5)


def _finish(p, f, name, log):
    if p.poll() is None:
        return False
    log.write(f"{time.strftime('%H:%M:%S')} finished {name} rc {p.returncode}\n"); log.flush()
    if p.returncode == 0:
        os.replace(f, os.path.join(os.path.dirname(f), "done_" + os.path.basename(f)[len("chunk_"):]))
    print(name, "rc", p.returncode, flush=True)
    return True


if __name__ == "__main__":
    main()

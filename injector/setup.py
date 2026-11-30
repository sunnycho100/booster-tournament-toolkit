"""Prepare your own Booster sim install for scene injection. Nothing of Booster's is shipped: this reads the
service.py inside your sim image (or a copy you extracted), patches it, and writes the two files to mount.

  btt injector setup --image YOUR_SIM_IMAGE --out PATCH_DIR
  btt injector setup --service-file service.py --out PATCH_DIR      (no docker: patch a file you copied out)

Writes PATCH_DIR/service.py (patched) and PATCH_DIR/gym.py, then prints the docker volume flags to add to the sim
container of your match command. The scene file goes to /gym/scene.json and the trial log lands in the sim's
result directory as gym.jsonl."""
import argparse
import os
import shutil
import subprocess

from .patch import patch

GC = "/usr/local/booster_robot/booster_robocup_sim/extensions/game_control"


def mounts(patch_dir, scene="SCENE.json", gc=GC):
    p = os.path.abspath(patch_dir)
    return [f'-v "{p}/service.py:{gc}/service.py:ro"', f'-v "{p}/gym.py:{gc}/gym.py:ro"', f'-v "{scene}:/gym/scene.json:ro"']


def main(argv=None):
    ap = argparse.ArgumentParser(prog="btt injector setup", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--image", help="your sim docker image (read with docker run --network none --entrypoint cat)")
    g.add_argument("--service-file", help="a copy of the sim's extensions/game_control/service.py")
    ap.add_argument("--out", required=True)
    ap.add_argument("--gc-dir", default=GC, help="game_control folder inside the image")
    ap.add_argument("--sudo", action="store_true", help="run docker with sudo")
    o = ap.parse_args(argv)
    if o.image:
        cmd = (["sudo"] if o.sudo else []) + ["docker", "run", "--rm", "--network", "none", "--entrypoint", "cat", o.image, f"{o.gc_dir}/service.py"]
        src = subprocess.run(cmd, check=True, capture_output=True, text=True).stdout
    else:
        src = open(o.service_file).read()
    os.makedirs(o.out, exist_ok=True)
    open(os.path.join(o.out, "service_orig.py"), "w").write(src)
    open(os.path.join(o.out, "service.py"), "w").write(patch(src))
    shutil.copy(os.path.join(os.path.dirname(os.path.abspath(__file__)), "gym.py"), os.path.join(o.out, "gym.py"))
    print(f"patched service.py and gym.py in {o.out}. Add to the sim container's docker run:")
    print("  " + " \\\n  ".join(mounts(o.out, gc=o.gc_dir)))


if __name__ == "__main__":
    main()

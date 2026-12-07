"""Verify the SolidCore source vendored by the pinned SolidCraft submodule."""

import argparse
import json
from pathlib import Path
import subprocess
import tempfile


ROOT = Path(__file__).resolve().parents[1]
SOLIDCRAFT = ROOT / "externals" / "solidcraft"
CHECKOUT = SOLIDCRAFT / "solidcore"
LEGACY_CHECKOUT = ROOT / ".reference" / "solidcore-legacy"


def read_pin():
    return json.loads((ROOT / "solidcore-pin.json").read_text(encoding="utf-8"))


def pinned_source(*, require_clean):
    pin = read_pin()
    if not CHECKOUT.is_dir():
        raise ValueError("Initialize the SolidCraft submodule to access the pinned SolidCore source")

    def git(*args):
        return subprocess.check_output(["git", "-C", SOLIDCRAFT, *args], text=True).strip()

    gitlink = subprocess.check_output(
        ["git", "-C", ROOT, "rev-parse", ":externals/solidcraft"], text=True
    ).strip()
    if gitlink != pin["solidcraftCommit"] or git("rev-parse", "HEAD") != gitlink:
        raise ValueError("The SolidCraft index and checkout must match the reference pin")
    if git("rev-parse", "HEAD:solidcore") != pin["sourceTree"]:
        raise ValueError("The vendored SolidCore tree does not match the reference pin")
    if require_clean and git("status", "--porcelain", "--untracked-files=all", "--", "solidcore/"):
        raise ValueError("The vendored SolidCore source must be clean")
    return pin


def validate_legacy(pin, checkout=LEGACY_CHECKOUT):
    if not (checkout / ".git").exists():
        raise ValueError("Prepare the historical reference with python build/solidcore_source.py --prepare-legacy")
    command = ["git", "-C", checkout]
    actual = subprocess.check_output([*command, "rev-parse", "HEAD"], text=True).strip()
    dirty = subprocess.check_output([*command, "status", "--porcelain"], text=True)
    if actual != pin["legacyFixtureCommit"] or dirty:
        raise ValueError("The historical SolidCore checkout must be clean and match the legacy fixture commit")


def prepare_legacy(pin):
    if LEGACY_CHECKOUT.exists():
        validate_legacy(pin)
        return

    LEGACY_CHECKOUT.parent.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(dir=LEGACY_CHECKOUT.parent) as directory:
        checkout = Path(directory) / "checkout"
        subprocess.run(["git", "init", "--quiet", checkout], check=True)
        command = ["git", "-C", checkout]
        subprocess.run([*command, "fetch", "--quiet", "--depth=1", pin["repository"], pin["legacyFixtureCommit"]], check=True)
        subprocess.run([*command, "checkout", "--quiet", "--detach", "FETCH_HEAD"], check=True)
        validate_legacy(pin, checkout)
        try:
            checkout.rename(LEGACY_CHECKOUT)
        except OSError:
            # Another process may have prepared the reference concurrently.
            if not LEGACY_CHECKOUT.exists():
                raise
            validate_legacy(pin)


def main():
    parser = argparse.ArgumentParser(description="Prepare the pinned historical SolidCore reference.")
    parser.add_argument("--prepare-legacy", action="store_true", required=True)
    parser.parse_args()
    pin = read_pin()
    prepare_legacy(pin)
    print(f"Historical SolidCore reference: {pin['legacyFixtureCommit']} ({LEGACY_CHECKOUT})")


if __name__ == "__main__":
    main()

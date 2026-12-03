"""Upload assets/<name>/ as the archive package isaac-example-<name>, so a machine config can name it.

    uv run python scripts/upload_assets.py gantry 0.0.3 --org-id <your org id>

Needs the viam CLI, logged in. Upload the version ASSETS lists in scripts/build_configs.py for that asset. With
--org-id, regenerate the configs afterwards so they point at your organization:

    ISAAC_EXAMPLES_ASSET_ORG=<your org id> uv run python scripts/build_configs.py

Without --org-id the upload goes to the Education organization (maintainers). After a maintainer uploads a new
version, set ASSETS["<name>"] in scripts/build_configs.py to it and regenerate.
"""

import argparse
import subprocess
import sys
import tarfile
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
from build_configs import ASSETS, DEFAULT_ASSET_ORG  # noqa: E402


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("name", help="a folder under assets/")
    parser.add_argument("version")
    parser.add_argument("--org-id", default=DEFAULT_ASSET_ORG)
    args = parser.parse_args()
    folder = ROOT / "assets" / args.name
    if not folder.is_dir():
        sys.exit(f"no folder {folder}")
    scratch = ROOT / ".scratch"  # gitignored; never the system temp directory
    scratch.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(dir=scratch) as tmp:
        archive = Path(tmp) / f"{args.name}.tar.gz"
        with tarfile.open(archive, "w:gz") as tar:
            for path in sorted(folder.rglob("*")):
                if path.is_file():
                    tar.add(path, arcname=str(path.relative_to(folder)))
        subprocess.run(
            ["viam", "packages", "upload", "--org-id", args.org_id, "--name", f"isaac-example-{args.name}",
             "--version", args.version, "--type", "archive", "--path", str(archive)],
            check=True,
        )
    print(f"uploaded isaac-example-{args.name} {args.version} to organization {args.org_id}")
    if args.org_id != DEFAULT_ASSET_ORG:
        print(f"now regenerate the configs so they read it:\n  ISAAC_EXAMPLES_ASSET_ORG={args.org_id} "
              "uv run python scripts/build_configs.py")
        if ASSETS.get(args.name) != args.version:
            print(f"note: the configs name {args.name} version {ASSETS.get(args.name)}, not {args.version}")
    else:
        print(f"maintainers: set ASSETS[{args.name!r}] = {args.version!r} in scripts/build_configs.py and regenerate")


if __name__ == "__main__":
    main()

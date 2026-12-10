"""Upload assets/<name>/ as the archive package (File) that scripts/build_configs.py maps it to.

    uv run python scripts/upload_assets.py gantry 0.0.3 --org-id <your org id>

<name> is gantry, rail or tiago; ASSETS in scripts/build_configs.py maps it to a File name (isaac-gantry-urdf,
isaac-floor-rail-urdf, isaac-tiago-dual-urdf) and version. The upload creates that File, or adds a version to it,
in the organization; it is listed in the Viam app under Fleet > Files. The Files page's "Create files" is the
browser alternative for single-file assets (gantry, rail): select the .urdf file itself and name the File as above.
The browser keeps a dropped folder's top folder in the path (tiago/tiago.urdf), so tiago must be uploaded with this
script.

Needs the viam CLI, logged in. Upload the version ASSETS lists for that asset. With --org-id, regenerate the
configs afterwards so they point at your organization:

    ISAAC_EXAMPLES_ASSET_ORG=<your org id> uv run python scripts/build_configs.py

Without --org-id the upload goes to the Education organization (maintainers). After a maintainer uploads a new
version, set it in ASSETS in scripts/build_configs.py and regenerate.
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
    parser.add_argument("name", help="an asset folder under assets/: " + ", ".join(ASSETS))
    parser.add_argument("version")
    parser.add_argument("--org-id", default=DEFAULT_ASSET_ORG)
    args = parser.parse_args()
    if args.name not in ASSETS:
        sys.exit(f"unknown asset {args.name!r}; choose one of: {', '.join(ASSETS)}")
    file_name = ASSETS[args.name][0]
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
            ["viam", "packages", "upload", "--org-id", args.org_id, "--name", file_name,
             "--version", args.version, "--type", "archive", "--path", str(archive)],
            check=True,
        )
    print(f"uploaded {file_name} {args.version} to organization {args.org_id}")
    if args.org_id != DEFAULT_ASSET_ORG:
        print(f"now regenerate the configs so they read it:\n  ISAAC_EXAMPLES_ASSET_ORG={args.org_id} "
              "uv run python scripts/build_configs.py")
        if ASSETS[args.name][1] != args.version:
            print(f"note: the configs name {file_name} version {ASSETS[args.name][1]}, not {args.version}")
    else:
        print(f"maintainers: set the version of ASSETS[{args.name!r}] to {args.version!r} in scripts/build_configs.py and regenerate")


if __name__ == "__main__":
    main()

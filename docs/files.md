# Robot files (Files)

Three cells load a robot from a URDF in [`assets/`](../assets/): the gantry (gantry-sort), the floor rail
(rail-tending) and TIAGo (tiago-pick). Isaac's URDF importer reads local files only, so each URDF reaches the
machine as a File: an archive package that the Viam app lists under Fleet > Files, with a name and versions. The
machine downloads the File and unpacks it into a folder.

The configs use these Files in the Education organization (`e497f37c-0f94-45d3-9ed8-abee2497fc07`). Other
organizations cannot read them today, so outside the Education organization you upload your own copy and
regenerate the config, as below.

| Asset folder | File | Version | Used by |
|---|---|---|---|
| `assets/gantry` | `isaac-gantry-urdf` | 0.0.3 | gantry-sort |
| `assets/rail` | `isaac-floor-rail-urdf` | 0.0.1 | rail-tending |
| `assets/tiago` | `isaac-tiago-dual-urdf` | 0.0.4 | tiago-pick |

## How a config names a File

A config names a File twice. Its `packages` entry has `"name": "isaac-gantry-urdf"`, `"type": "archive"`, the
`"package"` (`<org id>/isaac-gantry-urdf`) and the version. The arm's `usd_path` then points into the unpacked
folder with `${packages.archive.isaac-gantry-urdf}/gantry.urdf`. The `archive` part is required: a bare
`${packages.NAME}` means an ML model package. The placeholder's NAME must equal the packages entry's `name`; these
configs use the File's name for both. URDF meshes resolve relative to the URDF.

## Use your own organization

1. Upload. For `gantry` and `rail`, each a single `.urdf` file, you can use the Viam app (Fleet > Files > Create
   files: select the `.urdf` file itself, not its folder, name the File as in the table and give it the version).
   The app keeps a dropped folder's top folder in the path, so `tiago` (which has a `meshes/` subfolder) must use
   the script. The script needs the [`viam` CLI](https://docs.viam.com/dev/tools/cli/) logged in (`viam login`;
   `viam organizations list` shows your organization ID):

   ```sh
   uv run python scripts/upload_assets.py gantry 0.0.3 --org-id <your org id>
   ```

   The script takes `gantry`, `rail` or `tiago` and creates or updates the File of that name.
2. Regenerate the configs so they point at your organization, then paste the regenerated JSON:

   ```sh
   ISAAC_EXAMPLES_ASSET_ORG=<your org id> uv run python scripts/build_configs.py
   ```

   `build_configs.py --check` ignores the variable and compares against the Education organization.

If you skip this, the config's package cannot be downloaded: the module cannot find the URDF, and that cell fails
to build. The other cells are unaffected.

## For maintainers

`ASSETS`, `asset()` and `asset_path()` in `scripts/build_configs.py` are the only places in the config generator
that name the Files. After uploading a new version, set it in `ASSETS` and regenerate.

# Development

## Mirrored collision meshes

V1 arm collisions and V2 arm and gripper collisions use pre-mirrored STL files as a temporary
workaround for [MuJoCo #3604](https://github.com/google-deepmind/mujoco/issues/3604).
Negative mesh scale can produce inward convex polygon normals and incorrect
contacts. All V1/V2 collision assets load with positive scale.
Arm visual mesh definitions retain their original files and scales.

V1 fingers share `finger.stl`; the opposing finger geometry is rotated 180
degrees around Z instead of using a mirrored mesh.

Regenerate the `_left` assets after updating their original meshes:

```bash
python dev/mirror_meshes.py
```

The script reflects vertices and normals across Y=0 and reverses triangle
winding. Joint/control parameters retain their existing definitions.

## How to release

1. Update `project.version` in `pyproject.toml` in a pull request and merge it into `master` after CI passes.
2. In a clone whose `origin` is `git@github.com:enactic/openarm_mujoco.git`, fetch and check out that merge commit.
3. Set `VERSION` to the merged version and run the tag step from that checkout:

   ```bash
   RELEASE_PULL=no RELEASE_BUMP_VERSION=no dev/release.sh "${VERSION:?set VERSION to the merged version}"
   ```

The tag triggers the [Package workflow](../.github/workflows/package.yaml). Verify the
[GitHub Release](https://github.com/enactic/openarm_mujoco/releases) and the
[PyPI release](https://pypi.org/project/openarm-mujoco/) when it completes.

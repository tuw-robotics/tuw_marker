# Development notes

## marker_visualization is not released yet

`marker_visualization` needs MathGL (`libmgl-dev`), which has no rosdep key in ros/rosdistro yet.
Without the key, bloom and the ROS buildfarm cannot resolve the dependency, so the package is held back
on the release branches.

| Branch | marker_visualization |
|---|---|
| `lyrical`, `rolling` | not released: `marker_visualization/COLCON_IGNORE`, and the metapackage `tuw_marker` has no `exec_depend` on it |
| `rolling-devel` (development branch for lyrical and rolling) | active, built and tested |

`COLCON_IGNORE` hides the package from colcon and from bloom alike (bloom finds packages with catkin_pkg, which
skips `AMENT_IGNORE`, `CATKIN_IGNORE` and `COLCON_IGNORE`).

When merging `rolling-devel` into the release branches `lyrical` and `rolling`, keep the commit that adds `COLCON_IGNORE` and
removes the `exec_depend`.

### Until the rosdep key exists

- PR https://github.com/ros/rosdistro/pull/56346 adds the key `libmgl-dev` to `rosdep/base.yaml`.
- Locally, install it with `sudo apt-get install libmgl-dev`, or define the key in a local rosdep source
  (a yaml file listed in `/etc/ros/rosdep/sources.list.d/`) so that `rosdep install` picks it up.

### After the rosdistro PR is merged

On `lyrical` and `rolling`:

1. Delete `marker_visualization/COLCON_IGNORE`.
2. Add `<exec_depend>marker_visualization</exec_depend>` to `tuw_marker/package.xml` again.
3. Build and test, then release a new version with bloom.

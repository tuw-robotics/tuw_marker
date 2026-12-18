^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package marker_server
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

1.0.0 (2026-12-18)
------------------
* initial release, formerly tuw_marker in tuw_robotics
* node marker_server: publishes the known markers of a YAML file as MarkerWithCovarianceArray on marker/map
* library marker_server::markers_hdl to read markers files and find markers by id
* optional roll and pitch per marker, covariance per file or per marker
* example marker map playground-180x300.yml and demo.launch.py with RViz2
* Contributors: Markus Bader

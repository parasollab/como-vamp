# CoMotion VAMP Fork Changes

This fork is based on VAMP `main` at commit
`0da2531e75b5a03e87e9b14092e642fce3569eda`.

Changes made by Parasol Lab at the University of Illinois Urbana-Champaign for
CoMotion include:

- CMake install/export adjustments so VAMP can be built as a bundled dependency
  through the CoMotion OMPL fork.
- Local CPM bootstrap support, including vendored `cmake/CPM.cmake` version
  0.40.1 with its embedded MIT license notice.
- Cylinder environment-collision support.
- A Planar3 robot model used by CoMotion benchmark workloads.
- Corrected Panda link 5 visual mesh and material resources used by the
  CoMotion path viewer.

The fork remains distributed under the Apache License 2.0 in `LICENSE.txt`.

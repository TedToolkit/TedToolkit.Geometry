<!-- SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved. -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Geometry and topology

This guide adapts the [SMLib overview](https://github.com/NVIDIA-Omniverse/usd-brep/blob/9701dd0cf4b8f4fe379290b3032e9407deb220df/.agents/docs/OVERVIEW.md)
and [topology notes](https://github.com/NVIDIA-Omniverse/usd-brep/blob/9701dd0cf4b8f4fe379290b3032e9407deb220df/.agents/operations/dev_topology.md)
for Geometry. Consult the [porting plan](porting/README.md) for implementation status.

## Parametric geometry

A curve maps one parameter to a point. A surface maps an ordered pair `(u, v)` to a point.
Analytic representations keep their defining data, such as a plane frame or a cylinder's
axis and radius. A B-spline uses a degree, a knot vector, and control points for each
parameter direction. A NURBS representation adds a weight at each control point.

Derivatives are taken with respect to the supplied parameters. A first derivative gives
both direction and rate. A stationary point has a zero derivative. At a knot where the
two one-sided derivatives differ, the evaluator's span convention determines the result.
The cross product of surface partial derivatives describes the local surface orientation
where those derivatives are linearly independent.

## Boundary representation

A B-rep connects geometric entities through topology. A vertex has a position, an edge
has a curve or a degenerate representation, and a face refers to a supporting surface.
Faces form shells, and the kernel uses regions to describe portions of space as well as
their boundaries. A topology entity can have several oriented uses. Those uses carry
incidence, traversal direction, and the face-side placement of a boundary.

A trim loop restricts the parameter-space region of its face. The same edge can have
different parameter-space curves on its adjacent faces. At a periodic seam it can have
two uses on one face, with distinct placements in that face's parameter domain.
Validation checks connectivity and orientation as well as agreement between the 3D
edge, each face-side curve, and the corresponding vertices within the applicable
local tolerances.

## Tessellation

Meshing samples B-rep geometry into triangles under geometric controls such as chord
deviation, angle, and edge length. A tessellator returns positions, indices, and
association with source topology as geometry data. Applications decide how to display
or otherwise consume those data.

## Error and tolerance contracts

Each operation defines the meaning of its tolerances. A length tolerance has units of
the model coordinates. Parameter, angle, and comparison tolerances express different
quantities. Ported operations document their supported inputs, the observables compared
with SMLib, and any deliberate differences in failure behavior.

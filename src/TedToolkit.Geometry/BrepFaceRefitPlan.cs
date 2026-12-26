// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/surface_cvs/edit.rs::FaceRebuild.

namespace TedToolkit.Geometry;

/// <summary>Requests a new polynomial spline space on one face of a boundary representation.</summary>
/// <param name="Face">The original face ID in the body to edit.</param>
/// <param name="DegreeU">The U degree of the result, from one through 17.</param>
/// <param name="DegreeV">The V degree of the result, from one through 17.</param>
/// <param name="SpansU">The positive U span count. Degree plus span count cannot exceed 4096.</param>
/// <param name="SpansV">The positive V span count. Degree plus span count cannot exceed 4096.</param>
public readonly record struct BrepFaceRefitPlan(BrepFaceId Face, int DegreeU, int DegreeV, int SpansU, int SpansV);

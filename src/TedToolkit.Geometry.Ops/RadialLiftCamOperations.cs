// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/cam.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry.Ops;

/// <summary>Plans radial lift cams through the managed geometry kernel.</summary>
public static class RadialLiftCamOperations
{
    /// <inheritdoc cref="RadialLiftCam.TryPlan"/>
    public static bool TryPlan(CamSpecification specification, [NotNullWhen(true)] out CamPlan? plan, out CamRefusal refusal) =>
        RadialLiftCam.TryPlan(specification, out plan, out refusal);
}

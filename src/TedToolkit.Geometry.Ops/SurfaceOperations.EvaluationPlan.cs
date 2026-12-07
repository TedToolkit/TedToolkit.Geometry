// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/face_surface.rs::{eval_surface,chart_parameters}.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class SurfaceOperations
{
    /// <summary>Builds the exact evaluation plan for a portable surface definition.</summary>
    /// <param name="surface">The original surface definition.</param>
    /// <param name="modeledDomain">The authored rectangle. Its V interval supplies cylinder and cone heights.</param>
    /// <returns>The evaluator, forward and inverse coordinate maps, and qualified parameter query.</returns>
    /// <inheritdoc cref="SurfaceConverter.ToKernel" path="/exception"/>
    /// <inheritdoc cref="SurfaceEvaluationPlan.Create" path="/exception[@cref='ArithmeticException']"/>
    public static SurfaceEvaluationPlan CreateEvaluationPlan(SurfaceRecord surface, FaceDomainRecord modeledDomain) =>
        SurfaceEvaluationPlan.Create(SurfaceConverter.ToKernel(surface),
            new(modeledDomain.UStart, modeledDomain.VStart, modeledDomain.UEnd, modeledDomain.VEnd));
}

// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the analytic and algebraic field variants in ssi/src/field.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

internal readonly struct SplineIntersectionEquation
{
    internal SplineIntersectionEquation(ISurface3d analytic, int degree)
    {
        Analytic = analytic;
        Degree = degree;
    }

    internal SplineIntersectionEquation(SplineAlgebraicForm algebraic)
    {
        Algebraic = algebraic;
        Degree = algebraic.Degree;
    }

    internal ISurface3d? Analytic { get; }

    internal SplineAlgebraicForm? Algebraic { get; }

    internal int Degree { get; }

    internal double Residual => Algebraic?.MaximumRelativeResidual ?? 0;

    internal static SplineIntersectionEquation ReadAnalytic(ISurface3d? surface) =>
        surface is not null && AnalyticImplicitSupport.TryRead(surface, out var support) ? new(surface, support.Degree) : default;

    internal bool TryCompose(SplineIntersectionBezierPiece cell, [NotNullWhen(true)] out SplineImplicitField? field)
    {
        if (Algebraic is { } form)
            return form.TryCompose(cell, out field);
        field = null;
        return Analytic is { } surface && cell.TryComposeImplicitField(surface, out field);
    }

    internal bool TryProject(Point3d point, out Point3d foot)
    {
        if (Algebraic is { } form)
            return form.TryProjectPoint(point, out foot);
        foot = default;
        return Analytic is { } surface && SurfaceIntersections.TryGetImplicitSurfaceFoot(surface, point, out foot);
    }
}

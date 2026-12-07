// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts smsurf_ComputeSurfacePointType in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>The signed normal bending of an isoparametric section at a surface point.</summary>
public enum SurfaceIsoParametricBend
{
    /// <summary>The normal component is below the bending threshold.</summary>
    Flat,

    /// <summary>The section bends toward the supplied normal.</summary>
    TowardNormal,

    /// <summary>The section bends away from the supplied normal.</summary>
    AwayFromNormal,
}

/// <summary>Classifies the pair of U and V isoparametric bends at a surface point.</summary>
public enum SurfaceIsoParametricShapeKind
{
    /// <summary>Both sections are locally flat in the normal direction.</summary>
    Planar,

    /// <summary>Both sections bend in the same direction relative to the normal.</summary>
    Elliptical,

    /// <summary>The two sections bend in opposite directions.</summary>
    Hyperbolic,

    /// <summary>Exactly one section is locally flat in the normal direction.</summary>
    Cylindrical,
}

/// <summary>The shape classification and independent U and V bending directions.</summary>
/// <param name="Kind">The classification based on the two pure second partials.</param>
/// <param name="UBend">The bending direction along U.</param>
/// <param name="VBend">The bending direction along V.</param>
public readonly record struct SurfaceIsoParametricShape(
    SurfaceIsoParametricShapeKind Kind, SurfaceIsoParametricBend UBend, SurfaceIsoParametricBend VBend)
{
    /// <summary>Classifies the normal components of the two pure second partials.</summary>
    /// <param name="normal">The finite reference normal. Its magnitude participates in the tolerance.</param>
    /// <param name="derivativeUU">The finite second U partial.</param>
    /// <param name="derivativeVV">The finite second V partial.</param>
    /// <remarks>
    /// The threshold is 1e-5 times one plus the sum of the input vector lengths.
    /// A zero reference normal yields two flat bends. The classification depends on the chosen parameter axes.
    /// </remarks>
    /// <exception cref="ArgumentException">A vector has a nonfinite component.</exception>
    public static SurfaceIsoParametricShape Classify(Vector3d normal, Vector3d derivativeUU, Vector3d derivativeVV)
    {
        if (!normal.IsFinite)
            throw new ArgumentException("Supply a finite normal.", nameof(normal));
        if (!derivativeUU.IsFinite)
            throw new ArgumentException("Supply a finite U second derivative.", nameof(derivativeUU));
        if (!derivativeVV.IsFinite)
            throw new ArgumentException("Supply a finite V second derivative.", nameof(derivativeVV));
        return ClassifyCore(ScaledVector3d.From(normal), ScaledVector3d.From(derivativeUU), ScaledVector3d.From(derivativeVV));
    }

    internal static SurfaceIsoParametricShape ClassifyCore(ScaledVector3d normal, ScaledVector3d duu, ScaledVector3d dvv)
    {
        var tolerance = ScaledNumber.From(1).Add(normal.Length).Add(duu.Length).Add(dvv.Length)
            .Multiply(ScaledNumber.From(1e-5));
        var u = GetBend(normal.Dot(duu), tolerance);
        var v = GetBend(normal.Dot(dvv), tolerance);
        var kind = (u, v) switch
        {
            (SurfaceIsoParametricBend.Flat, SurfaceIsoParametricBend.Flat) => SurfaceIsoParametricShapeKind.Planar,
            (SurfaceIsoParametricBend.Flat, _) or (_, SurfaceIsoParametricBend.Flat) => SurfaceIsoParametricShapeKind.Cylindrical,
            _ when u == v => SurfaceIsoParametricShapeKind.Elliptical,
            _ => SurfaceIsoParametricShapeKind.Hyperbolic,
        };
        return new(kind, u, v);
    }

    private static SurfaceIsoParametricBend GetBend(ScaledNumber component, ScaledNumber tolerance) =>
        !tolerance.MagnitudeWithin(component) ? SurfaceIsoParametricBend.Flat :
        component.Significand > 0 ? SurfaceIsoParametricBend.TowardNormal : SurfaceIsoParametricBend.AwayFromNormal;
}

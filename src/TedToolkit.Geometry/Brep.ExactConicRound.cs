// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the conic-spine branch of calc_rational_spine_fillet_geom in SolidCore's blend/fillet_exact/rational.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Constructs an exact round patch along a sharp edge whose offset supports meet in a plane conic.</summary>
    /// <param name="edge">The edge with two distinct incident support faces.</param>
    /// <param name="radius">The positive ball radius in model units.</param>
    /// <param name="patch">The certified round form, support definition and contact rails on success.</param>
    /// <param name="tolerance">The finite positive distance for tracing contacts and selecting the exact conic branch.</param>
    /// <returns>True when the edge selects a regular conic or one branch of a conic pair and the patch can be certified.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The radius, tolerance, or edge ID is outside its valid range.</exception>
    public bool TryCreateExactConicRound(BrepEdgeId edge, double radius, [NotNullWhen(true)] out RationalRoundPatch? patch,
        double tolerance = 1e-8) => TryCreateRationalRoundAtEdge(edge, radius, allowNodal: false, out patch, tolerance);

    /// <summary>Constructs an exact round patch along a sharp edge with a rational offset spine.</summary>
    /// <param name="edge">The edge with two distinct incident support faces.</param>
    /// <param name="radius">The positive ball radius in model units.</param>
    /// <param name="patch">The certified round form, support definition and contact rails on success.</param>
    /// <param name="tolerance">The finite positive distance for tracing contacts and selecting the exact branch.</param>
    /// <returns>True when a conic, conic pair or nodal quartic supplies a regular spine for the edge.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The radius, tolerance, or edge ID is outside its valid range.</exception>
    public bool TryCreateExactRationalRound(BrepEdgeId edge, double radius, [NotNullWhen(true)] out RationalRoundPatch? patch,
        double tolerance = 1e-8) => TryCreateRationalRoundAtEdge(edge, radius, allowNodal: true, out patch, tolerance);

    /// <summary>Constructs a straight-section chamfer along a sharp edge whose offset supports give an exact rational spine.</summary>
    /// <param name="edge">The edge with two distinct incident support faces.</param>
    /// <param name="firstNormalOffset">The positive offset along the chart normal of the first radial support in model units.</param>
    /// <param name="secondNormalOffset">The positive offset along the chart normal of the second radial support in model units.</param>
    /// <param name="patch">The ruled form, exact spine and contact rails on success.</param>
    /// <param name="tolerance">The finite positive model-space distance used to trace and select the spine branch.</param>
    /// <returns>True when a conic, conic pair or nodal quartic supplies the spine and the ruled form has finite positive weights.</returns>
    /// <remarks>The order of the two supports is the order returned by <see cref="GetRadialEdgeUses"/>.
    /// The material side of the edge determines the sign of each offset.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The edge ID, an offset, or tolerance is outside its valid range.</exception>
    public bool TryCreateExactRationalChamfer(BrepEdgeId edge, double firstNormalOffset, double secondNormalOffset,
        [NotNullWhen(true)] out RationalChamferPatch? patch, double tolerance = 1e-8)
    {
        if (!(firstNormalOffset > 0 && double.IsFinite(firstNormalOffset)))
            throw new ArgumentOutOfRangeException(nameof(firstNormalOffset));
        if (!(secondNormalOffset > 0 && double.IsFinite(secondNormalOffset)))
            throw new ArgumentOutOfRangeException(nameof(secondNormalOffset));
        patch = null;
        if (!TryTraceEdgeOffsetSpine(edge, firstNormalOffset, secondNormalOffset, out var traced, tolerance))
            return false;
        var radial = GetRadialEdgeUses(edge);
        var (a, b) = traced.SignedOffsets;
        try
        {
            return ReadExactSpineContact(radial[0], a) is { } first && ReadExactSpineContact(radial[1], b) is { } second &&
                ReadRationalStations(traced, out var start, out var middle, out var end) &&
                ExactRoundBuilder.TryBuildExactRationalChamfer(first, second, start, middle, end, traced.IsClosed, tolerance, out patch);
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    internal bool TryCreateRationalRoundAtEdge(BrepEdgeId edge, double radius, bool allowNodal,
        [NotNullWhen(true)] out RationalRoundPatch? patch, double tolerance, bool extendNodal = false)
    {
        patch = null;
        if (!TryTraceRollingBallSpine(edge, radius, out var traced, tolerance))
            return false;
        var radial = GetRadialEdgeUses(edge);
        var (a, b) = traced.SignedOffsets;
        try
        {
            return ReadExactSpineContact(radial[0], a) is { } first && ReadExactSpineContact(radial[1], b) is { } second &&
                ReadRationalStations(traced, out var beginning, out var inside, out var finish) &&
                ExactRoundBuilder.TryBuildExactRationalRound(first, second, beginning, inside, finish, traced.IsClosed,
                    radius, tolerance, allowNodal, out patch, extendNodal);
        }
        catch (ArithmeticException)
        {
            return false;
        }

    }

    internal ExactRoundContact? ReadExactSpineContact(BrepEdgeUseReference use, double offset)
    {
        var face = GetFace(use.Face);
        var form = face.NurbsForm;
        var kind = face.Plane is not null || form.IsPlanar() ? BlendSupportKind.Plane : form.RecognizeAnalyticSupport(0) switch
        {
            CylinderSurface3d => BlendSupportKind.Cylinder,
            ConeSurface3d => BlendSupportKind.Cone,
            SphereSurface3d => BlendSupportKind.Sphere,
            _ => BlendSupportKind.Free,
        };
        if (kind == BlendSupportKind.Free)
            return null;
        var trim = GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
        return new(kind, form, EvaluateUv(trim.ParameterCurve, .5), offset);
    }

    private static bool ReadRationalStations(RollingBallSpine3d trace, out RollingBallSpineSample start,
        out RollingBallSpineSample middle, out RollingBallSpineSample end)
    {
        middle = end = default;
        return trace.TryEvaluate(trace.DomainStart, out start) &&
            trace.TryEvaluate(double.Lerp(trace.DomainStart, trace.DomainEnd, .5), out middle) &&
            trace.TryEvaluate(trace.DomainEnd, out end, SplineKnotSide.Left);
    }
}

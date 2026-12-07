// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the portable curve entries in SolidCore's solidcore-ops/src/form_curves.rs.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Ops;

/// <summary>Evaluates portable guide curves and rational form geometry.</summary>
public static class FormCurveOperations
{
    /// <summary>Samples a portable rational trim with a model-space chord deviation certificate.</summary>
    /// <param name="curve">The portable homogeneous spline.</param>
    /// <param name="startParameter">The first parameter in traversal order.</param>
    /// <param name="endParameter">The last parameter in traversal order.</param>
    /// <param name="tolerance">The positive finite chord deviation bound.</param>
    /// <param name="maximumPoints">The maximum number of returned points.</param>
    /// <param name="points">The ordered portable points on success.</param>
    /// <exception cref="ArgumentException">The portable curve is invalid.</exception>
    public static bool TrySampleByChordDeviation(HomogeneousSplineCurveRecord curve, double startParameter,
        double endParameter, double tolerance, int maximumPoints, out ImmutableArray<Coordinate3> points)
    {
        points = [];
        var spline = (HomogeneousBSplineCurve)CurveConverter.ToKernel(curve);
        if (!spline.TrySampleByChordDeviation(startParameter, endParameter, tolerance, maximumPoints, out var samples))
            return false;
        var portable = ImmutableArray.CreateBuilder<Coordinate3>(samples.Length);
        foreach (var sample in samples)
            portable.Add(Write(sample.Point));
        points = portable.MoveToImmutable();
        return true;
    }

    /// <summary>Constructs a portable strip between translated copies of an exact rational trim.</summary>
    /// <param name="curve">The portable boundary spline.</param>
    /// <param name="interval">The increasing trim interval inside the active curve domain.</param>
    /// <param name="firstOffset">The translation of the first row.</param>
    /// <param name="secondOffset">The translation of the second row.</param>
    /// <param name="remainingWork">The remaining control budget.</param>
    /// <param name="strip">The portable surface on success.</param>
    /// <exception cref="ArgumentException">The portable curve is invalid.</exception>
    public static bool TryCreateSweptTrim(HomogeneousSplineCurveRecord curve, ParameterInterval interval,
        Coordinate3 firstOffset, Coordinate3 secondOffset, ref int remainingWork, [NotNullWhen(true)] out HomogeneousSplineSurfaceRecord? strip)
    {
        strip = null;
        var spline = (HomogeneousBSplineCurve)CurveConverter.ToKernel(curve);
        if (!FormCurveGeometry3d.TryCreateSweptTrim(spline, interval, ReadVector(firstOffset), ReadVector(secondOffset),
                ref remainingWork, out var surface))
            return false;
        strip = (HomogeneousSplineSurfaceRecord)SurfaceConverter.ToRecord(surface);
        return true;
    }

    /// <summary>Nominates a reversed cyclic match between portable directed edge endpoints.</summary>
    /// <param name="first">The first rim's directed endpoints.</param>
    /// <param name="second">The second rim's endpoints in boundary order.</param>
    /// <param name="tolerance">The finite nonnegative endpoint tolerance.</param>
    /// <param name="phase">The unique matching index on the second rim, or minus one.</param>
    public static RimPhaseStatus MatchReversedRimPhase(ReadOnlySpan<SegmentRecord> first, ReadOnlySpan<SegmentRecord> second,
        double tolerance, out int phase)
    {
        phase = -1;
        if (first.Length != second.Length || first.Length is < 3 or > 256)
            return RimPhaseStatus.Missing;
        var a = new LineSegment3d[first.Length];
        var b = new LineSegment3d[second.Length];
        for (var i = 0; i < a.Length; i++)
        {
            a[i] = new(Read(first[i].Start), Read(first[i].End));
            b[i] = new(Read(second[i].Start), Read(second[i].End));
        }
        return FormCurveGeometry3d.MatchReversedRimPhase(a, b, tolerance, out phase);
    }
}

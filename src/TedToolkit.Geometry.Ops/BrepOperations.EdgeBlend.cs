// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts blend_edges in solidcore-ops/src/blend_surface.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>A portable body, boundary edge, and requested continuity for one side of an edge blend.</summary>
public readonly record struct EdgeBlendSide(BrepRecord Body, BrepEdgeId Edge, SectionBlendContinuity Continuity);

/// <summary>The station, fitting and seam limits for a blend between two edges.</summary>
/// <param name="Stations">The number of evenly spaced arc-length stations per rail, from 3 through 257.</param>
/// <param name="StitchTolerance">The positive finite joining distance.</param>
/// <param name="SeamTolerances">The finite nonnegative limits for continuity measurement.</param>
/// <param name="StartCrown">The first rail's departure speed adjustment, in [-0.9, 3].</param>
/// <param name="EndCrown">The second rail's departure speed adjustment, in [-0.9, 3].</param>
public readonly record struct EdgeBlendOptions(int Stations, double StitchTolerance, SeamContinuityTolerances SeamTolerances,
    double StartCrown = 0, double EndCrown = 0);

public static partial class BrepOperations
{
    /// <summary>Builds a section blend sheet between two selected edges and measures its stitched seams.</summary>
    /// <param name="start">The first body, edge, and requested continuity.</param>
    /// <param name="end">The second body, edge, and requested continuity. It can reference the same record.</param>
    /// <param name="options">The station count, departure adjustments, and measurement limits.</param>
    /// <param name="cancellationToken">Cancels construction and seam measurement.</param>
    /// <returns>The blend sheet with its definition and the measured seams in input order.</returns>
    /// <remarks>Arc-length stations leave the selected incident surfaces outward. The second rail reverses
    /// when both endpoint distances favor that pairing. Seam IDs refer to the temporary sewn body.
    /// The two input records can be reused after the call.</remarks>
    /// <exception cref="ArgumentException">An edge, option, or support cannot define the blend.</exception>
    /// <exception cref="ArithmeticException">A section or surface cannot be constructed.</exception>
    /// <exception cref="NotSupportedException">A seam did not sew or supplied no measurements.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public static (BrepRecord Blend, SeamContinuityReport Start, SeamContinuityReport End) BlendEdges(
        EdgeBlendSide start, EdgeBlendSide end, EdgeBlendOptions options, CancellationToken cancellationToken = default)
    {
        Span<double> limits = stackalloc double[5];
        ReadContinuityLimits(options.Stations, options.SeamTolerances, limits);
        if (!(options.StitchTolerance > 0 && double.IsFinite(options.StitchTolerance)) ||
            !(options.StartCrown is >= -.9 and <= 3 && options.EndCrown is >= -.9 and <= 3))
            throw new ArgumentOutOfRangeException(nameof(options));
        cancellationToken.ThrowIfCancellationRequested();
        var a = BrepConverter.ToKernel(start.Body);
        var b = ReferenceEquals(start.Body, end.Body) ? a : BrepConverter.ToKernel(end.Body);
        var p = ReadMiddle(a, start);
        var q = ReadMiddle(b, end);
        var chord = new Vector3d(q.X - p.X, q.Y - p.Y, q.Z - p.Z);
        var first = a.GetOutwardSectionBlendFrames([start.Edge], chord, options.Stations);
        var second = b.GetOutwardSectionBlendFrames([end.Edge], new(-chord.X, -chord.Y, -chord.Z), options.Stations);
        if (Distance(first[0], second[^1]) < Distance(first[0], second[0]) &&
            Distance(first[^1], second[0]) < Distance(first[^1], second[^1]))
            second = second.Reverse().ToImmutableArray();

        var definition = new SectionBlendDefinition([first, second], new(start.Continuity, options.StartCrown),
            new(end.Continuity, options.EndCrown));
        var blend = BrepPrimitives.CreateSectionBlendSheet(definition, options.StitchTolerance);
        cancellationToken.ThrowIfCancellationRequested();
        var (sewn, _) = BrepStitcher.StitchAtTolerance(BrepStitcher.Gather([blend, a, b]), options.StitchTolerance);
        var firstSeam = FindSeam(sewn, p);
        var lastSeam = FindSeam(sewn, q);
        var measured = MeasureSeamContinuity(sewn, options.Stations, [firstSeam, lastSeam], limits, cancellationToken);
        var reports = measured.Seams.ToArray();
        return (BrepConverter.ToRecordWithRadialUses(blend), ReadReport(firstSeam), ReadReport(lastSeam));

        SeamContinuityReport ReadReport(BrepEdgeId edge) => Array.Find(reports, report => report.Edge == edge) ??
            throw new NotSupportedException("The blend seam supplied no continuity measurements.");

        static BrepEdgeId FindSeam(Brep sewn, Point3d point)
        {
            if (sewn.ClosestEdgeTo(point)?.Edge is not { } edge || sewn.GetOutwardSeamFaceUses(edge) is null)
                throw new NotSupportedException("The blend did not sew onto the selected edge.");
            return edge;
        }

        static double Distance(SectionBlendFrame left, SectionBlendFrame right) =>
            left.Position.TryGetDistance(right.Position, out var distance) ? distance.Value :
                throw new ArithmeticException("The distance between blend station endpoints exceeds double precision.");

        static Point3d ReadMiddle(Brep body, EdgeBlendSide side)
        {
            if ((uint)side.Edge.Index >= body.Edges.Length || side.Continuity is < SectionBlendContinuity.G0 or > SectionBlendContinuity.G3)
                throw new ArgumentOutOfRangeException(nameof(side));
            var edge = body.GetEdge(side.Edge);
            return edge.Curve.Evaluate(edge.Interval.Midpoint);
        }
    }
}

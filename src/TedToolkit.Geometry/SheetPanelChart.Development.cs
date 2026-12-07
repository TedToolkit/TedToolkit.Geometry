// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore/src/develop/chart.rs and the outline sampling in develop/seg.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>The flat geometry of one panel and its source boundary references.</summary>
/// <param name="Region">The outer boundary and holes in the neutral chart.</param>
/// <param name="SourceSegments">Authored segment indices for the outer loop and each hole. Rip edges have index −1.</param>
public sealed record DevelopedSheetPanel(PlanarProfileRegion Region, ImmutableArray<ImmutableArray<int>> SourceSegments)
{
    /// <summary>Gets the rip joint index of each replacement segment, with null for authored segments.</summary>
    /// <remarks>The outer loop comes first. The entire array is empty for a panel with no rip replacements.</remarks>
    public ImmutableArray<ImmutableArray<int?>> RipJoints { get; init; } = [];
}

public sealed partial class SheetPanelChart
{
    private const double ChordTolerance = 1e-4;
    private const double ParameterTolerance = 1e-12;
    private const int MaximumPiecesPerSegment = 4096;

    /// <summary>Develops the panel's outer loop and its holes in the neutral chart.</summary>
    /// <param name="region">The boundaries in the panel's authored parameters.</param>
    /// <param name="cancellationToken">Cancels development between pieces.</param>
    /// <returns>The developed region with source segment indices in the original loop order.</returns>
    /// <exception cref="SheetPanelDevelopmentException">The neutral cone reaches its apex or the diagonal span exceeds its approximation budget.</exception>
    /// <exception cref="ArithmeticException">An output coordinate exceeds available precision.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public DevelopedSheetPanel Develop(PlanarProfileRegion region, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(region);
        cancellationToken.ThrowIfCancellationRequested();
        var holes = region.Holes.IsDefault ? [] : region.Holes;
        var sources = ImmutableArray.CreateBuilder<ImmutableArray<int>>(holes.Length + 1);
        var outer = MapLoop(region.Outer);
        var inner = ImmutableArray.CreateBuilder<PlanarProfileLoop>(holes.Length);
        foreach (var hole in holes)
            inner.Add(MapLoop(hole));
        return new(new(outer, inner.MoveToImmutable()), sources.MoveToImmutable());

        PlanarProfileLoop MapLoop(PlanarProfileLoop loop)
        {
            if (Surface is SheetPanelSurface.Cone)
                foreach (var segment in loop.Segments)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    if (!(MinimumX(segment) + _shift > 0))
                        throw new SheetPanelDevelopmentException(SheetPanelDevelopmentFailure.ConeApex);
                }
            var segments = ImmutableArray.CreateBuilder<PlanarProfileSegment>();
            var indices = ImmutableArray.CreateBuilder<int>();
            for (var i = 0; i < loop.Segments.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var before = segments.Count;
                AppendSegment(loop.Segments[i], segments, cancellationToken);
                if (segments.Count > PlanarProfileLoop.MaximumSegmentCount)
                    throw new ArgumentException("A developed loop exceeds the supported profile segment count.", nameof(region));
                for (var j = before; j < segments.Count; j++)
                    indices.Add(i);
            }
            sources.Add(indices.ToImmutable());
            return new(segments.ToImmutable());
        }
    }

    private void AppendSegment(PlanarProfileSegment segment, ImmutableArray<PlanarProfileSegment>.Builder output,
        CancellationToken cancellationToken)
    {
        switch (Surface)
        {
            case SheetPanelSurface.Plane:
                output.Add(segment);
                break;
            case SheetPanelSurface.Cylinder:
                switch (segment)
                {
                    case ProfileArc arc:
                        foreach (var span in arc.BuildSpans())
                            output.Add(new ProfileConic(FlattenPoint(PlanarProfileSegment.Project(span[0])),
                                FlattenPoint(PlanarProfileSegment.Project(span[1])),
                                FlattenPoint(PlanarProfileSegment.Project(span[2])), span[1].Weight));
                        break;
                    case ProfileLine line:
                        output.Add(new ProfileLine(FlattenPoint(line.Start), FlattenPoint(line.End)));
                        break;
                    case ProfileConic conic:
                        output.Add(new ProfileConic(FlattenPoint(conic.First), FlattenPoint(conic.Apex),
                            FlattenPoint(conic.Last), conic.Weight));
                        break;
                    case ProfileBezier bezier:
                        output.Add(new ProfileBezier([.. bezier.Controls.Select(FlattenPoint)]));
                        break;
                    default:
                        throw new NotSupportedException("The panel boundary segment is unsupported.");
                }
                break;
            case SheetPanelSurface.Cone:
                if (segment is ProfileLine coneLine)
                    AppendConeLine(coneLine, output, cancellationToken);
                else
                    AppendConeChords(segment, output, cancellationToken);
                break;
        }
    }

    private void AppendConeLine(ProfileLine line, ImmutableArray<PlanarProfileSegment>.Builder output,
        CancellationToken cancellationToken)
    {
        var a = line.Start;
        var b = line.End;
        var dr = b.X - a.X;
        var da = b.Y - a.Y;
        var turn = _scale * da;
        if (Math.Abs(da) <= ParameterTolerance)
        {
            output.Add(new ProfileLine(FlattenPoint(a), FlattenPoint(b)));
            return;
        }
        if (Math.Abs(dr) <= ParameterTolerance)
        {
            if (!double.IsFinite(turn) || !double.IsFinite(a.X + _shift))
                throw new ArithmeticException("The developed arc exceeds available precision.");
            output.Add(new ProfileArc(default, a.X + _shift, a.Y * _scale, turn));
            return;
        }

        // The fourth derivative of the spiral bounds the error of each Hermite cubic.
        var far = Math.Max(Math.Abs(a.X + _shift), Math.Abs(b.X + _shift));
        var fourth = Math.Pow(Math.Abs(turn), 3) * double.Hypot(turn * far, 4 * dr);
        var pieces = Math.Max(1, Math.Ceiling(Math.Pow(fourth / (384 * ChordTolerance), .25)));
        if (!(pieces <= MaximumPiecesPerSegment))
            throw new SheetPanelDevelopmentException(SheetPanelDevelopmentFailure.ConeSpiral);
        var count = (int)pieces;
        var (start, tangent) = At(0);
        for (var i = 1; i <= count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var (end, lastTangent) = At(i / (double)count);
            var step = 1d / (3 * count);
            output.Add(new ProfileBezier([start, RequireFinite(start.Along(tangent, step)),
                RequireFinite(end.Along(lastTangent, -step)), end]));
            (start, tangent) = (end, lastTangent);
        }

        (Point2d Point, Vector2d Tangent) At(double fraction)
        {
            var radius = double.Lerp(a.X, b.X, fraction) + _shift;
            var (sin, cos) = Math.SinCos(double.Lerp(a.Y, b.Y, fraction) * _scale);
            return (RequireFinite(new(radius * cos, radius * sin)),
                new(cos * dr - sin * radius * turn, sin * dr + cos * radius * turn));
        }
    }

    private void AppendConeChords(PlanarProfileSegment segment, ImmutableArray<PlanarProfileSegment>.Builder output,
        CancellationToken cancellationToken)
    {
        var reach = 1 + Math.Max(Math.Abs(segment.Start.X), Math.Abs(segment.End.X)) + Math.Abs(_shift);
        var tolerance = ChordTolerance / reach;
        var divisions = segment switch
        {
            ProfileArc arc => ArcDivisions(arc, tolerance),
            ProfileBezier bezier => Math.Sqrt(ReadSecondDifference(bezier) / (8 * Math.Max(tolerance, 1e-9))),
            ProfileConic conic => Math.Sqrt(SecondDifference(conic.First, conic.Apex, conic.Last) * 2 *
                Math.Max(1, conic.Weight) / (8 * Math.Max(tolerance, 1e-9))),
            _ => throw new NotSupportedException("The cone boundary segment is unsupported."),
        };
        if (double.IsNaN(divisions))
            throw new ArithmeticException("The cone boundary sampling exceeds available precision.");
        var count = (int)Math.Clamp(Math.Ceiling(divisions), 2, MaximumPiecesPerSegment);
        var from = FlattenPoint(segment.Start);
        for (var i = 1; i <= count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var to = FlattenPoint(i == count ? segment.End : segment.Evaluate(i / (double)count));
            output.Add(new ProfileLine(from, to));
            from = to;
        }
    }

    private static double ArcDivisions(ProfileArc arc, double tolerance)
    {
        tolerance = Math.Max(tolerance, Math.Max(arc.Radius * 1e-6, 1e-9));
        var step = tolerance < arc.Radius ? 2 * Math.Acos(Math.Clamp(1 - tolerance / arc.Radius, -1, 1)) : Math.Tau / 8;
        return Math.Abs(arc.SweepRadians) / Math.Max(step, 1e-6);
    }

    private static double ReadSecondDifference(ProfileBezier bezier)
    {
        var controls = bezier.Controls;
        var maximum = 0d;
        for (var i = 2; i < controls.Length; i++)
            maximum = Math.Max(maximum, SecondDifference(controls[i - 2], controls[i - 1], controls[i]));
        return maximum * (controls.Length - 1) * (controls.Length - 2);
    }

    private static double SecondDifference(Point2d a, Point2d b, Point2d c) =>
        double.Hypot(a.X - 2 * b.X + c.X, a.Y - 2 * b.Y + c.Y);

    private static double MinimumX(PlanarProfileSegment segment) => segment switch
    {
        ProfileArc arc => CellGridPiece.Arc(arc.Center, arc.Radius, arc.StartAngleRadians, arc.SweepRadians).IncludesAngle(Math.PI, 0)
            ? arc.Center.X - arc.Radius : Math.Min(arc.Start.X, arc.End.X),
        ProfileBezier bezier => bezier.Controls.Min(point => point.X),
        ProfileConic conic => Math.Min(conic.Apex.X, Math.Min(conic.Start.X, conic.End.X)),
        _ => Math.Min(segment.Start.X, segment.End.X),
    };
}

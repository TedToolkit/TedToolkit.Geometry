// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts check_joint, rip_bands, moved and curve_through in solidcore/src/develop/layout.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>Identifies why a rip cannot be developed.</summary>
public enum SheetRipFailure
{
    /// <summary>The two sides and the turn array require matching counts of at least two samples.</summary>
    SampleCount,
    /// <summary>A sample, turn, or exact curve coefficient is nonfinite.</summary>
    NonfiniteGeometry,
    /// <summary>A lap distance is negative or nonfinite.</summary>
    InvalidLap,
    /// <summary>The direction needed for the surface cutback cannot be evaluated.</summary>
    OffSurface,
    /// <summary>The rip does not follow a boundary of its panel.</summary>
    OffOutline,
    /// <summary>The rip runs opposite to the boundary traversal on its panel.</summary>
    AgainstOutline,
}

/// <summary>Reports an invalid or geometrically infeasible sheet rip.</summary>
public sealed class SheetRipException : InvalidOperationException
{
    internal SheetRipException(int joint, SheetRipFailure failure)
        : base($"Sheet rip {joint} could not be developed ({failure}).")
    {
        Joint = joint;
        Failure = failure;
    }

    /// <summary>Gets the index of the joint whose rip was refused.</summary>
    public int Joint { get; }

    /// <summary>Gets the reason for refusal.</summary>
    public SheetRipFailure Failure { get; }
}

public static partial class SheetLayout
{
    private const double RipTolerance = 1e-9;

    private readonly record struct RipSide(int Joint, Point2d Start, Point2d End, Point2d Middle,
        ImmutableArray<PlanarProfileSegment> Cut);

    private static void ValidateRip(SheetConnection.Rip rip, int joint)
    {
        var count = rip.TurnsRadians.IsDefault ? 0 : rip.TurnsRadians.Length;
        if (count < 2 || rip.FirstEdge.IsDefault || rip.SecondEdge.IsDefault ||
            rip.FirstEdge.Length != count || rip.SecondEdge.Length != count)
            throw new SheetRipException(joint, SheetRipFailure.SampleCount);
        if (!rip.TurnsRadians.All(double.IsFinite) || !rip.FirstEdge.All(Finite) || !rip.SecondEdge.All(Finite) ||
            !FiniteCurves(rip.FirstCurves) || !FiniteCurves(rip.SecondCurves))
            throw new SheetRipException(joint, SheetRipFailure.NonfiniteGeometry);
        var validLap = rip.Lap switch
        {
            SheetRipLap.Miter miter => ValidDistance(miter.Gap),
            SheetRipLap.Fixed fixedLap => ValidDistance(fixedLap.FirstDistance) && ValidDistance(fixedLap.SecondDistance),
            _ => false,
        };
        if (!validLap)
            throw new SheetRipException(joint, SheetRipFailure.InvalidLap);

        static bool ValidDistance(double value) => value >= 0 && double.IsFinite(value);
        static bool FiniteCurves(ImmutableArray<PlanarProfileSegment> curves) => curves.IsDefaultOrEmpty || curves.All(s => s switch
        {
            ProfileLine line => Finite(line.Start) && Finite(line.End),
            ProfileArc arc => Finite(arc.Center) && double.IsFinite(arc.Radius) &&
                double.IsFinite(arc.StartAngleRadians) && double.IsFinite(arc.SweepRadians),
            ProfileBezier bezier => bezier.Controls.All(Finite),
            ProfileConic conic => Finite(conic.First) && Finite(conic.Apex) && Finite(conic.Last) && double.IsFinite(conic.Weight),
            _ => false,
        });
    }

    private static bool Finite(Point2d p) => double.IsFinite(p.X) && double.IsFinite(p.Y);

    private static void AddRipSides(int joint, SheetJoint definition, SheetConnection.Rip rip, SheetPanelChart[] charts,
        ImmutableArray<RigidTransform2d>.Builder poses, List<RipSide>?[] byPanel, CancellationToken cancellationToken)
    {
        var firstChart = charts[definition.First.Panel];
        var secondChart = charts[definition.Second.Panel];
        var firstDepth = new double[rip.TurnsRadians.Length];
        var secondDepth = new double[firstDepth.Length];
        for (var i = 0; i < firstDepth.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            (firstDepth[i], secondDepth[i]) = rip.Lap.GetCutbacks(rip.TurnsRadians[i], firstChart.Thickness);
        }
        Add(definition.First.Panel, firstChart, rip.FirstEdge, rip.FirstCurves, firstDepth, 1);
        Add(definition.Second.Panel, secondChart, rip.SecondEdge, rip.SecondCurves, secondDepth, -1);

        void Add(int panel, SheetPanelChart chart, ImmutableArray<Point2d> edge, ImmutableArray<PlanarProfileSegment> curves,
            double[] depth, double side)
        {
            if (!depth.Any(d => d > 0))
                return;
            var pose = poses[panel];
            var start = pose.Transform(chart.FlattenPoint(edge[0]));
            var end = pose.Transform(chart.FlattenPoint(edge[^1]));
            var middle = pose.Transform(chart.FlattenPoint(edge.Length == 2 ? Midpoint(edge[0], edge[^1]) : edge[edge.Length / 2]));
            var cut = chart.Surface is SheetPanelSurface.Plane && depth.All(d => Math.Abs(d - depth[0]) <= RipTolerance)
                ? MoveExactRip(curves, side * depth[0]) : [];
            if (cut.IsEmpty)
            {
                var inner = new Point2d[edge.Length];
                for (var i = 0; i < inner.Length; i++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var point = edge[i];
                    var way = RipTangent(edge, i);
                    var radius = chart.Surface switch
                    {
                        SheetPanelSurface.Cylinder cylinder => cylinder.Radius,
                        SheetPanelSurface.Cone cone => point.X * Math.Sin(cone.HalfAngleRadians),
                        _ => 1,
                    };
                    var angularMetric = radius * radius;
                    var across = new Vector2d(-way.Y, way.X) * side;
                    double Dot(Vector2d a, Vector2d b) => a.X * b.X + a.Y * b.Y * angularMetric;
                    var square = across - way * (Dot(across, way) / Dot(way, way));
                    var length = Math.Sqrt(Dot(square, square));
                    if (!(length > 0 && double.IsFinite(length)))
                        throw new SheetRipException(joint, SheetRipFailure.OffSurface);
                    var inset = point.Along(square, depth[i] / length);
                    if (!Finite(inset))
                        throw new SheetRipException(joint, SheetRipFailure.OffSurface);
                    inner[i] = chart.FlattenPoint(inset);
                }
                cut = InterpolateRip(inner);
            }
            if (side < 0)
            {
                (start, end) = (end, start);
                cut = [.. cut.Reverse().Select(s => s.Reverse())];
            }
            (byPanel[panel] ??= []).Add(new(joint, start, end, middle, [.. cut.Select(pose.Transform)]));
        }
    }

    private static ImmutableArray<PlanarProfileSegment> MoveExactRip(ImmutableArray<PlanarProfileSegment> curves, double inset)
    {
        if (curves.IsDefaultOrEmpty)
            return [];
        var result = ImmutableArray.CreateBuilder<PlanarProfileSegment>(curves.Length);
        foreach (var segment in curves)
        {
            PlanarProfileSegment moved;
            if (segment is ProfileLine line && RigidTransform2d.TryNormalize(line.End.OffsetFrom(line.Start), out var direction))
            {
                var across = new Vector2d(-direction.Y, direction.X);
                moved = new ProfileLine(line.Start.Along(across, inset), line.End.Along(across, inset));
            }
            else if (segment is ProfileArc arc && arc.Radius - inset * Math.CopySign(1, arc.SweepRadians) is > 0 and var radius)
                moved = arc with { Radius = radius };
            else
                return [];
            if (result.Count > 0 && result[^1].End.DistanceTo(moved.Start) > RipTolerance)
                return [];
            result.Add(moved);
        }
        return result.MoveToImmutable();
    }

    private static Vector2d RipTangent(ImmutableArray<Point2d> edge, int index)
    {
        if (edge.Length == 2)
            return edge[1].OffsetFrom(edge[0]);
        if (index == 0)
            return 2 * edge[1].OffsetFrom(edge[0]) - .5 * edge[2].OffsetFrom(edge[0]);
        if (index == edge.Length - 1)
            return 2 * edge[^1].OffsetFrom(edge[^2]) - .5 * edge[^1].OffsetFrom(edge[^3]);
        return .5 * edge[index + 1].OffsetFrom(edge[index - 1]);
    }

    private static ImmutableArray<PlanarProfileSegment> InterpolateRip(Point2d[] points)
    {
        var a = points[0];
        var b = points[^1];
        if (!RigidTransform2d.TryNormalize(b.OffsetFrom(a), out var axis))
            return [];
        if (points.Length == 2 || points.All(p => Math.Abs(p.OffsetFrom(a).Cross(axis)) <= RipTolerance))
            return [new ProfileLine(a, b)];
        var start = 2 * points[1].OffsetFrom(a) - .5 * points[2].OffsetFrom(a);
        var end = 2 * b.OffsetFrom(points[^2]) - .5 * b.OffsetFrom(points[^3]);
        return [.. ClampedCubics(points, 1, start, end)];
    }
}

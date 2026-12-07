// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's primitive/primitive_creation/p1.rs::extend_path_curves and
// the cut and extension limits in primitive/primitive_creation/p2/planar_path.rs.

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    private const double PlanarMiterParallelAngle = Math.PI / 90;

    internal static BSplineCurve[] ExtendPlanarSweepPath(ReadOnlySpan<BSplineCurve> path, bool closed, double distance)
    {
        if (path.IsEmpty)
            return [];
        var start = EndDirection(path[0], atStart: true);
        var end = EndDirection(path[^1], atStart: false);
        var extendSeam = closed && !Parallel(end, start);
        var extended = new BSplineCurve[path.Length];
        var previousEnd = end;
        for (var i = 0; i < path.Length; i++)
        {
            var span = path[i];
            var nextStart = i < path.Length - 1 ? EndDirection(path[i + 1], atStart: true) : start;
            var spanEnd = i == path.Length - 1 ? end : EndDirection(span, atStart: false);
            // Read adjacency from the authored spans. A preceding extension is outside the join being compared.
            var extendStart = i == 0 ? extendSeam : !Parallel(previousEnd, start);
            var extendEnd = i == path.Length - 1 ? extendSeam : !Parallel(spanEnd, nextStart);
            if (extendStart)
                span = span.ExtendByDistance(distance, CurveEnd.Start, CurveExtensionMode.Tangent);
            if (extendEnd)
                span = span.ExtendByDistance(distance, CurveEnd.End, CurveExtensionMode.Tangent);
            extended[i] = span;
            previousEnd = spanEnd;
            start = nextStart;
        }
        return extended;

        static Vector3d EndDirection(BSplineCurve curve, bool atStart)
        {
            var (_, derivative) = atStart ? curve.EvaluateWithDerivative(curve.DomainStart, SplineKnotSide.Right)
                : curve.EvaluateWithDerivative(curve.DomainEnd, SplineKnotSide.Left);
            return derivative.TryNormalizeDirection(out var unit) ? unit : default;
        }

        static bool Parallel(Vector3d first, Vector3d second) => first != default && second != default &&
            first.Cross(second).Length < Math.Sin(PlanarMiterParallelAngle);
    }

    private static double GetPlanarMiterReach(BSplineCurve[] profile)
    {
        var magnitude = 0d;
        foreach (var curve in profile)
        {
            var enclosure = curve.GetEdgeControlBounds(new(curve.DomainStart, curve.DomainEnd));
            magnitude = Math.Max(magnitude, enclosure.MaximumMagnitude);
        }
        var reach = magnitude * Math.Sqrt(2) * 2;
        return double.IsFinite(reach) ? reach : throw new ArithmeticException("The miter's extension exceeds the finite range.");
    }

    private static void CheckPlanarUntrimmedJoint(BSplineCurve[] profile, Vector3d incoming, Vector3d outgoing,
        Vector3d pathNormal, double tolerance)
    {
        var before = PathFrame(default, incoming, pathNormal);
        var after = PathFrame(default, outgoing, pathNormal);
        var farthest = new CurvePointSearchOptions(CurvePointQuery.Farthest, SingleResult: true);
        foreach (var curve in profile)
        {
            var difference = MapProfile(curve, point => after.ToWorld(point).OffsetFrom(before.ToWorld(point)).AsPoint());
            var separation = difference.SolvePoint(default, farthest);
            if (separation.Length == 0 || separation[0].Distance > tolerance)
                throw new ArithmeticException("The planar sweep does not close at an untrimmed joint.");
        }
    }

    private static void CheckPlanarMiter(PathSweepJoint joint, Vector3d incoming, Vector3d outgoing, BSplineCurve[] sections,
        double extension, (double Incoming, double Outgoing) legReach, double tolerance, bool closingSeam, bool solidIntent)
    {
        var difference = incoming.Subtract(outgoing);
        if (!difference.TryNormalizeDirection(out var cuttingDirection))
            throw new ArithmeticException("The miter has no cutting direction.");
        var reachBefore = closingSeam ? 50 : extension;
        var reachAfter = closingSeam ? 50 * difference.Length : extension;
        var step = closingSeam ? 30 : Math.Min(Math.Max(.1, 100 * tolerance), extension / 2);
        if (!DistinguishesSide(incoming.Scale(-step)) || !DistinguishesSide(outgoing.Scale(step)))
            throw new InvalidOperationException("The miter reference point does not identify a side of the bounded cut.");
        if (!solidIntent)
            return;

        foreach (var section in sections)
        {
            // The straight bands are built directly from their cut sections. Express the section
            // in the cutter direction and both leg directions to check the finite construction reach.
            var projected = MapProfile(section, point =>
            {
                var displacement = point.OffsetFrom(joint.Point);
                return new(displacement.Dot(cuttingDirection), displacement.Dot(incoming), displacement.Dot(outgoing));
            });
            var bounds = projected.GetEdgeExtremumBounds(new(projected.DomainStart, projected.DomainEnd), includeNativeKnots: true);
            if (bounds.X.Min < -reachBefore - tolerance || bounds.X.Max > reachAfter + tolerance ||
                bounds.Y.Max > legReach.Incoming + tolerance || bounds.Z.Min < -legReach.Outgoing - tolerance)
                throw new ArithmeticException("The planar sweep does not close within the miter's reach.");
        }

        bool DistinguishesSide(Vector3d reference)
        {
            var along = reference.Dot(cuttingDirection);
            return along >= -reachBefore - tolerance && along <= reachAfter + tolerance &&
                Math.Abs(reference.Dot(joint.Normal)) > tolerance;
        }
    }
}

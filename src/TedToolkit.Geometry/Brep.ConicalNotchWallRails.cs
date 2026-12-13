// Adapts the retained support and shared trim construction of SolidCore's conical notch turn.

using System.Diagnostics.CodeAnalysis;
using Turns = TedToolkit.Geometry.ExactRoundBuilder.PreparedConicalNotchTurns;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal sealed record ConicalNotchWallRail(BSplineCurve Curve, ParameterInterval Interval,
        BSplineCurve2d WallTrim, BSplineCurve2d RoundTrim, bool StartsAtFirst, double WallLift, double RoundLift,
        BSplineSurface WallSupport, Bounds2d WallDomain);

    internal sealed record ConicalNotchWallRails(ConicalNotchWallRail Cone, ConicalNotchWallRail Notch);

    internal bool TryPrepareConicalNotchWallRails(BrepFaceId cone, BrepFaceId notch, BrepEdgeId coneGuide,
        BrepEdgeId notchMiddle, Turns turns, double tolerance, [NotNullWhen(true)] out ConicalNotchWallRails? result,
        CancellationToken cancellationToken = default)
    {
        result = null;
        cancellationToken.ThrowIfCancellationRequested();
        var room = Math.Min(tolerance, Tolerance / 16);
        if (!(room > 0 && double.IsFinite(room)) || cone == notch || coneGuide == notchMiddle)
            return false;

        try
        {
            var firstCone = EndOf(turns.First.BetweenRounds.FirstTrim);
            var secondCone = EndOf(turns.Second.BetweenRounds.FirstTrim);
            var firstNotch = EndOf(turns.First.BetweenConeAndNotchRound.SecondTrim);
            var secondNotch = EndOf(turns.Second.BetweenConeAndNotchRound.SecondTrim);
            if (!TryReadRail(cone, coneGuide, turns.ConeRound, firstCone, secondCone,
                    EndOfSpatial(turns.First.BetweenRounds.Curve), EndOfSpatial(turns.Second.BetweenRounds.Curve), out var coneRail) ||
                !TryReadRail(notch, notchMiddle, turns.NotchRound, firstNotch, secondNotch,
                    turns.First.HeldSide.Point, turns.Second.HeldSide.Point, out var notchRail))
                return false;
            result = new(coneRail, notchRail);
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return false;
        }

        bool TryReadRail(BrepFaceId owner, BrepEdgeId oldGuide, BSplineSurface round, Point2d first, Point2d second,
            Point3d firstPoint, Point3d secondPoint, [NotNullWhen(true)] out ConicalNotchWallRail? rail)
        {
            rail = null;
            var face = GetFace(owner);
            var wall = face.NurbsForm;
            var domain = face.ModeledDomain ?? wall.ActiveSurfaceBounds;
            var roundDomain = round.ActiveSurfaceBounds;
            var range = new ParameterInterval(first.X, second.X);
            var guide = GetEdge(oldGuide);
            if (wall is not { DegreeV: 1, ControlPointCountV: 2 } ||
                GetRadialEdgeUses(oldGuide) is not [var a, var b] || a.Face != owner && b.Face != owner ||
                !(range.Length > 0 && range.Min < guide.Interval.Midpoint && guide.Interval.Midpoint < range.Max) ||
                !range.IsContainedBy(domain.U) || !range.IsContainedBy(roundDomain.U) || first.Y != second.Y ||
                first.Y != roundDomain.V.Min && first.Y != roundDomain.V.Max)
                return false;

            // The round inherits this wall's angular clock. The original guide's midpoint
            // identifies the retained arc, including when its two turns arrive in reverse U order.
            var spatial = round.CreateIsoCurveAtV(first.Y);
            var start = spatial.Evaluate(first.X, first.X == range.Max ? SplineKnotSide.Left : SplineKnotSide.Right);
            var end = spatial.Evaluate(second.X, second.X == range.Max ? SplineKnotSide.Left : SplineKnotSide.Right);
            if (!Near(start, firstPoint) || !Near(end, secondPoint))
                return false;
            var middle = range.Midpoint;
            var lower = wall.Evaluate(middle, domain.V.Min).Z;
            var upper = wall.Evaluate(middle, domain.V.Max).Z;
            if (lower == upper)
                return false;
            var fraction = (spatial.Evaluate(middle).Z - lower) / (upper - lower);
            if (!(fraction > 0 && fraction < 1))
                return false;
            var wallV = domain.V.Evaluate(fraction);
            var wallTrim = IsoparametricTrim(range, wallV);
            var roundTrim = IsoparametricTrim(range, first.Y);
            if (!CurveGapQueries.TryProveSplineCorrespondence(spatial, wall.CreateIsoCurveAtV(wallV), range, room,
                    cancellationToken, out var wallLift) || !(wallLift <= room) ||
                !CurveGapQueries.TryProveSplineCorrespondence(spatial, round.CreateIsoCurveAtV(first.Y), range, room,
                    cancellationToken, out var roundLift) || !(roundLift <= room))
                return false;
            rail = new(spatial, range, wallTrim, roundTrim, first.X < second.X, wallLift, roundLift, wall, domain);
            return true;
        }

        bool Near(Point3d actual, Point3d expected) =>
            CurveGapQueries.TryBoundPointDistance(actual, expected, out var gap) && gap <= room;

        static Point2d EndOf(BSplineCurve2d curve) => curve.Evaluate(curve.DomainEnd, SplineKnotSide.Left);
        static Point3d EndOfSpatial(BSplineCurve curve) => curve.Evaluate(curve.DomainEnd, SplineKnotSide.Left);

        static BSplineCurve2d IsoparametricTrim(ParameterInterval clock, double v) =>
            new(1, [new(clock.Min, v), new(clock.Max, v)], [clock.Min, clock.Min, clock.Max, clock.Max]);
    }
}

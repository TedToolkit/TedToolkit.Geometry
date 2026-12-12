// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts blend/fillet_solver/p2.rs::{rail_edgeuse_intersect,
// run_side_edge_on_along_its_line, line_in_domain} for the regular roll-over.

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private readonly record struct NativeCuspRegularContacts(Point3d CliffRoof, Point3d CliffBoss, Point3d JoinRoof, Point3d JoinBoss);

    // Uses the corners and selected rail occurrences from the B1 continuation plan.
    // The exact round's three free rail exits are solved before its circular section
    // is built. The other contact at the shared Join is its point on the boss offset.
    private static bool TrySolveNativeCuspRegularContacts(Brep lead, Brep.MixedCuspRolloverPlan plan,
        BrepFaceId roofId, BrepFaceId bossId, BrepEdgeId cliffRoof, BrepEdgeId cliffBoss, BrepEdgeId joinRoof,
        double radius, double approximationTolerance, CancellationToken cancellationToken, out NativeCuspRegularContacts contacts)
    {
        contacts = default;
        if (plan.CliffEnds is not [var cliff] ||
            !ReadTrim(plan.Remnant, roofId, out var roofGuide) ||
            !ReadTrim(plan.Remnant, bossId, out var bossGuide))
            return false;
        var roof = lead.GetFace(roofId);
        var boss = lead.GetFace(bossId);
        if (!AffineSurfaceChart.TryCreate(roof.Surface, out var sourceRoof) || boss.SurfaceLabel is not CylinderFaceLabel label)
            return false;
        var roofPlane = OpenBlendPlane(sourceRoof);
        var axis = label.Frame.ZAxis;
        var original = lead.GetVertex(cliff).Point;
        if (Math.Abs(roofPlane.Normal.Dot(axis)) < 1 - AngularRoundoff ||
            !TryReadLeaving(lead.GetEdge(plan.Remnant), cliff, out var leaving) ||
            !TryReadSector(lead, plan.Remnant, out var sector) ||
            !sector.TryGetNormals(lead, cliff, leaving, out var first, out var second))
            return false;
        var outward = (sector.First.Face == roofId ? first : second).Scale(-1);
        var radiusVector = original.OffsetFrom(label.Frame.Origin);
        var radial = radiusVector.Subtract(axis.Scale(axis.Dot(radiusVector)));
        var start = bossGuide.Evaluate(lead.GetEdge(plan.Remnant).StartVertex == cliff ? bossGuide.DomainStart : bossGuide.DomainEnd);
        var (_, bu, bv) = boss.Surface.EvaluateWithDerivatives(start.X, start.Y);
        if (!bu.Cross(bv).TryNormalizeDirection(out var bossNormal) || Math.Abs(bossNormal.Dot(radial)) <= NativeCuspTraceZero)
            return false;
        var offset = Math.CopySign(radius, bossNormal.Dot(radial));
        const double extensionFactor = .5;
        var roofBounds = roof.Surface.ActiveSurfaceBounds;
        var extendU = extensionFactor * roofBounds.Width;
        var extendV = extensionFactor * roofBounds.Height;
        var roofChart = new Bounds2d(roofBounds.U.Min - extendU, roofBounds.V.Min - extendV,
            roofBounds.U.Max + extendU, roofBounds.V.Max + extendV);
        var plane = new NativeCuspOffsetCarrier(new PlanarSurface3d(roofPlane.Origin.Along(outward, radius),
            roofPlane.AxisU, roofPlane.AxisV), roofChart, roofPlane);
        var wall = MakeNativeCuspOffsetCarrier(boss.Surface, label, offset, extensionFactor, default, default);
        if (!Locate(cliffRoof, roofId, bossGuide, cliff, railIndex: 0, out var atRoof) ||
            !Locate(cliffBoss, bossId, roofGuide, cliff, railIndex: 1, out var atBoss) ||
            !Locate(joinRoof, roofId, bossGuide, plan.Joint, railIndex: 0, out var atJoin))
            return false;

        contacts = new(FromPlane(atRoof.First), FromWall(atBoss.Second), FromPlane(atJoin.First), FromWall(atJoin.Second));
        return true;

        Point3d FromPlane(Point2d uv) => roofPlane.Evaluate(uv.X, uv.Y);
        Point3d FromWall(Point2d uv) => wall.Zero!.Evaluate(uv.X, uv.Y);

        bool Locate(BrepEdgeId sideId, BrepFaceId face, ICurve3d otherGuide, BrepVertexId at, int railIndex,
            out NativeCuspRailContact result)
        {
            result = default;
            var side = lead.GetEdge(sideId);
            if (!ReadTrim(sideId, face, out var sourceTrim) ||
                !TryReadCuspSideLine(lead, sideId, at, sourceTrim, railIndex == 0 ? plane.Chart : wall.Chart,
                    extensionFactor, out var trim, out var clock))
                return false;
            return TryLocateNativeCuspRailContact(lead, plan.Remnant, otherGuide, side, trim, clock, side.StartVertex == at,
                plane, wall, railIndex, radius, approximationTolerance, side.Tolerance, NativeCuspTraceZero / 10,
                cancellationToken, out result);
        }

        bool ReadTrim(BrepEdgeId edgeId, BrepFaceId face, out ICurve3d trim)
        {
            trim = null!;
            foreach (var use in lead.GetRadialEdgeUses(edgeId))
            {
                if (use.Face != face)
                    continue;
                trim = lead.GetLoop(lead.GetFace(face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;
                return trim is not null;
            }
            return false;
        }
    }

    private static bool TryReadCuspSideLine(Brep body, BrepEdgeId edgeId, BrepVertexId at,
        ICurve3d sourceTrim, Bounds2d chart, double extensionFactor,
        out ICurve3d trim, out ParameterInterval clock)
    {
        trim = sourceTrim;
        clock = new(sourceTrim.DomainStart, sourceTrim.DomainEnd);
        var edge = body.GetEdge(edgeId);
        if ((edge.StartVertex == at) == (edge.EndVertex == at) ||
            sourceTrim is not (LineSegment3d or BSplineCurve { Degree: 1, ControlPoints.Length: 2 } or
                BSplineCurve2d { Degree: 1, ControlPoints.Length: 2 }))
            return false;

        var start = edge.Curve.Evaluate(edge.Interval.Min);
        var end = edge.Curve.Evaluate(edge.Interval.Max);
        if (!(end.OffsetFrom(start).Length > 1e-6) || !FollowsBoxSegment(edge, start, end, NativeCuspTraceZero))
            return false;
        var a = sourceTrim.Evaluate(clock.Min);
        var b = sourceTrim.Evaluate(clock.Max);
        if (!(clock.Length > 0))
            return false;
        var velocity = b.OffsetFrom(a).Scale(1 / clock.Length);
        var span = extensionFactor * clock.Length;
        var tangent = false;
        var cornerStart = edge.StartVertex == at;
        if (TryReadLeaving(edge, at, out var direction) && TryReadSector(body, edgeId, out var sector) &&
            sector.TryGetNormals(body, at, direction, out var first, out var second))
            tangent = first.Cross(second).Length <= Math.Sin(10 * Math.PI / 180);
        var before = cornerStart && !tangent ? 0 : Math.Max(span, InDomain(a, -1));
        var after = !cornerStart && !tangent ? 0 : Math.Max(span, InDomain(b, 1));
        if (!double.IsFinite(before) || !double.IsFinite(after))
            return false;
        clock = new(clock.Min - before, clock.Max + after);
        trim = new BSplineCurve(1, [a.Along(velocity, -before), b.Along(velocity, after)],
            [clock.Min, clock.Min, clock.Max, clock.Max]);
        return true;

        double InDomain(Point3d point, double direction)
        {
            if (!chart.Contains(new(point.X, point.Y)))
                return 0;
            var u = Time(point.X, direction * velocity.X, chart.U);
            var v = Time(point.Y, direction * velocity.Y, chart.V);
            var reachable = Math.Min(u, v);
            return double.IsFinite(reachable) ? reachable : 0;

            static double Time(double x, double rate, ParameterInterval interval) =>
                rate > 0 ? (interval.Max - x) / rate : rate < 0 ? (interval.Min - x) / rate : double.PositiveInfinity;
        }
    }
}

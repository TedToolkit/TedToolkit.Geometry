// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the wall continuation of offset/offset_executive/crossing_loops.rs to parallel cylindrical supports.

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    internal static Brep BuildRoundedBranchCavity(double floor, double baseRadius, Frame3d roundFrame,
        double major, double minor, double branchTop, bool crosses, double tolerance, CancellationToken cancellationToken)
    {
        var roof = Frame3d.Identity;
        var boundary = new SolidBoundary(tolerance);
        var baseLabel = new CylinderFaceLabel(roof, baseRadius);
        var roundLabel = new TorusFaceLabel(roundFrame, major, minor, Math.PI);
        var branchRadius = major - minor;
        var branchLabel = new CylinderFaceLabel(roundFrame, branchRadius);
        var baseForm = SurfaceSplineForm.Create(baseLabel, new(0, floor, Math.Tau, 0));
        var branchForm = SurfaceSplineForm.Create(branchLabel, new(0, 0, Math.Tau, branchTop));
        Bounds2d turnAndQuarter = new(0, 0, Math.Tau, Math.PI / 2);
        var hit = crosses ? SurfaceIntersections.IntersectTorusCylinder(roundLabel, turnAndQuarter,
            new(roof, baseRadius), new(0, 0, Math.Tau, minor), tolerance / 64) : null;
        cancellationToken.ThrowIfCancellationRequested();
        var roundForm = hit?.FirstSurface ?? SurfaceSplineForm.Create(roundLabel, turnAndQuarter);
        var torus = roundForm.Spline;
        var foot = torus.DomainV.End;
        var u0 = torus.DomainU.Start;
        var u1 = torus.DomainU.End;
        var v0 = torus.DomainV.Start;
        var baseBottom = boundary.AddRim(baseForm.Spline.CreateIsoCurveAtV(floor), closed: true);
        var branchRim = boundary.AddRim(torus.CreateIsoCurveAtV(v0), closed: true);
        var mouth = boundary.AddRim(branchForm.Spline.CreateIsoCurveAtV(branchTop), closed: true);
        var baseSeamVertex = boundary.AddVertex(baseForm.Spline.Evaluate(u0, 0));
        var baseSeam = boundary.LineUse(boundary.Start(baseBottom), baseSeamVertex, new(u1, floor, 0), new(u1, 0, 0));
        BrepEdgeUse[] roofLoops;
        BrepEdgeUse[][] capLoops;
        BrepEdgeUse[] roundUses;

        if (hit is null)
        {
            var baseRim = IsoV(baseForm.Spline, 0, u0, u1, baseSeamVertex, baseSeamVertex);
            var roundFoot = boundary.AddRim(torus.CreateIsoCurveAtV(foot), closed: true);
            var roundSeam = boundary.AddSplineEdge(torus.CreateIsoCurveAtU(u0), boundary.Start(branchRim), boundary.Start(roundFoot));
            roofLoops = [IsoUse(baseRim, new(u0, 0), new(u1, 0), reverse: true)];
            capLoops = [[CapUse(baseRim, reverse: false)], [CapUse(roundFoot, reverse: true)]];
            roundUses =
            [
                IsoUse(branchRim, new(u0, v0), new(u1, v0)),
                IsoUse(roundSeam, new(u1, v0), new(u1, foot)),
                IsoUse(roundFoot, new(u0, foot), new(u1, foot), reverse: true),
                IsoUse(roundSeam, new(u0, v0), new(u0, foot), reverse: true),
            ];
        }
        else
        {
            if (!hit.Points.IsEmpty || hit.Curves.Length != 2 || hit.Curves.ToArray().Any(curve => curve.IsTangent))
                throw new NotSupportedException("The continued cylinder and rounded cavity must cross once on each side of the seam.");
            var section = hit.Curves.ToArray().Select(FloorToSeam).OrderBy(curve =>
                curve.SecondParameters.Evaluate(curve.SecondParameters.DomainStart).X).ToArray();
            var positive = section[0];
            var negative = section[1];
            var (p, pRound) = ReadFloor(positive);
            var (n, nRound) = ReadFloor(negative);
            var (pTop, pRoundTop) = ReadEnd(positive);
            var (nTop, nRoundTop) = ReadEnd(negative);
            var cutHeight = pTop.Y;
            var cutTube = pRoundTop.Y;
            if (!(u0 < p && p < n && n < u1 && u0 < pRound && pRound < nRound && nRound < u1 &&
                0 < cutHeight && v0 < cutTube && cutTube < foot) || !Near(pTop.X, u0) || !Near(nTop.X, u1) ||
                !Near(pRoundTop.X, u0) || !Near(nRoundTop.X, u1) || !Near(nTop.Y, cutHeight) || !Near(nRoundTop.Y, cutTube))
                throw new NotSupportedException("The curved wall section does not end at the common seam and roof.");

            var pVertex = boundary.AddVertex(baseForm.Spline.Evaluate(p, 0));
            var nVertex = boundary.AddVertex(baseForm.Spline.Evaluate(n, 0));
            var extended = hit.SecondSurface.Spline;
            var peak = boundary.AddVertex(extended.Evaluate(u0, cutHeight));
            var pSection = boundary.AddSplineEdge(positive.Curve, pVertex, peak);
            var nSection = boundary.AddSplineEdge(negative.Curve, nVertex, peak);
            var continuationSeam = boundary.LineUse(baseSeamVertex, peak, new(u0, 0, 0), new(u0, cutHeight, 0));
            var firstArc = IsoV(baseForm.Spline, 0, u0, p, baseSeamVertex, pVertex);
            var lastArc = IsoV(baseForm.Spline, 0, n, u1, nVertex, baseSeamVertex);
            var farArc = IsoV(baseForm.Spline, 0, p, n, pVertex, nVertex);
            var roundFoot = IsoV(torus, foot, pRound, nRound, pVertex, nVertex);
            var roundSeam = boundary.AddSplineEdge(torus.CreateIsoCurveAtU(u0).Extract(new(v0, cutTube)), boundary.Start(branchRim), peak);
            boundary.AddLabeledFace(extended, baseLabel,
                [IsoUse(firstArc, new(u0, 0), new(p, 0)), new(pSection, false, positive.SecondParameters),
                    continuationSeam with { IsReversed = true }]);
            boundary.AddLabeledFace(extended, baseLabel,
                [IsoUse(lastArc, new(n, 0), new(u1, 0)), IsoUse(continuationSeam.Edge, new(u1, 0), new(u1, cutHeight)),
                    new(nSection, true, negative.SecondParameters)]);
            roofLoops =
            [
                IsoUse(lastArc, new(n, 0), new(u1, 0), reverse: true),
                IsoUse(farArc, new(p, 0), new(n, 0), reverse: true),
                IsoUse(firstArc, new(u0, 0), new(p, 0), reverse: true),
            ];
            capLoops = [[CapUse(farArc, reverse: false), CapUse(roundFoot, reverse: true)]];
            roundUses =
            [
                IsoUse(branchRim, new(u0, v0), new(u1, v0)),
                IsoUse(roundSeam, new(u1, v0), new(u1, cutTube)),
                new(nSection, true, negative.FirstParameters),
                IsoUse(roundFoot, new(pRound, foot), new(nRound, foot), reverse: true),
                new(pSection, false, positive.FirstParameters),
                IsoUse(roundSeam, new(u0, v0), new(u0, cutTube), reverse: true),
            ];
        }

        boundary.AddLabeledFace(baseForm.Spline, baseLabel,
            [IsoUse(baseBottom, new(u0, floor), new(u1, floor)), baseSeam, .. roofLoops,
                IsoUse(baseSeam.Edge, new(u0, floor), new(u0, 0), reverse: true)]);
        AddConicCap(boundary, roof.Translate(roof.ZAxis.Scale(floor)), baseRadius, baseBottom, bottom: true);
        boundary.AddPlanarFace(new(roof.Origin, roof.XAxis, roof.YAxis), new(-baseRadius, -baseRadius, baseRadius, baseRadius), capLoops);
        var roundFace = boundary.FaceCount;
        boundary.AddLabeledFace(torus, roundLabel, roundUses);
        var branchSeam = boundary.LineUse(boundary.Start(branchRim), boundary.Start(mouth), new(u1, 0, 0), new(u1, branchTop, 0));
        boundary.AddLabeledFace(branchForm.Spline, branchLabel,
            [IsoUse(branchRim, new(u0, 0), new(u1, 0)), branchSeam,
                IsoUse(mouth, new(u0, branchTop), new(u1, branchTop), reverse: true),
                IsoUse(branchSeam.Edge, new(u0, 0), new(u0, branchTop), reverse: true)]);
        AddConicCap(boundary, roundFrame.Translate(roundFrame.ZAxis.Scale(branchTop)), branchRadius, mouth, bottom: false);
        var outside = Enumerable.Range(0, boundary.FaceCount).Select(i => new BrepFaceUse(new(i), i == roundFace)).ToArray();
        var inside = Array.ConvertAll(outside, use => use with { IsReversed = !use.IsReversed });
        return boundary.BuildWithShells([new(new(0), outside), new(new(1), inside)], [new(true, [new(0)]), new(false, [new(1)])]);

        BrepEdgeId IsoV(BSplineSurface surface, double v, double start, double end, BrepVertexId a, BrepVertexId b) =>
            boundary.AddSplineEdge(surface.CreateIsoCurveAtV(v).Extract(new(start, end)), a, b);

        BrepEdgeUse IsoUse(BrepEdgeId edge, Point2d a, Point2d b, bool reverse = false) =>
            new(edge, reverse, RingIsoTrim(new(a.X, a.Y, 0), new(b.X, b.Y, 0), boundary.GetEdge(edge).Interval));

        BrepEdgeUse CapUse(BrepEdgeId edge, bool reverse) => new(edge, reverse, MapProfile(boundary.GetSplineEdge(edge), p =>
        {
            var local = roof.ToLocal(p);
            return new(local.X, local.Y, 0);
        }));

        bool Near(double a, double b) => Math.Abs(a - b) <= tolerance / 64;

        static RadialSurfaceIntersectionCurve FloorToSeam(RadialSurfaceIntersectionCurve section) =>
            section.SecondParameters.ControlPoints[0].Y <= section.SecondParameters.ControlPoints[^1].Y ? section :
                section with { Curve = section.Curve.Reverse(), FirstParameters = section.FirstParameters.Reverse(), SecondParameters = section.SecondParameters.Reverse() };

        static (double U, double RoundU) ReadFloor(RadialSurfaceIntersectionCurve section) =>
            (section.SecondParameters.Evaluate(section.SecondParameters.DomainStart).X,
                section.FirstParameters.Evaluate(section.FirstParameters.DomainStart).X);

        static (Point3d Wall, Point3d Round) ReadEnd(RadialSurfaceIntersectionCurve section) =>
            (section.SecondParameters.Evaluate(section.SecondParameters.DomainEnd),
                section.FirstParameters.Evaluate(section.FirstParameters.DomainEnd));
    }
}

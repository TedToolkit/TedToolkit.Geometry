// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the equator-start horn cases in solidcore-step/src/assembly/seams.rs.

using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    private BrepRecord? TryAssembleWholeHornTorus(ulong id, ulong shell, PreparedStepFace face, StepFaceTopology source)
    {
        if (face.Surface is not ToroidalSurface3d { SelectOuter: not false } torus || torus.MajorRadius != torus.MinorRadius ||
            !face.Bounds.HasOuterEdge || face.Bounds.Vertices.Count != 0 ||
            face.Bounds.Edges is not [var loop] || loop.Length is not (2 or 4))
            return null;

        var tolerance = GetFaceTolerance(face.Id);
        var radius = torus.MinorRadius;
        if (!(radius > 16 * tolerance))
            return null;

        var pairs = loop.GroupBy(use => use.Edge).ToArray();
        if (pairs.Length * 2 != loop.Length || source.Edges.Count != pairs.Length)
            return null;
        int? equatorVertex = null;
        var circles = new List<Circle3d>(2);
        foreach (var pair in pairs)
        {
            if (pair.ToArray() is not [var first, var second] || first.IsReversed == second.IsReversed ||
                first.SourceEdge is not ulong edgeId || second.SourceEdge != edgeId ||
                source.Edges[pair.Key] is not { StartVertex: int start, CurveLabel: CircleRecord } edge || edge.EndVertex != start ||
                (equatorVertex ?? start) != start)
                return null;

            var entity = RequireEntity(edgeId, "EDGE_CURVE");
            if (RequireEntity(ReferenceAt(entity, 3, "horn torus seam curve")).Name != "CIRCLE" ||
                ReadEdge(edgeId) is not { Curve: Circle3d circle } authored || Math.Abs(authored.Interval.Length - Math.Tau) > 1e-12)
                return null;
            equatorVertex = start;
            circles.Add(circle);
        }

        var vertex = source.Vertex(equatorVertex!.Value);
        var point = Read(vertex.Point);
        var original = torus.Frame;
        var local = original.ToLocal(point);
        var azimuth = original.XAxis.Scale(local.X).Add(original.YAxis.Scale(local.Y));
        if (!azimuth.TryNormalizeDirection(out var radial) ||
            !Frame3d.TryCreate(original.Origin, radial, original.ZAxis.Cross(radial), out var frame))
            return null;

        var reach = tolerance / 4;
        var radialAxis = new RoundedVector3d(frame.XAxis);
        var outerRadius = ((RoundedInterval)radius).TightMultiply(2);
        if (!(HornOffsetDistance(point, frame.Origin, radialAxis * outerRadius).High <= reach))
            return null;

        var meridians = circles.Count(circle => WholeHornCircleMatches(circle, frame.Origin, radialAxis * radius,
            frame.YAxis, radius, reach));
        var parallels = circles.Count(circle => WholeHornCircleMatches(circle, frame.Origin, default,
            frame.ZAxis, outerRadius, reach));
        if (meridians != 1 || parallels != circles.Count - 1)
            return null;

        try
        {
            var aligned = new ToroidalSurface3d(frame, radius, radius, torus.SelectOuter);
            var revolution = CreateToroidalRevolution(aligned, new(-Math.PI, Math.PI), snapStart: true, snapEnd: true);
            var profile = revolution.ProfileDomain;
            var rectangle = new Bounds2d(0, profile.Min, Math.Tau, profile.Max);
            var form = CreateAnalyticForm(face.Id, new RevolutionFaceLabel(revolution), rectangle, tolerance);
            if (frame.Origin != default)
            {
                var zeroTranslation = new Transform3d(default, frame.XAxis, frame.YAxis, frame.ZAxis);
                var localRevolution = new PlacedRevolutionSurface3d(revolution.Profile, revolution.AxisOrigin,
                    revolution.AxisDirection, zeroTranslation);
                var localForm = CreateAnalyticForm(face.Id, new RevolutionFaceLabel(localRevolution), rectangle, tolerance);
                if (form.ModeledDomain != localForm.ModeledDomain ||
                    !WholeHornTranslationMatches(form.Spline, localForm.Spline, frame.Origin, reach))
                    return null;
            }
            var domain = form.ModeledDomain;
            var meridian = form.Spline.CreateIsoCurveAtU(domain.U.Min);
            var underside = meridian.Evaluate(domain.V.Min);
            var overside = meridian.Evaluate(domain.V.Max, SplineKnotSide.Left);
            var middle = domain.V.Midpoint;
            var liftedEquator = meridian.Evaluate(middle);
            if (underside != overside || !(HornDistance(underside, frame.Origin) <= reach) ||
                !(HornDistance(point, liftedEquator) <= reach) ||
                !form.Spline.TryClassifyCollapsedIsocurve(SurfaceParameterAxis.U, domain.V.Min, out var lowerPole, reach: reach) || !lowerPole ||
                !form.Spline.TryClassifyCollapsedIsocurve(SurfaceParameterAxis.U, domain.V.Max, out var upperPole, reach: reach) || !upperPole)
                return null;

            // Only this face owns the paired cuts. Its meridian becomes two exact
            // chart isocurves through the authored equator vertex and the one pinch point.
            var topology = new StepFaceTopology(this);
            var pole = topology.AddVertex(underside);
            var equator = topology.AddWholeHornVertex(vertex);
            topology.SetVertexReach(equator, liftedEquator, tolerance);
            var lower = meridian.Extract(new(domain.V.Min, middle));
            var upper = meridian.Extract(new(middle, domain.V.Max));
            var low = topology.AddSeam(lower, pole, equator);
            var high = topology.AddSeam(upper, equator, pole);
            LoopRecord[] loops =
            [
                new([
                    PoleTrim(pole, new(domain.U.Min, domain.V.Min), new(domain.U.Max, domain.V.Min)),
                    MeridianTrim(low, lower, domain.U.Max, reversed: false),
                    MeridianTrim(high, upper, domain.U.Max, reversed: false),
                    PoleTrim(pole, new(domain.U.Max, domain.V.Max), new(domain.U.Min, domain.V.Max)),
                    MeridianTrim(high, upper, domain.U.Min, reversed: true),
                    MeridianTrim(low, lower, domain.U.Min, reversed: true),
                ]),
            ];
            FaceRecord[] faces = [BrepConverter.CreateAnalyticFace(form, [0], face.Reversed)];
            FaceUseRecord[] uses = [new(0, faces[0].FirstSideIsReversed ^ face.ShellFlip)];
            OrientClosedShell(shell, uses, faces, loops);
            return topology.Build(id, [.. loops], [.. faces], [new([.. uses], [])], CreateSolidRegions(1));
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException or StepGeometryException)
        {
            return null;
        }
    }

    private static bool WholeHornCircleMatches(Circle3d circle, Point3d origin, RoundedVector3d centerOffset,
        Vector3d normal, RoundedInterval radius, double reach)
    {
        var axial = new RoundedVector3d(circle.Frame.ZAxis).Cross(new RoundedVector3d(normal)).ScaledLength();
        var radial = ((RoundedInterval)circle.Radius).TightSubtract(radius).Magnitude;
        return HornOffsetDistance(circle.Center, origin, centerOffset).TightAdd(radial)
            .TightAdd(axial.TightMultiply(radius.TightMultiply(4))).High <= reach;
    }

    private static bool WholeHornTranslationMatches(BSplineSurface world, BSplineSurface local, Point3d origin, double reach)
    {
        if (world.DegreeU != local.DegreeU || world.DegreeV != local.DegreeV ||
            !world.KnotsU.SequenceEqual(local.KnotsU) || !world.KnotsV.SequenceEqual(local.KnotsV) ||
            !world.Weights.SequenceEqual(local.Weights))
            return false;
        foreach (var weight in world.Weights)
            if (!(weight > 0 && double.IsFinite(weight)))
                return false;

        // Identical positive rational bases bound every point's translation error by the largest control error.
        var controls = world.ControlPoints;
        var reference = local.ControlPoints;
        for (var i = 0; i < controls.Length; i++)
            if (!(HornOffsetDistance(controls[i], origin, new RoundedVector3d(reference[i])).High <= reach))
                return false;
        return true;
    }

    private static RoundedInterval HornOffsetDistance(Point3d point, Point3d origin, RoundedVector3d expectedOffset)
    {
        // Subtract the world origin first to retain a discrepancy hidden by rounding a world-space sum.
        var offset = new RoundedVector3d(
            ((RoundedInterval)point.X).TightSubtract(origin.X),
            ((RoundedInterval)point.Y).TightSubtract(origin.Y),
            ((RoundedInterval)point.Z).TightSubtract(origin.Z));
        return (offset - expectedOffset).ScaledLength();
    }

    private static double HornDistance(Point3d first, Point3d second) => HornOffsetDistance(first, second, default).High;

    private sealed partial class StepFaceTopology
    {
        internal int AddWholeHornVertex(VertexRecord vertex)
        {
            _vertices.Add(vertex);
            return _vertices.Count - 1;
        }
    }
}

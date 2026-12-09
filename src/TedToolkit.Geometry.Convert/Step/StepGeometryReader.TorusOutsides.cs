// Adapts complete_outsides and seat_torus_seams in SolidCore's solidcore-step/src/assembly/seams.rs. See NOTICE.

using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    private static StepTorusOutsideSeam? PrepareTorusOutside(PreparedStepFace face, StepFaceTopology topology,
        Dictionary<int, List<PreparedStepFace>> users, double tolerance)
    {
        if (face.Surface is not TorusSurface3d torus || face.Bounds.Vertices.Count != 0 || face.Bounds.Edges.Count == 0 ||
            face.Bounds.Edges.Any(loop => loop.Length == 0 || IsSeamLoop(loop)))
            return null;

        var outerRadius = torus.MajorRadius + torus.MinorRadius;
        var frame = torus.Frame;
        if (!HasNeighborOnSupport(face, users, support => support is TorusSurface3d neighbor &&
                neighbor.Frame.Origin.OffsetFrom(frame.Origin).Length <= tolerance &&
                Math.Abs(neighbor.MajorRadius - torus.MajorRadius) <= tolerance &&
                Math.Abs(neighbor.MinorRadius - torus.MinorRadius) <= tolerance &&
                neighbor.Frame.ZAxis.Cross(frame.ZAxis).Length * outerRadius <= tolerance))
            return null;

        var uBlocked = new List<ParameterInterval>();
        var vBlocked = new List<ParameterInterval>();
        var uMargin = 4 * tolerance / (torus.MajorRadius - torus.MinorRadius);
        var vMargin = 4 * tolerance / torus.MinorRadius;
        foreach (var loop in face.Bounds.Edges)
        {
            if (!IsClockwiseTorusPatch(loop, torus, topology))
                return null;
            IReadOnlyList<SurfaceBoundaryEdge> modeled = loop.Select(use =>
                topology.Modeled[use.Edge] with { IsReversed = use.IsReversed }).ToArray();
            if (!SurfaceBoundaryExtent.TryMeasure(torus, [modeled], tolerance, out var box))
                return null;
            uBlocked.Add(PadArc(new(box.Min.X, box.Max.X), uMargin));
            vBlocked.Add(PadArc(new(box.Min.Y, box.Max.Y), vMargin));
        }

        if (new AngularClearance(uBlocked).WidestClear() is not { } u ||
            new AngularClearance(vBlocked).WidestClear() is not { } v)
            return null;
        return new(TurnTorus(torus, u, torus.TubeStartRadians + v));
    }

    private static bool IsClockwiseTorusPatch(FaceBoundaryUse[] loop, TorusSurface3d torus, StepFaceTopology topology)
    {
        var begin = default(Point2d);
        var previous = default(Point2d);
        var twiceArea = 0d;
        var first = true;
        foreach (var point in SampleOutsideLoop(loop, topology))
        {
            var local = torus.Frame.ToLocal(point);
            var angle = Math.Atan2(local.Y, local.X);
            var tube = Math.Atan2(local.Z, double.Hypot(local.X, local.Y) - torus.MajorRadius);
            if (first)
            {
                begin = previous = new(angle, tube);
                first = false;
            }
            else
            {
                var current = new Point2d(previous.X + AngleDifference(angle, previous.X),
                    previous.Y + AngleDifference(tube, previous.Y));
                twiceArea += (previous.X - begin.X) * (current.Y - begin.Y) - (current.X - begin.X) * (previous.Y - begin.Y);
                previous = current;
            }
        }
        return Math.Abs(previous.X - begin.X + AngleDifference(begin.X, previous.X)) <= Math.PI &&
            Math.Abs(previous.Y - begin.Y + AngleDifference(begin.Y, previous.Y)) <= Math.PI && twiceArea < 0;
    }

    private static ISurface3d SeatTorusSeams(ISurface3d surface, StepFaceBounds bounds, StepFaceTopology topology, double tolerance)
    {
        if (surface is not TorusSurface3d torus)
            return surface;
        double? longitude = null, tubeStart = null;
        foreach (var uses in bounds.Edges.SelectMany(loop => loop).GroupBy(use => use.Edge))
        {
            var edge = topology.Edges[uses.Key];
            if (edge.CurveLabel is not CircleRecord circle ||
                topology.Vertex(edge.StartVertex!.Value).Point != topology.Vertex(edge.EndVertex!.Value).Point ||
                !uses.Any(use => use.IsReversed) || !uses.Any(use => !use.IsReversed))
                continue;
            var center = torus.Frame.ToLocal(Read(circle.Center));
            var normal = torus.Frame.ToLocal(CoordinateConversion.ReadVector(circle.XAxis)
                .Cross(CoordinateConversion.ReadVector(circle.YAxis)));
            var distance = double.Hypot(center.X, center.Y);
            if (distance <= tolerance && double.Hypot(normal.X, normal.Y) <= 1e-9 &&
                Math.Abs(double.Hypot(circle.Radius - torus.MajorRadius, center.Z) - torus.MinorRadius) <= tolerance)
                tubeStart ??= Math.Atan2(center.Z, circle.Radius - torus.MajorRadius);
            else if (Math.Abs(distance - torus.MajorRadius) <= tolerance && Math.Abs(center.Z) <= tolerance &&
                Math.Abs(circle.Radius - torus.MinorRadius) <= tolerance && Math.Abs(normal.Z) <= 1e-9 &&
                Math.Abs(normal.X * center.X + normal.Y * center.Y) <= tolerance)
                longitude ??= Math.Atan2(center.Y, center.X);
        }
        return TurnTorus(torus, longitude ?? 0, tubeStart ?? torus.TubeStartRadians);
    }

    private static TorusSurface3d TurnTorus(TorusSurface3d torus, double longitude, double tubeStart)
    {
        longitude = AngleDifference(longitude, 0);
        tubeStart = AngleDifference(tubeStart, 0);
        if (Math.Abs(longitude) <= 1e-12 && Math.Abs(AngleDifference(tubeStart, torus.TubeStartRadians)) <= 1e-12)
            return torus;
        var frame = torus.Frame;
        var radial = frame.XAxis.Scale(Math.Cos(longitude)).Add(frame.YAxis.Scale(Math.Sin(longitude)));
        return Frame3d.TryCreate(frame.Origin, radial, frame.ZAxis.Cross(radial), out var rotated)
            ? new(rotated, torus.MajorRadius, torus.MinorRadius, tubeStart) : torus;
    }

    private FaceRecord AppendTorusOutside(PreparedStepFace face, StepTorusOutsideSeam seam, StepFaceBounds bounds,
        StepFaceTopology topology, List<LoopRecord> loops) =>
        AppendTorusWithSeams(face.Id, AnalyticLabel(face.Id, seam.Surface), bounds, face.Reversed, topology, loops,
            GetFaceTolerance(face.Id));

    private static FaceRecord AppendTorusWithSeams(ulong id, IBrepFaceLabel label, StepFaceBounds bounds, bool reversed,
        StepFaceTopology topology, List<LoopRecord> loops, double tolerance)
    {
        var form = CreateAnalyticForm(id, label, new(0, 0, Math.Tau, Math.Tau), tolerance);
        var chart = form.ModeledDomain;
        var ring = form.CreateIsoTrimAtV(chart.Min.Y).Curve;
        var tube = form.CreateIsoTrimAtU(chart.Min.X).Curve;
        var (ringLabel, tubeLabel) = bounds.IsBoundlessRingTorus && label is TorusFaceLabel { TubeStartRadians: 0 } torus
            ? ReadBoundlessTorusSeamLabels(torus, ring, tube) : default;
        var corner = topology.AddVertex(ring.Evaluate(ring.DomainStart));
        var around = topology.AddSeam(ring, corner, corner, ringLabel);
        var across = topology.AddSeam(tube, corner, corner, tubeLabel);
        var outer = loops.Count;
        loops.Add(new([
            SeamTrim(around, ring, SurfaceParameterAxis.V, chart.Min.Y, reversed: false),
            SeamTrim(across, tube, SurfaceParameterAxis.U, chart.Max.X, reversed: false),
            SeamTrim(around, ring, SurfaceParameterAxis.V, chart.Max.Y, reversed: true),
            SeamTrim(across, tube, SurfaceParameterAxis.U, chart.Min.X, reversed: true),
        ]));
        return AppendAnalyticFaceBounds(id, form, outer, ToParameterUses(bounds.Edges), bounds.Vertices, reversed, topology, loops, tolerance);
    }

    private static (CircleRecord? Ring, CircleRecord? Tube) ReadBoundlessTorusSeamLabels(TorusFaceLabel torus,
        BSplineCurve ring, BSplineCurve tube)
    {
        var frame = torus.Frame;
        var ringRadius = torus.MajorRadius + torus.MinorRadius;
        var tubeCenter = frame.Origin.Along(frame.XAxis, torus.MajorRadius);
        if (!double.IsFinite(ringRadius) || !tubeCenter.IsFinite)
            return default;

        // torus_seams uses the outer equator and the zero-longitude tube in natural chart directions.
        // Certify their labels against the rational isocurves without replacing the spline clocks.
        var ringCircle = new CircleRecord(Write(frame.Origin), Write(frame.XAxis), Write(frame.YAxis), ringRadius);
        var tubeCircle = new CircleRecord(Write(tubeCenter), Write(frame.XAxis), Write(frame.ZAxis), torus.MinorRadius);
        return Matches(ring, ringCircle) && Matches(tube, tubeCircle) ? (ringCircle, tubeCircle) : default;

        static bool Matches(BSplineCurve curve, CircleRecord circle) =>
            BrepConverter.ReadCurve(circle) is Circle3d decoded &&
            HomogeneousBSplineCurve.MatchesConic(curve, decoded.Frame, decoded.Radius, decoded.Radius);
    }

    private sealed record StepTorusOutsideSeam(TorusSurface3d Surface) : StepFaceSeam(SurfaceParameterAxis.U);
}

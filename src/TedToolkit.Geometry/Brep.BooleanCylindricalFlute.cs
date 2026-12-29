// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Specializes the coincident wall in solidcore-ops/tests/controlled_sweep.rs::
// opposite_axial_twists_cut_a_profile_touching_the_cylinder.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    // Common caps and two matched helical boundaries leave one connected
    // region at every height. Resolve the shared wall before asking the
    // transverse surface intersector to isolate roots on an entire band.
    private Brep? TrySubtractCylindricalFlute(Brep tool, double zone, CancellationToken token)
    {
        if (_faces.Length != 3 || _edges.Length != 3 || _vertices.Length != 2 || _loops.Length != 3 ||
            tool._faces.Length != 5 || tool._edges.Length != 9 || tool._vertices.Length != 6 || tool._loops.Length != 5 ||
            tool._faces[1].Surface is not { DegreeU: 3, DegreeV: 2, ControlPointCountV: 3 } arc ||
            arc.ControlPointCountU is < 4 or > 513 || arc.Weights.IsEmpty)
            return null;
        token.ThrowIfCancellationRequested();
        try
        {
            var labels = _faces.Select(f => f.SurfaceLabel).OfType<CylinderFaceLabel>().ToArray();
            if (labels is not [var cylinder] || cylinder.RoundDefinition is not null ||
                _faces.Any(f => f.DraftedSurface is not null || f.ScrewSweepDefinition is not null ||
                    f.NativeScrewProvenance is not null || f.SurfaceLabel is not (null or CylinderFaceLabel)) ||
                ReadAxialBody(this, cylinder.Frame, zone, token, allowCapRoundoff: true) is not { Walls: [var wall] } stock ||
                !ReferenceEquals(GetFace(wall.Face).SurfaceLabel, cylinder) ||
                !HasAnnularCylinderChart(stock, wall, cylinder, outward: true) ||
                !TryReadSectionCylinder(wall.Band.Surface, wall.Band.Surface.ActiveSurfaceBounds.V, cylinder,
                    zone, out _, out _) || !tool.HasFluteBoundary(stock, zone) ||
                !CheckOutwardSolid(cancellationToken: token).IsOutward)
                return null;

            var first = tool._faces[0].Surface;
            var last = tool._faces[2].Surface;
            var origin = stock.Axis.Origin.Along(stock.Axis.ZAxis, stock.Interval.Min);
            var x = first.ControlPoints[0].OffsetFrom(origin);
            var radius = cylinder.Radius;
            var height = stock.Interval.Length;
            var scale = Math.Max(Math.Max(radius, height), origin.MaximumMagnitude);
            var precision = Math.ScaleB(scale, -40);
            if (!(precision > 0 && precision < zone / 1024 && Math.Min(radius, height) > 1000 * zone) ||
                !Frame3d.TryCreateFromStep(origin, stock.Axis.ZAxis, x, out var frame))
                return null;
            var tip = frame.ToLocal(first.ControlPoints[0]).X;
            var lip = frame.ToLocal(first.ControlPoints[1]);
            var angle = Math.Atan2(lip.Y, lip.X);
            if (!(tip > zone && lip.X > tip + zone && lip.Y > zone && angle > 0 && angle < Math.PI / 2) ||
                !FluteSectionsAgree(frame, first, arc, last, radius, tip, angle, height, precision, token) ||
                !FluteFollowsCylinder(last.CreateIsoCurveAtV(0), frame, radius, zone / 8, token) ||
                !CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
                !tool.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid)
                return null;

            var result = BrepPrimitives.CreateFluteRemainder(frame, height, angle, first, last, zone, token);
            if (!result.IsManifoldSolid || result.GetMaterialCensus() != (1, 0) ||
                !result.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid)
                return null;
            return result;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }
    }

    // The controlled sweep has three complete rectangular charts with
    // common U knots. Check the trim senses and sharing on both triangles.
    private bool HasFluteBoundary(AxialBody stock, double zone)
    {
        if (GetMaterialCensus() != (1, 0) ||
            _faces.Any(f => f.Loops.Length != 1 || f.MassAttribute is not null || f.ProceduralBlend is not null ||
                f.ProceduralSweep is not null || f.DraftedSurface is not null || f.ScrewSweepDefinition is not null ||
                f.NativeScrewProvenance is not null || f.SurfaceLabel is not null) ||
            _edges.Any(e => e.MassAttribute is not null || e.CurveLabel is not null) ||
            _vertices.Any(v => v.MassAttribute is not null) ||
            !MatchesCap(3, stock.Interval.Min, -1) || !MatchesCap(4, stock.Interval.Max, 1))
            return false;
        var start = GetLoop(_faces[3].Loops[0]);
        var end = GetLoop(_faces[4].Loops[0]);
        if (start.TrimCount != 3 || end.TrimCount != 3 || start.Edges.Length != 3 || end.Edges.Length != 3)
            return false;
        Point3d a = default, b = new(1, 0, 0), c = new(1, 1, 0), d = new(0, 1, 0);
        for (var i = 0; i < 3; i++)
        {
            var face = _faces[i];
            var side = GetLoop(face.Loops[0]);
            var edges = side.Edges;
            var next = GetLoop(_faces[(i + 1) % 3].Loops[0]).Edges;
            if (side.TrimCount != 4 || edges.Length != 4 || next.IsEmpty ||
                !UnitKnots(face.Surface.KnotsU, face.Surface.DegreeU) ||
                !UnitKnots(face.Surface.KnotsV, face.Surface.DegreeV) ||
                ReadOutwardFaceUse(new(i)).IsReversed || !Iso(edges[0], false, a, b) ||
                !Iso(edges[1], false, b, c) || !Iso(edges[2], true, d, c) || !Iso(edges[3], true, a, d) ||
                start.Edges[i].Edge != edges[3].Edge || start.Edges[i].IsReversed ||
                end.Edges[2 - i].Edge != edges[1].Edge || !end.Edges[2 - i].IsReversed ||
                next[0].Edge != edges[2].Edge)
                return false;
        }
        return true;

        bool MatchesCap(int index, double level, int sense)
        {
            if (_faces[index].Plane is not { } cap ||
                !cap.AxisU.Cross(cap.AxisV).TryNormalizeDirection(out var normal))
                return false;
            var sign = ReadOutwardFaceUse(new(index)).IsReversed ? -sense : sense;
            var axis = stock.Axis.ZAxis;
            var offset = cap.Origin.OffsetFrom(stock.Axis.Origin).Dot(axis) - level;
            return sign * normal.Dot(axis) > 0 && normal.Cross(axis).Length < 1e-12 &&
                Math.Abs(offset) <= zone / 32;
        }

        // Imported splines can have the same active domain without clamped
        // end knots. The two end rows must be the actual cap sections.
        static bool UnitKnots(ReadOnlySpan<double> knots, int degree)
        {
            if (knots[0] != 0 || knots[degree] != 0 || knots[^(degree + 1)] != 1 || knots[^1] != 1)
                return false;
            for (var i = degree + 1; i < knots.Length - degree; i++)
                if (!(knots[i] > knots[i - 1]))
                    return false;
            return true;
        }

        static bool Iso(BrepEdgeUse use, bool reverse, Point3d from, Point3d to) =>
            use.IsReversed == reverse && use.ParameterCurve is LineSegment3d line && line.Start == from && line.End == to;
    }

    // Every row must transport the same two lines and rational arc by
    // the same planar similarity. The cubic basis functions are nonnegative
    // and sum to one. Equal transverse weights make that identity hold
    // between rows as well. Increasing axial controls rule out a fold.
    private static bool FluteSectionsAgree(Frame3d frame, BSplineSurface first, BSplineSurface arc, BSplineSurface last,
        double radius, double tip, double angle, double height, double eps, CancellationToken token)
    {
        if (!Flank(first) || !Flank(last))
            return false;
        var (sine, cosine) = Math.SinCos(angle);
        var previous = double.NegativeInfinity;
        for (var i = 0; i < arc.ControlPointCountU; i++)
        {
            token.ThrowIfCancellationRequested();
            var low = frame.ToLocal(last.ControlPoints[2 * i]);
            var z = low.Z;
            if (!(z > previous + 4 * eps) || (i == 0 && Math.Abs(z) > eps) ||
                (i == arc.ControlPointCountU - 1 && Math.Abs(z - height) > eps))
                return false;
            previous = z;
            var x = cosine * low.X - sine * low.Y;
            var y = sine * low.X + cosine * low.Y;
            var inner = new Point3d(x * (tip / radius), y * (tip / radius), z);
            var mid = new Point3d(x / cosine, y / cosine, z);
            var high = new Point3d(cosine * x - sine * y, sine * x + cosine * y, z);
            if (!Same(first.ControlPoints[2 * i], inner) || !Same(first.ControlPoints[2 * i + 1], high) ||
                !Same(last.ControlPoints[2 * i + 1], inner) || !Same(arc.ControlPoints[3 * i], high) ||
                !Same(arc.ControlPoints[3 * i + 1], mid) || !Same(arc.ControlPoints[3 * i + 2], low) ||
                !(Math.Abs(arc.Weights[3 * i] - 1) <= 1e-13 && Math.Abs(arc.Weights[3 * i + 2] - 1) <= 1e-13 &&
                  Math.Abs(arc.Weights[3 * i + 1] - cosine) <= 1e-13 * cosine))
                return false;
        }
        return true;

        bool Flank(BSplineSurface side) => side is { DegreeU: 3, DegreeV: 1, ControlPointCountV: 2 } &&
            side.Weights.IsEmpty && side.KnotsU.SequenceEqual(arc.KnotsU);

        bool Same(Point3d point, Point3d expected) => frame.ToLocal(point).OffsetFrom(expected).Length <= eps;
    }
}

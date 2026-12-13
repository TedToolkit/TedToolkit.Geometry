// Adapts the four touching long-edge rounds in SolidCore's wr697_end_and_join.rs.

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    internal static Brep CreateParallelBoxRounds(Frame3d frame, Vector3d size, ReadOnlySpan<double> radii, double tolerance,
        bool holdExactContacts = false)
    {
        ReadOnlySpan<int> order = [0, 1, 3, 2];
        Span<Point3d> corners = stackalloc Point3d[4];
        Span<Point3d> enter = stackalloc Point3d[4];
        Span<Point3d> leave = stackalloc Point3d[4];
        for (var i = 0; i < corners.Length; i++)
            corners[i] = frame.ToWorld(new Point3d((order[i] & 1) == 0 ? 0 : size.X, (order[i] & 2) == 0 ? 0 : size.Y, 0));

        var curves = new List<BSplineCurve>(8);
        var rounds = new List<(Point3d Start, Point3d End, CylinderFaceLabel Label)>(4);
        for (var i = 0; i < corners.Length; i++)
        {
            var point = corners[i];
            enter[i] = leave[i] = point;
            var radius = radii[order[i]];
            if (radius == 0)
                continue;

            var back = corners[(i + 3) % 4].OffsetFrom(point);
            var forward = corners[(i + 1) % 4].OffsetFrom(point);
            if (!back.TryNormalizeDirection(out var incoming) || !forward.TryNormalizeDirection(out var outgoing))
                throw new ArithmeticException("The profile cannot represent the two contact directions.");
            enter[i] = point.Along(incoming, radius);
            leave[i] = point.Along(outgoing, radius);
            var center = enter[i].Along(outgoing, radius);
            var radial = outgoing.Scale(-1);
            if (!Frame3d.TryCreateFromStep(center, frame.ZAxis, radial, out var cylinder))
                throw new ArithmeticException("The round cannot be placed at the available precision.");
            rounds.Add((enter[i], leave[i], new CylinderFaceLabel(cylinder, radius)));
        }

        var arcIndex = 0;
        for (var i = 0; i < corners.Length; i++)
        {
            if (radii[order[i]] > 0)
            {
                var (start, end, label) = rounds[arcIndex++];
                var section = new CircularArc3d(new(label.Frame, label.Radius), 0, Math.PI / 2).ToBSplineCurve();
                curves.Add(holdExactContacts ? HoldQuarterContacts(section, start, end, label) : section);
            }
            var next = enter[(i + 1) % 4];
            if (holdExactContacts)
            {
                if (leave[i] != next)
                    throw new ArithmeticException("The touching quarter rounds do not share their exact contact.");
            }
            else
                curves.Add(ProfileLine(leave[i], next));
        }
        return CreateLinearSweepCore(curves.ToArray(), frame.ZAxis, size.Z, 1, true, tolerance, LabelRound);

        BSplineCurve HoldQuarterContacts(BSplineCurve section, Point3d start, Point3d end, CylinderFaceLabel label)
        {
            var controls = section.ControlPoints.ToArray();
            var scale = Math.Max(label.Radius, Math.Max(start.MaximumMagnitude, end.MaximumMagnitude));
            var allowance = Math.Min(tolerance / 16, CertifiedGeometry.Gamma(64) * scale);
            if (start == end || !FitsRoundoff(controls[0], start) || !FitsRoundoff(controls[^1], end))
                throw new ArithmeticException("The quarter round endpoints do not certify against their exact contacts.");

            // Hold the two shared stations before the profile builder chooses its welded vertices.
            controls[0] = start;
            controls[^1] = end;
            var anchored = new BSplineCurve(section.Degree, controls, section.Knots, section.Weights);
            var wall = BSplineSurface.CreateExtrusion(anchored, frame.ZAxis.Scale(size.Z), SurfaceParameterAxis.U);
            if (!wall.LiesOnAnalyticSupport(new CylinderSurface3d(label.Frame, label.Radius)))
                throw new ArithmeticException("The anchored quarter round is outside its cylindrical support.");
            return anchored;

            bool FitsRoundoff(Point3d observed, Point3d expected) =>
                observed == expected ||
                (new RoundedVector3d(observed) - new RoundedVector3d(expected)).ScaledLength().High <= allowance;
        }

        IBrepFaceLabel? LabelRound(BSplineCurve curve)
        {
            if (curve.Degree != 2)
                return null;
            var start = curve.ControlPoints[0];
            var end = curve.ControlPoints[^1];
            foreach (var round in rounds)
                if ((start.OffsetFrom(round.Start).Length <= tolerance && end.OffsetFrom(round.End).Length <= tolerance) ||
                    (start.OffsetFrom(round.End).Length <= tolerance && end.OffsetFrom(round.Start).Length <= tolerance))
                    return round.Label;
            throw new ArithmeticException("The clipped cap and its cylindrical wall do not share a section.");
        }
    }
}
